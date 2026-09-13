// my_bmi088_accel 实现文件：加速度计子类——照抄官方 BMI088_Accelerometer.cpp，类名换 MY 前缀
#include "my_bmi088_accel.hpp"

#include <geo/geo.h>   // CONSTANTS_ONE_G：一个 g 的标准重力值

using namespace time_literals;   // 1_ms / 10_ms / 100_ms / 1_s 时间字面量

// 和官方一样：函数体放进寄存器命名空间，函数体里的 Register/FIFO/位定义才不用写全名
namespace Bosch::BMI088::Accelerometer
{

MYBMI088_Accelerometer::MYBMI088_Accelerometer(const I2CSPIDriverConfig &config) :
	MYBMI088(config),                                 // 基类先初始化：SPI + 调度 + DRDY 引脚号
	_px4_accel(get_device_id(), config.rotation)      // 发布帮手：设备 ID + 安装朝向
{
	if (config.drdy_gpio != 0) {   // 板级配了 DRDY 引脚才需要统计"漏拍"
		_drdy_missed_perf = perf_alloc(PC_COUNT, MODULE_NAME "_accel: DRDY missed");
	}

	ConfigureSampleRate(_px4_accel.get_max_rate_hz());   // 按官方帮手的最高速率算 FIFO 水位
}

MYBMI088_Accelerometer::~MYBMI088_Accelerometer()
{
	perf_free(_bad_register_perf);
	perf_free(_bad_transfer_perf);
	perf_free(_fifo_empty_perf);
	perf_free(_fifo_overflow_perf);
	perf_free(_fifo_reset_perf);
	perf_free(_drdy_missed_perf);
}

void MYBMI088_Accelerometer::exit_and_cleanup()
{
	DataReadyInterruptDisable();   // stop 前先摘掉中断，防止对象销毁后中断还往这蹦
	I2CSPIDriverBase::exit_and_cleanup();
}

void MYBMI088_Accelerometer::print_status()
{
	I2CSPIDriverBase::print_status();

	PX4_INFO("FIFO empty interval: %d us (%.1f Hz)", _fifo_empty_interval_us, 1e6 / _fifo_empty_interval_us);

	perf_print_counter(_bad_register_perf);
	perf_print_counter(_bad_transfer_perf);
	perf_print_counter(_fifo_empty_perf);
	perf_print_counter(_fifo_overflow_perf);
	perf_print_counter(_fifo_reset_perf);
	perf_print_counter(_drdy_missed_perf);
}

int MYBMI088_Accelerometer::probe()
{
	// 芯片手册 6.1：加速度计上电默认在 I2C 模式，要在 CSB1 上给一个上升沿才切到 SPI。
	// 所以第一次读返回垃圾值，纯粹为了触发切换；第二次读才是真 ID
	RegisterRead(Register::ACC_CHIP_ID);

	const uint8_t ACC_CHIP_ID = RegisterRead(Register::ACC_CHIP_ID);

	if (ACC_CHIP_ID == ID_088) {
		DEVICE_DEBUG("BMI088 Accel");

	} else if (ACC_CHIP_ID == ID_090L) {
		DEVICE_DEBUG("BMI090L Accel");

	} else {
		DEVICE_DEBUG("unexpected ACC_CHIP_ID 0x%02x", ACC_CHIP_ID);
		return PX4_ERROR;
	}

	return PX4_OK;
}

void MYBMI088_Accelerometer::RunImpl()
{
	const hrt_abstime now = hrt_absolute_time();

	switch (_state) {
	case STATE::RESET:
		// 软复位：往 ACC_SOFTRESET 写 0xB6
		RegisterWrite(Register::ACC_SOFTRESET, 0xB6);
		DataReadyInterruptDisable();           // 复位期间中断摘掉，别来捣乱
		_reset_timestamp = now;
		_failure_count = 0;
		_state = STATE::WAIT_FOR_RESET;
		ScheduleDelayed(1_ms);                 // 1ms 后所有配置寄存器恢复默认值
		break;

	case STATE::WAIT_FOR_RESET:
		if ((RegisterRead(Register::ACC_CHIP_ID) == ID_088) || (RegisterRead(Register::ACC_CHIP_ID) == ID_090L)) {
			// ACC_PWR_CONF 写 0：关低功耗、让传感器上电
			RegisterWrite(Register::ACC_PWR_CONF, 0);

			_state = STATE::CONFIGURE;
			ScheduleDelayed(10_ms);

		} else {
			if (hrt_elapsed_time(&_reset_timestamp) > 1000_ms) {
				PX4_DEBUG("Reset failed, retrying");
				_state = STATE::RESET;
				ScheduleDelayed(100_ms);

			} else {
				PX4_DEBUG("Reset not complete, check again in 10 ms");
				ScheduleDelayed(10_ms);
			}
		}

		break;

	case STATE::CONFIGURE:
		if (Configure()) {
			_state = STATE::FIFO_RESET;
			ScheduleDelayed(10_ms);

		} else {
			if (hrt_elapsed_time(&_reset_timestamp) > 1000_ms) {
				PX4_DEBUG("Configure failed, resetting");
				_state = STATE::RESET;

			} else {
				PX4_DEBUG("Configure failed, retrying");
			}

			ScheduleDelayed(100_ms);
		}

		break;

	case STATE::FIFO_RESET:
		_state = STATE::FIFO_READ;

		FIFOReset();

		// 两条读数据路线：
		if (DataReadyInterruptConfigure()) {
			// 路线A：DRDY 中断驱动——数据到水位，引脚踢一脚，中断里记采样时刻
			_data_ready_interrupt_enabled = true;
			ScheduleDelayed(100_ms);   // 备份闹钟 = 看门狗：中断要是哑了，100ms 后还能来兜底

		} else {
			// 路线B：没配中断引脚 → 纯轮询，按空转间隔周期来
			_data_ready_interrupt_enabled = false;
			ScheduleOnInterval(_fifo_empty_interval_us, _fifo_empty_interval_us);
		}

		break;

	case STATE::FIFO_READ: {
			hrt_abstime timestamp_sample = now;
			uint8_t samples = 0;

			if (_data_ready_interrupt_enabled) {
				// 中断路线：把中断记的采样时刻"原子地"取出来，同时清零
				const hrt_abstime drdy_timestamp_sample = _drdy_timestamp_sample.fetch_and(0);

				// 时刻还算新鲜（没超过空转间隔）→ 就用它，并读预定数量的样本
				if ((now - drdy_timestamp_sample) < _fifo_empty_interval_us) {
					timestamp_sample = drdy_timestamp_sample;
					samples = _fifo_samples;

				} else {
					perf_count(_drdy_missed_perf);   // 时刻太旧 = 中断来了但没人及时处理
				}

				// 看门狗闹钟往后推：正常情况下次中断会先到，这行永远只是兜底
				ScheduleDelayed(_fifo_empty_interval_us * 2);
			}

			if (samples == 0) {
				// 轮询路线（或中断漏拍后）：直接查 FIFO 里现在有多少字节
				const uint16_t fifo_byte_counter = FIFOReadCount();

				if (fifo_byte_counter >= FIFO::SIZE) {
					FIFOReset();                       // 满了（>1024B）= 已经溢出，清掉重来
					perf_count(_fifo_overflow_perf);

				} else if ((fifo_byte_counter == 0) || (fifo_byte_counter == 0x8000)) {
					// 0x8000 是"空 FIFO"的官方标记值
					perf_count(_fifo_empty_perf);

				} else {
					samples = fifo_byte_counter / sizeof(FIFO::DATA);   // 字节数 → 样本数

					// 容忍轻微抖动：只比预期多 1 个样本时，留到下一轮读
					if (samples == _fifo_samples + 1) {
						timestamp_sample -= static_cast<int>(FIFO_SAMPLE_DT);
						samples--;
					}

					if (samples > FIFO_MAX_SAMPLES) {
						// 样本比缓冲还多（不完全是溢出，但超预期）→ 也清掉重来
						FIFOReset();
						perf_count(_fifo_overflow_perf);
						samples = 0;
					}
				}
			}

			bool success = false;

			if (samples >= 1) {
				if (FIFORead(timestamp_sample, samples)) {
					success = true;

					if (_failure_count > 0) {
						_failure_count--;              // 成功一次，失败计数回退一格
					}
				}
			}

			if (!success) {
				_failure_count++;

				// 连续失败 >10 次：芯片状态可疑，整机回炉
				if (_failure_count > 10) {
					Reset();
					return;
				}
			}

			if (!success || hrt_elapsed_time(&_last_config_check_timestamp) > 100_ms) {
				// 刚失败或距上次抽查满 100ms：回读一个配置寄存器验证（十行轮流查）
				if (RegisterCheck(_register_cfg[_checked_register])) {
					_last_config_check_timestamp = now;
					_checked_register = (_checked_register + 1) % size_register_cfg;

				} else {
					perf_count(_bad_register_perf);
					Reset();
				}

			} else {
				// 一切正常时顺手干点杂活：约每秒更新一次芯片温度
				if (hrt_elapsed_time(&_temperature_update_timestamp) >= 1_s) {
					UpdateTemperature();
					_temperature_update_timestamp = now;
				}
			}
		}

		break;
	}
}

void MYBMI088_Accelerometer::ConfigureAccel()
{
	// ACC_RANGE 寄存器低两位 = 量程码；读出当前值再换算比例系数
	const uint8_t ACC_RANGE = RegisterRead(Register::ACC_RANGE) & (Bit1 | Bit0);

	switch (ACC_RANGE) {
	case acc_range_3g:
		_px4_accel.set_scale(CONSTANTS_ONE_G * (powf(2, ACC_RANGE + 1) * 1.5f) / 32768.f);
		_px4_accel.set_range(3.f * CONSTANTS_ONE_G);
		break;

	case acc_range_6g:
		_px4_accel.set_scale(CONSTANTS_ONE_G * (powf(2, ACC_RANGE + 1) * 1.5f) / 32768.f);
		_px4_accel.set_range(6.f * CONSTANTS_ONE_G);
		break;

	case acc_range_12g:
		_px4_accel.set_scale(CONSTANTS_ONE_G * (powf(2, ACC_RANGE + 1) * 1.5f) / 32768.f);
		_px4_accel.set_range(12.f * CONSTANTS_ONE_G);
		break;

	case acc_range_24g:
		_px4_accel.set_scale(CONSTANTS_ONE_G * (powf(2, ACC_RANGE + 1) * 1.5f) / 32768.f);
		_px4_accel.set_range(24.f * CONSTANTS_ONE_G);
		break;
	}
}

void MYBMI088_Accelerometer::ConfigureSampleRate(int sample_rate)
{
	// 按"单样本间隔的整数倍"向下取整，算空转间隔（μs）
	const float min_interval = FIFO_SAMPLE_DT;
	_fifo_empty_interval_us = math::max(roundf((1e6f / (float)sample_rate) / min_interval) * min_interval, min_interval);

	// 一次读几个样本：空转间隔 ÷ 单样本间隔，且不超过一次能搬的上限
	_fifo_samples = math::min((float)_fifo_empty_interval_us / (1e6f / RATE), (float)FIFO_MAX_SAMPLES);

	// 用实际样本数反算空转间隔（μs）
	_fifo_empty_interval_us = _fifo_samples * (1e6f / RATE);

	ConfigureFIFOWatermark(_fifo_samples);
}

void MYBMI088_Accelerometer::ConfigureFIFOWatermark(uint8_t samples)
{
	// 水位（FIFO_WTM）是 13 位、单位是字节：攒够这么多字节，芯片就触发一次 DRDY
	const uint16_t fifo_watermark_threshold = samples * sizeof(FIFO::DATA);

	for (auto &r : _register_cfg) {
		if (r.reg == Register::FIFO_WTM_0) {
			r.set_bits = fifo_watermark_threshold & 0x00FF;   // 水位 [7:0]
			r.clear_bits = ~r.set_bits;

		} else if (r.reg == Register::FIFO_WTM_1) {
			r.set_bits = (fifo_watermark_threshold & 0x0700) >> 8;   // 水位 [12:8]
			r.clear_bits = ~r.set_bits;
		}
	}
}

bool MYBMI088_Accelerometer::Configure()
{
	// 先写配置表（每个寄存器读-改-写），再逐个回读验证，最后按量程换算比例
	for (const auto &reg_cfg : _register_cfg) {
		RegisterSetAndClearBits(reg_cfg.reg, reg_cfg.set_bits, reg_cfg.clear_bits);
	}

	bool success = true;

	for (const auto &reg_cfg : _register_cfg) {
		if (!RegisterCheck(reg_cfg)) {
			success = false;
		}
	}

	ConfigureAccel();

	return success;
}

int MYBMI088_Accelerometer::DataReadyInterruptCallback(int irq, void *context, void *arg)
{
	static_cast<MYBMI088_Accelerometer *>(arg)->DataReady();
	// arg = 注册时塞进去的 this：中断回调是裸函数指针（不能是成员函数），靠参数把对象带回来
	return 0;
}

void MYBMI088_Accelerometer::DataReady()
{
	// 中断上下文里只干两件快事：记采样时刻 + 预约 RunImpl。
	// 不能在这里读 FIFO（SPI 传输太慢，会堵死中断线）
	_drdy_timestamp_sample.store(hrt_absolute_time());
	ScheduleNow();
}

bool MYBMI088_Accelerometer::DataReadyInterruptConfigure()
{
	if (_drdy_gpio == 0) {
		return false;   // 板级没配 DRDY 引脚 → 没有中断可用
	}

	// 把 DRDY 引脚注册成下降沿触发的中断（芯片数据攒够水位时引脚拉低）
	return px4_arch_gpiosetevent(_drdy_gpio, false, true, true, &DataReadyInterruptCallback, this) == 0;
}

bool MYBMI088_Accelerometer::DataReadyInterruptDisable()
{
	if (_drdy_gpio == 0) {
		return false;
	}

	return px4_arch_gpiosetevent(_drdy_gpio, false, false, false, nullptr, nullptr) == 0;
}

bool MYBMI088_Accelerometer::RegisterCheck(const register_config_t &reg_cfg)
{
	bool success = true;

	const uint8_t reg_value = RegisterRead(reg_cfg.reg);

	if (reg_cfg.set_bits && ((reg_value & reg_cfg.set_bits) != reg_cfg.set_bits)) {
		PX4_DEBUG("0x%02hhX: 0x%02hhX (0x%02hhX not set)", (uint8_t)reg_cfg.reg, reg_value, reg_cfg.set_bits);
		success = false;
	}

	if (reg_cfg.clear_bits && ((reg_value & reg_cfg.clear_bits) != 0)) {
		PX4_DEBUG("0x%02hhX: 0x%02hhX (0x%02hhX not cleared)", (uint8_t)reg_cfg.reg, reg_value, reg_cfg.clear_bits);
		success = false;
	}

	return success;
}

uint8_t MYBMI088_Accelerometer::RegisterRead(Register reg)
{
	// 芯片手册 6.1.2：加速度计的 SPI 读是"延迟应答"——发完命令字节后，
	// 要先发一个哑字节，芯片才把真正的寄存器内容吐在第三个字节
	uint8_t cmd[3] {};
	cmd[0] = static_cast<uint8_t>(reg) | DIR_READ;   // 命令字节：寄存器号 | 读标志 0x80
	// cmd[1] 哑字节
	transfer(cmd, cmd, sizeof(cmd));                 // 收发同一缓冲：发 3 字节，收回来的覆盖它
	return cmd[2];
}

void MYBMI088_Accelerometer::RegisterWrite(Register reg, uint8_t value)
{
	uint8_t cmd[2] { (uint8_t)reg, value };
	transfer(cmd, cmd, sizeof(cmd));
}

void MYBMI088_Accelerometer::RegisterSetAndClearBits(Register reg, uint8_t setbits, uint8_t clearbits)
{
	const uint8_t orig_val = RegisterRead(reg);

	uint8_t val = (orig_val & ~clearbits) | setbits;

	if (orig_val != val) {
		RegisterWrite(reg, val);
	}
}

uint16_t MYBMI088_Accelerometer::FIFOReadCount()
{
	// 两个长度寄存器拼 14 位 FIFO 字节计数（同样要先发哑字节）
	uint8_t fifo_len_buf[4] {};
	fifo_len_buf[0] = static_cast<uint8_t>(Register::FIFO_LENGTH_0) | DIR_READ;
	// fifo_len_buf[1] 哑字节

	if (transfer(&fifo_len_buf[0], &fifo_len_buf[0], sizeof(fifo_len_buf)) != PX4_OK) {
		perf_count(_bad_transfer_perf);
		return 0;
	}

	const uint8_t FIFO_LENGTH_0 = fifo_len_buf[2];        // 字节计数 [7:0]
	const uint8_t FIFO_LENGTH_1 = fifo_len_buf[3] & 0x3F; // 字节计数 [13:8]（只用低 6 位）

	return combine(FIFO_LENGTH_1, FIFO_LENGTH_0);
}

bool MYBMI088_Accelerometer::FIFORead(const hrt_abstime &timestamp_sample, uint8_t samples)
{
	// 一次 SPI 传输连命令带头一起读：4 字节头（命令+哑+FIFO 计数×2）+ 样本区
	FIFOTransferBuffer buffer{};
	const size_t transfer_size = math::min(samples * sizeof(FIFO::DATA) + 4, FIFO::SIZE);

	if (transfer((uint8_t *)&buffer, (uint8_t *)&buffer, transfer_size) != PX4_OK) {
		perf_count(_bad_transfer_perf);
		return false;
	}

	const size_t fifo_byte_counter = combine(buffer.FIFO_LENGTH_1 & 0x3F, buffer.FIFO_LENGTH_0);

	// 0x8000 = 空 FIFO 的官方标记
	if (fifo_byte_counter == 0x8000) {
		perf_count(_fifo_empty_perf);
		return false;

	} else if (fifo_byte_counter >= FIFO::SIZE) {
		perf_count(_fifo_overflow_perf);
		return false;
	}

	// 组装要发布的 FIFO 消息
	sensor_accel_fifo_s accel{};
	accel.timestamp_sample = timestamp_sample;
	accel.samples = 0;
	accel.dt = FIFO_SAMPLE_DT;

	// 从样本区开头逐帧解析。FIFO 里不只有数据帧，还有跳过/时间戳/配置等杂帧，
	// 靠每个帧头的头字节分辨类型、算出步长
	uint8_t *data_buffer = (uint8_t *)&buffer.f[0];
	unsigned fifo_buffer_index = 0;

	while (fifo_buffer_index < math::min(fifo_byte_counter, transfer_size - 4)) {
		switch (data_buffer[fifo_buffer_index] & 0xFC) {   // 头字节高 6 位 = 帧类型
		case FIFO::header::sensor_data_frame: {
				// 加速度数据帧：1 字节头 + 6 字节 XYZ（7 字节一帧）
				FIFO::DATA *fifo_sample = (FIFO::DATA *)&data_buffer[fifo_buffer_index];
				const int16_t accel_x = combine(fifo_sample->ACC_X_MSB, fifo_sample->ACC_X_LSB);
				const int16_t accel_y = combine(fifo_sample->ACC_Y_MSB, fifo_sample->ACC_Y_LSB);
				const int16_t accel_z = combine(fifo_sample->ACC_Z_MSB, fifo_sample->ACC_Z_LSB);

				// 芯片坐标系：+x 前、+y 左、+z 上。机身要 +x 前、+y 右、+z 下（右手系）
				// → y、z 取反；INT16_MIN 取反会溢出，特判成 INT16_MAX
				accel.x[accel.samples] = accel_x;
				accel.y[accel.samples] = (accel_y == INT16_MIN) ? INT16_MAX : -accel_y;
				accel.z[accel.samples] = (accel_z == INT16_MIN) ? INT16_MAX : -accel_z;
				accel.samples++;

				fifo_buffer_index += 7;   // 跳过整帧，看下一帧
			}
			break;

		case FIFO::header::skip_frame:
			// 跳过帧：2 字节
			PX4_DEBUG("Skip Frame");
			fifo_buffer_index += 2;
			break;

		case FIFO::header::sensor_time_frame:
			// 传感器时间帧：4 字节
			PX4_DEBUG("Sensortime Frame");
			fifo_buffer_index += 4;
			break;

		case FIFO::header::FIFO_input_config_frame:
			// FIFO 输入配置帧：2 字节
			PX4_DEBUG("FIFO input config Frame");
			fifo_buffer_index += 2;
			break;

		case FIFO::header::sample_drop_frame:
			// 丢样本帧：2 字节
			PX4_DEBUG("Sample drop Frame");
			fifo_buffer_index += 2;
			break;

		default:
			fifo_buffer_index++;   // 不认识的头：挪一格再试
			break;
		}
	}

	// 把错误计数器汇总进消息的 error_count
	_px4_accel.set_error_count(perf_event_count(_bad_register_perf) + perf_event_count(_bad_transfer_perf) +
				   perf_event_count(_fifo_empty_perf) + perf_event_count(_fifo_overflow_perf));

	if (accel.samples > 0) {
		_px4_accel.updateFIFO(accel);   // 一次性发布这批样本
		return true;
	}

	return false;
}

void MYBMI088_Accelerometer::FIFOReset()
{
	perf_count(_fifo_reset_perf);

	// 往 ACC_SOFTRESET 写 0xB0 = 只清 FIFO（和 0xB6 全芯片复位不同）
	RegisterWrite(Register::ACC_SOFTRESET, 0xB0);

	// 清掉中断记的旧采样时刻，防止下一轮误用
	_drdy_timestamp_sample.store(0);
}

void MYBMI088_Accelerometer::UpdateTemperature()
{
	// 温度是 11 位补码，存在 0x22/0x23 两个寄存器（读也要哑字节）
	uint8_t temperature_buf[4] {};
	temperature_buf[0] = static_cast<uint8_t>(Register::TEMP_MSB) | DIR_READ;
	// temperature_buf[1] 哑字节

	if (transfer(&temperature_buf[0], &temperature_buf[0], sizeof(temperature_buf)) != PX4_OK) {
		perf_count(_bad_transfer_perf);
		return;
	}

	const uint8_t TEMP_MSB = temperature_buf[2];
	const uint8_t TEMP_LSB = temperature_buf[3];

	// 手册 5.3.7：11 位补码拼出来（MSB×8 + LSB/32），再转成有符号
	uint16_t Temp_uint11 = (TEMP_MSB * 8) + (TEMP_LSB / 32);
	int16_t Temp_int11 = 0;

	if (Temp_uint11 > 1023) {
		Temp_int11 = Temp_uint11 - 2048;   // 补码符号扩展

	} else {
		Temp_int11 = Temp_uint11;
	}

	float temperature = (Temp_int11 * 0.125f) + 23.f;   // 0.125°C/LSB，加 23°C 偏移

	if (PX4_ISFINITE(temperature)) {
		_px4_accel.set_temperature(temperature);

	} else {
		perf_count(_bad_transfer_perf);
	}
}

} // namespace Bosch::BMI088::Accelerometer
