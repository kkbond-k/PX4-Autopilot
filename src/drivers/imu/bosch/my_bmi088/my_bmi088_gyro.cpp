// my_bmi088_gyro 实现文件：陀螺仪子类——照抄官方 BMI088_Gyroscope.cpp，类名换 MY 前缀
#include "my_bmi088_gyro.hpp"

using namespace time_literals;   // 10_ms / 30_ms / 100_ms / 1000_ms 时间字面量

// 和官方一样：函数体放进寄存器命名空间，函数体里的 Register/FIFO/位定义才不用写全名
namespace Bosch::BMI088::Gyroscope
{

MYBMI088_Gyroscope::MYBMI088_Gyroscope(const I2CSPIDriverConfig &config) :
	MYBMI088(config),                                 // 基类先初始化：SPI + 调度 + DRDY 引脚号
	_px4_gyro(get_device_id(), config.rotation)       // 发布帮手：设备 ID + 安装朝向
{
	if (config.drdy_gpio != 0) {   // 板级配了 DRDY 引脚才需要统计"漏拍"
		_drdy_missed_perf = perf_alloc(PC_COUNT, MODULE_NAME "_gyro: DRDY missed");
	}

	ConfigureSampleRate(_px4_gyro.get_max_rate_hz());   // 按官方帮手的最高速率算 FIFO 水位
}

MYBMI088_Gyroscope::~MYBMI088_Gyroscope()
{
	perf_free(_bad_register_perf);
	perf_free(_bad_transfer_perf);
	perf_free(_fifo_empty_perf);
	perf_free(_fifo_overflow_perf);
	perf_free(_fifo_reset_perf);
	perf_free(_drdy_missed_perf);
}

void MYBMI088_Gyroscope::exit_and_cleanup()
{
	DataReadyInterruptDisable();   // stop 前先摘掉中断，防止对象销毁后中断还往这蹦
	I2CSPIDriverBase::exit_and_cleanup();
}

void MYBMI088_Gyroscope::print_status()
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

int MYBMI088_Gyroscope::probe()
{
	// 陀螺仪上电就在 SPI 模式，直接读一次 ID（0x0F）；不像加速度计要先哑读一脚切模式
	const uint8_t chipid = RegisterRead(Register::GYRO_CHIP_ID);

	if (chipid != ID) {
		DEVICE_DEBUG("unexpected GYRO_CHIP_ID 0x%02x", chipid);
		return PX4_ERROR;
	}

	return PX4_OK;
}

void MYBMI088_Gyroscope::RunImpl()
{
	const hrt_abstime now = hrt_absolute_time();

	switch (_state) {
	case STATE::RESET:
		// 软复位：往 GYRO_SOFTRESET 写 0xB6，30ms 后所有配置寄存器恢复默认值
		RegisterWrite(Register::GYRO_SOFTRESET, 0xB6);
		DataReadyInterruptDisable();           // 复位期间中断摘掉，别来捣乱
		_reset_timestamp = now;
		_failure_count = 0;
		_state = STATE::WAIT_FOR_RESET;
		ScheduleDelayed(30_ms);
		break;

	case STATE::WAIT_FOR_RESET:
		if ((RegisterRead(Register::GYRO_CHIP_ID) == ID)) {
			// 复位完成 → 去配置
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
			// 配置成功 → 清 FIFO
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
		// 配置成功 → 开始从 FIFO 读数据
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
			hrt_abstime timestamp_sample = 0;

			if (_data_ready_interrupt_enabled) {
				// 中断路线：把中断记的采样时刻"原子地"取出来，同时清零
				const hrt_abstime drdy_timestamp_sample = _drdy_timestamp_sample.fetch_and(0);

				// 时刻还算新鲜（没超过空转间隔）→ 就用它
				if ((now - drdy_timestamp_sample) < _fifo_empty_interval_us) {
					timestamp_sample = drdy_timestamp_sample;

				} else {
					perf_count(_drdy_missed_perf);   // 时刻太旧 = 中断来了但没人及时处理
				}

				// 看门狗闹钟往后推：正常情况下次中断会先到，这行永远只是兜底
				ScheduleDelayed(_fifo_empty_interval_us * 2);
			}

			// 不管哪条路线，都查一遍 FIFO 状态寄存器（陀螺仪没有字节计数寄存器，靠这个判断）
			bool success = false;
			const uint8_t FIFO_STATUS = RegisterRead(Register::FIFO_STATUS);

			if (FIFO_STATUS & FIFO_STATUS_BIT::Fifo_overrun) {
				// 溢出标志 → 清掉重来
				FIFOReset();
				perf_count(_fifo_overflow_perf);

			} else {
				// 低 7 位 = 帧计数器：FIFO 里现在有多少个 6 字节帧
				const uint8_t fifo_frame_counter = FIFO_STATUS & FIFO_STATUS_BIT::Fifo_frame_counter;

				if (fifo_frame_counter > FIFO_MAX_SAMPLES) {
					// 不算真溢出，但比预期/能发布的多 → 也清掉重来
					FIFOReset();
					perf_count(_fifo_overflow_perf);

				} else if (fifo_frame_counter == 0) {
					perf_count(_fifo_empty_perf);

				} else if (fifo_frame_counter >= 1) {

					uint8_t samples = fifo_frame_counter;

					// 容忍轻微抖动：只比预期多 1 个样本时，留到下一轮读
					if (samples == _fifo_samples + 1) {
						// 中断给的采样时刻本来就对应 _fifo_samples 个样本；
						// 轮询路线（时刻还是 0）则从 now 往回推一个样本间隔
						if (timestamp_sample == 0) {
							timestamp_sample = now - static_cast<int>(FIFO_SAMPLE_DT);
						}

						samples--;
					}

					// 轮询路线时刻还是 0 → 直接用 now
					if (FIFORead((timestamp_sample == 0) ? now : timestamp_sample, samples)) {
						success = true;

						if (_failure_count > 0) {
							_failure_count--;              // 成功一次，失败计数回退一格
						}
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
				// 刚失败或距上次抽查满 100ms：回读一个配置寄存器验证（八行轮流查）
				if (RegisterCheck(_register_cfg[_checked_register])) {
					_last_config_check_timestamp = now;
					_checked_register = (_checked_register + 1) % size_register_cfg;

				} else {
					// 抽查没过 → 强制复位
					perf_count(_bad_register_perf);
					Reset();
				}
			}
		}

		break;
	}
}

void MYBMI088_Gyroscope::ConfigureGyro()
{
	// GYRO_RANGE 低四位 = 量程码；读出当前值再换算比例系数（原始值 → 弧度/秒）
	const uint8_t GYRO_RANGE = RegisterRead(Register::GYRO_RANGE) & (Bit3 | Bit2 | Bit1 | Bit0);

	switch (GYRO_RANGE) {
	case gyro_range_2000_dps:
		_px4_gyro.set_scale(math::radians(1.f / 16.384f));
		_px4_gyro.set_range(math::radians(2000.f));
		break;

	case gyro_range_1000_dps:
		_px4_gyro.set_scale(math::radians(1.f / 32.768f));
		_px4_gyro.set_range(math::radians(1000.f));
		break;

	case gyro_range_500_dps:
		_px4_gyro.set_scale(math::radians(1.f / 65.536f));
		_px4_gyro.set_range(math::radians(500.f));
		break;

	case gyro_range_250_dps:
		_px4_gyro.set_scale(math::radians(1.f / 131.072f));
		_px4_gyro.set_range(math::radians(250.f));
		break;

	case gyro_range_125_dps:
		_px4_gyro.set_scale(math::radians(1.f / 262.144f));
		_px4_gyro.set_range(math::radians(125.f));
		break;
	}
}

void MYBMI088_Gyroscope::ConfigureSampleRate(int sample_rate)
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

void MYBMI088_Gyroscope::ConfigureFIFOWatermark(uint8_t samples)
{
	// 水位只存一行（FIFO_CONFIG_0 低 7 位），单位是帧数（不像加速度计按字节算）
	for (auto &r : _register_cfg) {
		if (r.reg == Register::FIFO_CONFIG_0) {
			r.set_bits = samples;
			r.clear_bits = ~r.set_bits;
		}
	}
}

bool MYBMI088_Gyroscope::Configure()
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

	ConfigureGyro();

	return success;
}

int MYBMI088_Gyroscope::DataReadyInterruptCallback(int irq, void *context, void *arg)
{
	static_cast<MYBMI088_Gyroscope *>(arg)->DataReady();
	// arg = 注册时塞进去的 this：中断回调是裸函数指针（不能是成员函数），靠参数把对象带回来
	return 0;
}

void MYBMI088_Gyroscope::DataReady()
{
	// 中断上下文里只干两件快事：记采样时刻 + 预约 RunImpl。
	// 不能在这里读 FIFO（SPI 传输太慢，会堵死中断线）
	_drdy_timestamp_sample.store(hrt_absolute_time());
	ScheduleNow();
}

bool MYBMI088_Gyroscope::DataReadyInterruptConfigure()
{
	if (_drdy_gpio == 0) {
		return false;   // 板级没配 DRDY 引脚 → 没有中断可用
	}

	// 把 DRDY 引脚注册成下降沿触发的中断（芯片数据攒够水位时引脚拉低）
	return px4_arch_gpiosetevent(_drdy_gpio, false, true, true, &DataReadyInterruptCallback, this) == 0;
}

bool MYBMI088_Gyroscope::DataReadyInterruptDisable()
{
	if (_drdy_gpio == 0) {
		return false;
	}

	return px4_arch_gpiosetevent(_drdy_gpio, false, false, false, nullptr, nullptr) == 0;
}

bool MYBMI088_Gyroscope::RegisterCheck(const register_config_t &reg_cfg)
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

uint8_t MYBMI088_Gyroscope::RegisterRead(Register reg)
{
	// 陀螺仪的 SPI 读比加速度计简单：2 字节，第二个字节直接就是寄存器内容，不用哑字节
	uint8_t cmd[2] {};
	cmd[0] = static_cast<uint8_t>(reg) | DIR_READ;   // 命令字节：寄存器号 | 读标志 0x80
	transfer(cmd, cmd, sizeof(cmd));                 // 收发同一缓冲：发 2 字节，收回来的覆盖它
	return cmd[1];
}

void MYBMI088_Gyroscope::RegisterWrite(Register reg, uint8_t value)
{
	uint8_t cmd[2] { (uint8_t)reg, value };
	transfer(cmd, cmd, sizeof(cmd));
}

void MYBMI088_Gyroscope::RegisterSetAndClearBits(Register reg, uint8_t setbits, uint8_t clearbits)
{
	const uint8_t orig_val = RegisterRead(reg);

	uint8_t val = (orig_val & ~clearbits) | setbits;

	if (orig_val != val) {
		RegisterWrite(reg, val);
	}
}

bool MYBMI088_Gyroscope::FIFORead(const hrt_abstime &timestamp_sample, uint8_t samples)
{
	// 一次 SPI 传输连命令头一起读：1 字节命令 + 样本区（无哑字节、无计数头）
	FIFOTransferBuffer buffer{};
	const size_t transfer_size = math::min(samples * sizeof(FIFO::DATA) + 1, FIFO::SIZE);

	if (transfer((uint8_t *)&buffer, (uint8_t *)&buffer, transfer_size) != PX4_OK) {
		perf_count(_bad_transfer_perf);
		return false;
	}

	// 组装要发布的 FIFO 消息
	sensor_gyro_fifo_s gyro{};
	gyro.timestamp_sample = timestamp_sample;
	gyro.samples = samples;
	gyro.dt = FIFO_SAMPLE_DT;

	int index = 0;

	for (int i = 0; i < samples; i++) {
		const FIFO::DATA &fifo_sample = buffer.f[i];

		const int16_t gyro_x = combine(fifo_sample.RATE_X_MSB, fifo_sample.RATE_X_LSB);
		const int16_t gyro_y = combine(fifo_sample.RATE_Y_MSB, fifo_sample.RATE_Y_LSB);
		const int16_t gyro_z = combine(fifo_sample.RATE_Z_MSB, fifo_sample.RATE_Z_LSB);

		// 芯片坐标系：+x 前、+y 左、+z 上。机身要 +x 前、+y 右、+z 下（右手系）
		// → y、z 取反；INT16_MIN 取反会溢出，特判成 INT16_MAX
		// 三轴全是 INT16_MIN 的帧是无效帧（芯片标记），整帧跳过
		if (!(gyro_x == INT16_MIN && gyro_y == INT16_MIN && gyro_z == INT16_MIN)) {
			gyro.x[index] = gyro_x;
			gyro.y[index] = (gyro_y == INT16_MIN) ? INT16_MAX : -gyro_y;
			gyro.z[index] = (gyro_z == INT16_MIN) ? INT16_MAX : -gyro_z;
			++index;
		}
	}

	// 把错误计数器汇总进消息的 error_count
	_px4_gyro.set_error_count(perf_event_count(_bad_register_perf) + perf_event_count(_bad_transfer_perf) +
				  perf_event_count(_fifo_empty_perf) + perf_event_count(_fifo_overflow_perf));

	if (index > 0) {
		_px4_gyro.updateFIFO(gyro);   // 一次性发布这批样本
	}

	return true;
}

void MYBMI088_Gyroscope::FIFOReset()
{
	perf_count(_fifo_reset_perf);

	// FIFO_CONFIG_0 写 0：清空 FIFO 缓冲
	RegisterWrite(Register::FIFO_CONFIG_0, 0);

	// FIFO_CONFIG_1 写 0：清溢出标志（芯片规定溢出只能靠写这个寄存器清）
	RegisterWrite(Register::FIFO_CONFIG_1, 0);

	// 清掉中断记的旧采样时刻，防止下一轮误用
	_drdy_timestamp_sample.store(0);

	// 把配置表里这两个寄存器的值恢复回去（水位 + 重新开 FIFO 模式）
	for (const auto &r : _register_cfg) {
		if ((r.reg == Register::FIFO_CONFIG_0) || (r.reg == Register::FIFO_CONFIG_1)) {
			RegisterSetAndClearBits(r.reg, r.set_bits, r.clear_bits);
		}
	}
}

} // namespace Bosch::BMI088::Gyroscope
