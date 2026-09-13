// my_qmc5883l 实现文件：函数体都在这（声明在 my_qmc5883l.hpp）
//
// 复现2 照抄官方 QMC5883L.cpp（算法逐行对照），改的只有类名和注释。
// 没有 instantiate()：用框架的模板默认版（new + init，i2c_spi_buses.h:354-366）。

#include "my_qmc5883l.hpp"

#include <px4_platform_common/log.h>   // PX4_DEBUG 日志宏

using namespace time_literals;         // 100_ms、10_ms 这类时间字面量

// 大端拼 16 位：高字节 << 8 | 低字节
static constexpr int16_t combine(uint8_t msb, uint8_t lsb)
{
	return (msb << 8u) | lsb;
}

MYQMC5883L::MYQMC5883L(const I2CSPIDriverConfig &config) :
	I2C(config),                               // 构造继承①：device::I2C 拿到总线身份 + transfer 收发
	I2CSPIDriver(config),                      // 构造继承②：调度框架，config 存进基类
	_px4_mag(get_device_id(), config.rotation) // 发布帮手：设备 ID + 安装朝向（-R 参数来的）
{
}

MYQMC5883L::~MYQMC5883L()
{
	perf_free(_reset_perf);                    // 计数器是 perf_alloc 申请的，析构时逐个还
	perf_free(_bad_register_perf);
	perf_free(_bad_transfer_perf);
}

int MYQMC5883L::init()
{
	int ret = I2C::init();                     // 开底层 I2C 总线

	if (ret != PX4_OK) {
		DEVICE_DEBUG("I2C::init failed (%i)", ret);
		return ret;
	}

	return Reset() ? 0 : -1;                   // 进状态机：从 RESET 状态开始跑
}

bool MYQMC5883L::Reset()
{
	_state = STATE::RESET;                     // 状态拨回 RESET
	ScheduleClear();                           // 先取消所有旧预约（防止叠预约）
	ScheduleNow();                             // 立刻跑一次 RunImpl（走 RESET 分支）
	return true;
}

void MYQMC5883L::print_status()
{
	I2CSPIDriverBase::print_status();

	perf_print_counter(_reset_perf);           // 打印三个计数器的当前值
	perf_print_counter(_bad_register_perf);
	perf_print_counter(_bad_transfer_perf);
}

int MYQMC5883L::probe()
{
	_retries = 1;                              // device 层的重试计数（transfer 失败会用到）

	for (int i = 0; i < 3; i++) {
		// 先裸读一次 0x00（X 低字节），确认总线上有东西应答，再查 ID
		const uint8_t cmd = 0;
		uint8_t buffer{};

		if (transfer(&cmd, 1, &buffer, 1) == PX4_OK) {
			const uint8_t CHIP_ID = RegisterRead(Register::CHIP_ID);

			if (CHIP_ID == Chip_ID) {          // 0x0D 读出来是 0xFF 就认
				return PX4_OK;
			}
		}
	}

	return PX4_ERROR;
}

// 调度回调：状态机走一步（官方 QMC5883L.cpp:107-241）
void MYQMC5883L::RunImpl()
{
	const hrt_abstime now = hrt_absolute_time();

	switch (_state) {
	case STATE::RESET:
		// 软复位：CNTL2 写 SOFT_RST 位（0x80）。复位会把所有寄存器恢复默认值
		RegisterWrite(Register::CNTL2, CNTL2_BIT::SOFT_RST);
		_reset_timestamp = now;                // 记下开始时刻，超时判断用
		_failure_count = 0;
		_state = STATE::WAIT_FOR_RESET;
		perf_count(_reset_perf);               // 复位次数 +1
		ScheduleDelayed(100_ms);               // 等上电复位完成（POR Completion Time）
		break;

	case STATE::WAIT_FOR_RESET:

		// 复位完成的标志：ID 读得到 0xFF，且 SOFT_RST 位已自动清 0（芯片自己清的）
		if ((RegisterRead(Register::CHIP_ID) == Chip_ID)
		    && ((RegisterRead(Register::CNTL2) & CNTL2_BIT::SOFT_RST) == 0)) {

			// 复位成功 → 去配置
			_state = STATE::CONFIGURE;
			ScheduleDelayed(10_ms);

		} else {
			// 复位还没完：总时长超过 1 秒就重来，否则 10ms 后再查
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
			// 配置成功 → 开始按 50 Hz 读（ScheduleOnInterval：此后不用自己续期）
			_state = STATE::READ;
			ScheduleOnInterval(20_ms, 20_ms);

		} else {
			// 配置失败：超 1 秒重头复位，否则 100ms 后重试
			if (hrt_elapsed_time(&_reset_timestamp) > 1000_ms) {
				PX4_DEBUG("Configure failed, resetting");
				_state = STATE::RESET;

			} else {
				PX4_DEBUG("Configure failed, retrying");
			}

			ScheduleDelayed(100_ms);
		}

		break;

	case STATE::READ: {
			struct TransferBuffer {              // 从 0x00 起连续 7 字节的布局（芯片内部地址自动递增）
				uint8_t X_LSB;
				uint8_t X_MSB;
				uint8_t Y_LSB;
				uint8_t Y_MSB;
				uint8_t Z_LSB;
				uint8_t Z_MSB;
				uint8_t STATUS;
			} buffer{};

			bool success = false;
			uint8_t cmd = static_cast<uint8_t>(Register::X_LSB);

			if (transfer(&cmd, 1, (uint8_t *)&buffer, sizeof(buffer)) == PX4_OK) {
				// OVL（溢出位）= 0 才是有效数据（上次数据没被读走，芯片跳过更新了）
				if ((buffer.STATUS & STATUS_BIT::OVL) == 0) {
					int16_t x = combine(buffer.X_MSB, buffer.X_LSB);
					int16_t y = combine(buffer.Y_MSB, buffer.Y_LSB);
					int16_t z = combine(buffer.Z_MSB, buffer.Z_LSB);

					// 数据变了才发布（没变就跳过——省 uORB 总线）
					if (x != _prev_data[0] || y != _prev_data[1] || z != _prev_data[2]) {
						_prev_data[0] = x;
						_prev_data[1] = y;
						_prev_data[2] = z;

						// 传感器朝向：机体前=+X、右=-Y、下=-Z（右手系 → 机体系）
						y = (y == INT16_MIN) ? INT16_MAX : -y; // -y
						z = (z == INT16_MIN) ? INT16_MAX : -z; // -z

						_px4_mag.update(now, x, y, z); // 填 sensor_mag 并 publish

						success = true;

						if (_failure_count > 0) {
							_failure_count--;      // 成功一次，失败计数回退一格
						}
					}
				}

			} else {
				perf_count(_bad_transfer_perf);
			}

			if (!success) {
				_failure_count++;

				// 连续失败 >10 次：整颗芯片状态可疑，强制复位
				if (_failure_count > 10) {
					Reset();
					return;
				}
			}

			// 刚失败过，或距上次抽查满 100ms：回读一个配置寄存器验证（三个轮流查）
			if (!success || hrt_elapsed_time(&_last_config_check_timestamp) > 100_ms) {
				if (RegisterCheck(_register_cfg[_checked_register])) {
					_last_config_check_timestamp = now;
					_checked_register = (_checked_register + 1) % size_register_cfg;

				} else {
					// 配置被改回去了（干扰/掉电抖动），强制复位恢复
					perf_count(_bad_register_perf);
					Reset();
				}
			}
		}

		break;
	}
}

bool MYQMC5883L::Configure()
{
	// 先把配置表全部写进去（每个寄存器读-改-写）
	for (const auto &reg_cfg : _register_cfg) {
		RegisterSetAndClearBits(reg_cfg.reg, reg_cfg.set_bits, reg_cfg.clear_bits);
	}

	// 再逐个回读验证，全对上才算配置成功
	bool success = true;

	for (const auto &reg_cfg : _register_cfg) {
		if (!RegisterCheck(reg_cfg)) {
			success = false;
		}
	}

	_px4_mag.set_scale(1.f / 12000.f); // 12000 LSB/Gauss（量程 ±2G）

	return success;
}

// 回读一个寄存器：置 1 的位必须在，清 0 的位必须不在
bool MYQMC5883L::RegisterCheck(const register_config_t &reg_cfg)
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

// 三个寄存器读写原语（和复现1 的 get_reg/set_reg/read 同一套 transfer 套路）
uint8_t MYQMC5883L::RegisterRead(Register reg)
{
	const uint8_t cmd = static_cast<uint8_t>(reg);
	uint8_t buffer{};
	transfer(&cmd, 1, &buffer, 1);             // 发 1 字节地址，收 1 字节
	return buffer;
}

void MYQMC5883L::RegisterWrite(Register reg, uint8_t value)
{
	uint8_t buffer[2] { (uint8_t)reg, value };
	transfer(buffer, sizeof(buffer), nullptr, 0);  // 发 [地址, 数据] 2 字节，不收
}

void MYQMC5883L::RegisterSetAndClearBits(Register reg, uint8_t setbits, uint8_t clearbits)
{
	const uint8_t orig_val = RegisterRead(reg);    // 读-改-写：整体覆盖会抹掉别的位
	uint8_t val = (orig_val & ~clearbits) | setbits;

	if (orig_val != val) {                         // 值没变就不写（省一次 I2C 交易）
		RegisterWrite(reg, val);
	}
}
