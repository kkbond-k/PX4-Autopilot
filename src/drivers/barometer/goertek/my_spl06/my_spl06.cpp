// my_spl06 实现文件：函数体都在这（声明在 my_spl06.hpp）
//
// 对照三处官方源码：
//   SPL06.cpp      —— init / calibrate / collect / RunImpl 的算法（照抄）
//   SPL06_I2C.cpp  —— get_reg / set_reg / read 的 transfer 写法（照抄）
//   QMC5883L.cpp   —— 双继承 device::I2C + I2CSPIDriver 的框架（I2C(config), I2CSPIDriver(config)）

#include "my_spl06.hpp"

#include <errno.h>                              // EIO：I/O 错误码

#include <px4_platform_common/log.h>           // PX4_INFO / PX4_ERR / PX4_DEBUG 日志宏
#include <px4_platform_common/time.h>          // px4_usleep：睡多少微秒

// 配置寄存器要写的值（位布局见官方 SPL06.hpp:77-108 的注释）
static constexpr uint8_t SPL06_PRS_CFG      = (4 << 4) | 4;           // 压力：16 次/s + 16 次过采样
static constexpr uint8_t SPL06_TMP_CFG      = (1 << 7) | (4 << 4) | 0; // 温度：外部传感器 + 16 次/s + 单次采样
static constexpr uint8_t SPL06_RESET_VALUE  = 9;                      // 复位命令（官方 spl06.h:44）
static constexpr uint8_t SPL06_ID_VALUE     = 0x10;                   // 芯片 ID 应是 0x10（官方 spl06.h:43）

// 工厂：new 出对象 → init() → 失败 delete 返回 nullptr（框架对 instantiate 的合同）
I2CSPIDriverBase *MYSPL06::instantiate(const I2CSPIDriverConfig &config, int runtime_instance)
{
	MYSPL06 *instance = new MYSPL06(config);

	if (!instance) {
		PX4_ERR("alloc failed");
		return nullptr;
	}

	if (instance->init() != PX4_OK) {
		delete instance;
		return nullptr;
	}

	return instance;
}

MYSPL06::MYSPL06(const I2CSPIDriverConfig &config) :
	I2C(config),            // 构造继承①：device::I2C 拿到总线身份 + transfer 收发
	I2CSPIDriver(config)    // 构造继承②：调度框架，config 存进基类
{
}

// 步骤1：三个寄存器读写原语（对照官方 SPL06_I2C.cpp:80-100）
// I2C 规律：写寄存器 = 发 2 字节 [寄存器地址, 数据]；读寄存器 = 发 1 字节地址、收 1 字节
uint8_t MYSPL06::get_reg(uint8_t addr)
{
	uint8_t cmd[2] = { (uint8_t)(addr), 0 };
	transfer(&cmd[0], 1, &cmd[1], 1);   // 发出地址字节，收 1 字节放进 cmd[1]

	return cmd[1];
}

int MYSPL06::set_reg(uint8_t value, uint8_t addr)
{
	uint8_t cmd[2] = { (uint8_t)(addr), value };
	return transfer(cmd, sizeof(cmd), nullptr, 0);   // 只发不收，recv 给 nullptr
}

int MYSPL06::read(uint8_t addr, uint8_t *buf, uint8_t len)
{
	return transfer(&addr, 1, buf, len);   // 发 1 字节地址，连续收 len 字节
}

// 步骤2：上电初始化（官方 SPL06.cpp:137-181）
int MYSPL06::init()
{
	// 先开底层 I2C 总线（device::I2C 的默认实现；QMC5883L.cpp 同款开头）
	int ret = I2C::init();

	if (ret != PX4_OK) {
		PX4_ERR("I2C init failed (%i)", ret);
		return ret;
	}

	// 复位芯片：往复位寄存器写 9，等 10ms
	set_reg(SPL06_RESET_VALUE, SPL06_ADDR_RESET);
	px4_usleep(10000);

	// 查芯片 ID：0x0D 读出来应是 0x10；读不到 = 总线上没这块芯片（地址错/没上电/线不通）
	if (get_reg(SPL06_ADDR_ID) != SPL06_ID_VALUE) {
		PX4_DEBUG("id of your baro is not: 0x%02x", SPL06_ID_VALUE);
		return -EIO;
	}

	// 等校准系数就绪：MEAS_CFG 的 bit7+bit6 都置 1 才行，最多试 5 次、每次隔 10ms
	int8_t tries = 5;

	while (tries--) {
		uint8_t meas_cfg = get_reg(SPL06_ADDR_MEAS_CFG);

		if ((meas_cfg & (1 << 7)) && (meas_cfg & (1 << 6))) {
			break;
		}

		px4_usleep(10000);
	}

	if (tries < 0) {
		PX4_DEBUG("spl06 cal failed");
		return -EIO;
	}

	// 读 18 字节校准系数 → 拼成 9 个补偿值
	calibrate();

	// 配置压力/温度测量。比例系数必须和过采样次数配套：
	// 16 次过采样 → kp=253952；温度单次采样 → kt=524288（官方 SPL06.hpp:74-75 的表）
	set_reg(SPL06_PRS_CFG, SPL06_ADDR_PRS_CFG);
	_kp = 253952.0f;
	set_reg(SPL06_TMP_CFG, SPL06_ADDR_TMP_CFG);
	_kt = 524288.0f;

	// CFG_REG 写 1<<2：过采样 >8 次时配合的数据移位；MEAS_CFG 写 7：连续测量模式开跑
	set_reg(1 << 2, SPL06_ADDR_CFG_REG);
	set_reg(7, SPL06_ADDR_MEAS_CFG);

	// 立刻排一次 Run()：init 一结束就开始采集
	ScheduleNow();

	return PX4_OK;
}

// 步骤2：读 18 字节校准系数，按位布局切成 9 个值（官方 SPL06.cpp:103-135）
// c0/c1/c01/c11/c20/c21/c30 是 12 位有符号，c00/c10 是 20 位有符号。
// 系数跨字节存放（如 c0 = buf[0] 全部 8 位 + buf[1] 高 4 位），所以先移位拼齐；
// 再看最高位：是 1 说明是负数，把高位全补 1（符号扩展）。
int MYSPL06::calibrate()
{
	uint8_t buf[18] = {};

	if (read(SPL06_ADDR_CAL, buf, sizeof(buf)) != PX4_OK) {
		PX4_DEBUG("read calibration failed");
		return PX4_ERROR;
	}

	_cal.c0 = (uint16_t)buf[0] << 4 | (uint16_t)buf[1] >> 4;
	_cal.c0 = (_cal.c0 & (1 << 11)) ? (0xf000 | _cal.c0) : _cal.c0;

	_cal.c1 = (uint16_t)(buf[1] & 0x0f) << 8 | (uint16_t)buf[2];
	_cal.c1 = (_cal.c1 & (1 << 11)) ? (0xf000 | _cal.c1) : _cal.c1;

	_cal.c00 = (uint32_t)buf[3] << 12 | (uint32_t)buf[4] << 4 | (uint16_t)buf[5] >> 4;
	_cal.c00 = (_cal.c00 & (1 << 19)) ? (0xfff00000 | _cal.c00) : _cal.c00;

	_cal.c10 = (uint32_t)(buf[5] & 0x0f) << 16 | (uint32_t)buf[6] << 8 | (uint32_t)buf[7];
	_cal.c10 = (_cal.c10 & (1 << 19)) ? (0xfff00000 | _cal.c10) : _cal.c10;

	_cal.c01 = (uint16_t)buf[8] << 8 | buf[9];
	_cal.c11 = (uint16_t)buf[10] << 8 | buf[11];
	_cal.c20 = (uint16_t)buf[12] << 8 | buf[13];
	_cal.c21 = (uint16_t)buf[14] << 8 | buf[15];
	_cal.c30 = (uint16_t)buf[16] << 8 | buf[17];

	return PX4_OK;
}

// 步骤3：采集一次：读 6 字节原始数据 → 24 位补码 → 补偿公式 → 发布（官方 SPL06.cpp:198-239）
int MYSPL06::collect()
{
	// 采样完成时刻：读数据前先记，最接近芯片实际完成测量的时刻
	const hrt_abstime timestamp_sample = hrt_absolute_time();

	if (read(SPL06_ADDR_DATA, (uint8_t *)&_data, sizeof(_data)) != PX4_OK) {
		_comms_errors++;
		return PX4_ERROR;
	}

	// 三个字节拼成 24 位原始值（大端）；bit23 是 1 说明是负数，高 8 位补 1（符号扩展）
	int32_t temp_raw = (uint32_t)_data.t_msb << 16 | (uint32_t)_data.t_lsb << 8 | (uint32_t)_data.t_xlsb;
	temp_raw = (temp_raw & (1 << 23)) ? (0xff000000 | temp_raw) : temp_raw;

	int32_t press_raw = (uint32_t)_data.p_msb << 16 | (uint32_t)_data.p_lsb << 8 | (uint32_t)_data.p_xlsb;
	press_raw = (press_raw & (1 << 23)) ? (0xff000000 | press_raw) : press_raw;

	// 数据手册 4.9.3 补偿公式：先除以比例系数归一化，再套二阶多项式
	float ftsc = (float)temp_raw / _kt;
	float fpsc = (float)press_raw / _kp;
	float qua2 = (float)_cal.c10 + fpsc * ((float)_cal.c20 + fpsc * (float)_cal.c30);
	float qua3 = ftsc * fpsc * ((float)_cal.c11 + fpsc * (float)_cal.c21);

	float fp = (float)_cal.c00 + fpsc * qua2 + ftsc * (float)_cal.c01 + qua3;
	float temperature = (float)_cal.c0 * 0.5f + (float)_cal.c1 * ftsc;

	// 步骤4：填 sensor_baro 消息 → publish，EKF 就能收到了
	sensor_baro_s sensor_baro{};
	sensor_baro.timestamp_sample = timestamp_sample;
	sensor_baro.device_id = get_device_id();
	sensor_baro.pressure = fp;
	sensor_baro.temperature = temperature;
	sensor_baro.error_count = _comms_errors;
	sensor_baro.timestamp = hrt_absolute_time();
	_sensor_baro_pub.publish(sensor_baro);

	return PX4_OK;
}

// 步骤4：调度回调：采一次 + 预约下一次（16Hz 轮询，间隔 31.25ms；官方 SPL06.cpp:190-196）
void MYSPL06::RunImpl()
{
	collect();

	ScheduleDelayed(_measure_interval);
}

void MYSPL06::print_status()
{
	I2CSPIDriverBase::print_status();
	PX4_INFO("comms errors: %lu", (unsigned long)_comms_errors);
}