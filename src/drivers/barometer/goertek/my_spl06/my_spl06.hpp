// my_spl06 声明文件：只声明"有什么、能干什么"，函数体在 my_spl06.cpp
//
// my_spl06 要补的 5 步（步骤0 骨架之后）：
//   1. 寄存器读写：get_reg / set_reg / read（对照 SPL06_I2C.cpp 的 transfer 写法）
//   2. init()：复位 → 查 ID(0x10) → 等校准系数就绪 → 读 9 个校准系数
//   3. 采集：读 6 字节数据 → 24 位补码 → 补偿公式 → Pa / °C
//   4. RunImpl 定时循环 + publish(sensor_baro)
//   5. 板级接入：px4board 加 CONFIG，rc.board_sensors 换启动命令
#pragma once  // 头文件守卫：同一编译单元里只展开一次，防重复定义

#include <drivers/drv_hrt.h>                   // hrt_abstime：微秒时间戳类型
#include <lib/drivers/device/i2c.h>            // device::I2C：transfer 收发字节
#include <px4_platform_common/i2c_spi_buses.h> // I2CSPIDriver：调度框架；I2CSPIDriverConfig：配置行李箱
#include <uORB/PublicationMulti.hpp>           // uORB 发布器
#include <uORB/topics/sensor_baro.h>           // sensor_baro_s：气压计消息结构

// 寄存器地址（对照官方 spl06.h:43-50）
static constexpr uint8_t SPL06_ADDR_DATA     = 0x00; // 压力+温度数据共 6 字节（0x00~0x05）
static constexpr uint8_t SPL06_ADDR_PRS_CFG  = 0x06; // 压力测量配置（速率+过采样）
static constexpr uint8_t SPL06_ADDR_TMP_CFG  = 0x07; // 温度测量配置（速率+过采样）
static constexpr uint8_t SPL06_ADDR_MEAS_CFG = 0x08; // 测量控制/状态（bit6+bit7 = 校准系数就绪）
static constexpr uint8_t SPL06_ADDR_CFG_REG  = 0x09; // 移位使能（过采样 >8 次时的配合设置）
static constexpr uint8_t SPL06_ADDR_RESET    = 0x0C; // 复位命令
static constexpr uint8_t SPL06_ADDR_ID       = 0x0D; // 芯片 ID（读出来应是 0x10）
static constexpr uint8_t SPL06_ADDR_CAL      = 0x10; // 校准系数（连续 18 字节）

// 两个数据包：布局必须和芯片逐字节一致——#pragma pack(1) 禁止编译器塞空洞
#pragma pack(push, 1)
struct spl06_cal_s {
	int16_t c0, c1;          // 温度补偿系数
	int32_t c00, c10;        // 压力补偿系数（20 位有符号）
	int16_t c01, c11;        // 交叉补偿系数
	int16_t c20, c21, c30;   // 压力二次/交叉项系数
};
struct spl06_data_s {
	uint8_t p_msb, p_lsb, p_xlsb;   // 压力原始值 24 位（大端）
	uint8_t t_msb, t_lsb, t_xlsb;   // 温度原始值 24 位（大端）
};
#pragma pack(pop)

// 复现1 修正：这个版本的 I2CSPIDriverBase 没有寄存器读写原语（没有 read_reg/write_reg），
// 所以像 qmc5883l 一样双继承 device::I2C（transfer 从它来）。
// 官方 spl06 是把 I2C 读写拆进 SPL06_I2C.cpp 的接口类；我们砍掉接口层，直接继承 device::I2C。
class MYSPL06 : public device::I2C,            // 继承①：怎么在 I2C 总线上收发字节
	public I2CSPIDriver<MYSPL06>               // 继承②：什么时候干活（调度），尖括号传自己的类名（CRTP）
{
public: // 给外部的接口：框架、命令行都能调

	MYSPL06(const I2CSPIDriverConfig &config);  // 构造函数：把板级配置（总线/地址/频率）存进对象
	virtual ~MYSPL06() = default;               // 析构函数：= default 让编译器自动生成

	static I2CSPIDriverBase *instantiate(const I2CSPIDriverConfig &config, int runtime_instance);
	// 工厂：new 出对象并立刻 init，返回对象指针

	static void print_usage();                  // 打印命令行用法（参数敲错时调用）

	int init() override;                        // 上电初始化（步骤2：开总线+复位/查ID/读校准系数）
	// init() override 现在合法：device::I2C 有 virtual init()（和 继承  bmi088device::SPI 同理）

	void print_status() override;               // 打印驱动状态（my_spl06 status 命令触发）
	void RunImpl();                             // 调度框架的回调：采集一次 + 预约下一次（不写 override，见步骤0踩坑）

private: // 只有自己用

	uint8_t get_reg(uint8_t addr);              // 读一个寄存器（步骤1）
	int set_reg(uint8_t value, uint8_t addr);   // 写一个寄存器（步骤1）
	int read(uint8_t addr, uint8_t *buf, uint8_t len);  // 从 addr 起连续读 len 字节（步骤1）

	int calibrate();                            // 读 18 字节校准系数 → 切成 9 个值（步骤2）
	int collect();                              // 采集一次 → 补偿公式 → publish（步骤3）

	uORB::PublicationMulti<sensor_baro_s> _sensor_baro_pub{ORB_ID(sensor_baro)};
	// 发布器：往 sensor_baro 主题发消息（步骤4 用它）

	spl06_data_s _data{};                       // 原始数据包（6 字节）
	spl06_cal_s _cal{};                         // 校准系数（9 个值）

	float _kp{253952.0f};                       // 压力比例系数（16 次过采样对应的值）
	float _kt{524288.0f};                       // 温度比例系数（单次采样对应的值）

	uint32_t _comms_errors{0};                  // 通信错误计数（发布到 error_count）

	static constexpr uint32_t _sample_rate{16};                 // 采样率 16 Hz
	static constexpr uint32_t _measure_interval{1000000 / _sample_rate / 2};
	// 31.25 ms：16Hz 的半个周期，官方这么约的（后台连续测量，隔半个周期取一次数）
};
