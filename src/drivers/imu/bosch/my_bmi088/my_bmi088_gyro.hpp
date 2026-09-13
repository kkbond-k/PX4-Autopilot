// my_bmi088_gyro 声明文件：陀螺仪子类——照抄官方 BMI088_Gyroscope.hpp，类名换 MY 前缀
#pragma once

#include "my_bmi088.hpp"                                        // 基类：SPI 传输 + 调度 + 状态机成员

#include <lib/drivers/gyroscope/PX4Gyroscope.hpp>               // 官方帮手：填 sensor_gyro 并 publish

#include "Bosch_BMI088_Gyroscope_Registers.hpp"

// 类住在官方命名空间里（照抄官方结构）：accel/gyro 两个寄存器名册里有大量同名定义
// （Register、FIFO、DIR_READ、Bit0~Bit7…），只有放进各自的命名空间才不撞名——
// 基类文件同时包含两个 hpp，用 using namespace 简写会撞出编译错误
namespace Bosch::BMI088::Gyroscope
{

class MYBMI088_Gyroscope : public MYBMI088
{
public:
	MYBMI088_Gyroscope(const I2CSPIDriverConfig &config);
	~MYBMI088_Gyroscope() override;

	void RunImpl() override;       // 还债①：状态机每一步在这走（基类纯虚）
	void print_status() override;  // 还债②：打印状态 + perf 计数器

private:
	void exit_and_cleanup() override;   // stop 时：先关 DRDY 中断再走基类清理

	// —— 采样配置 ——
	static constexpr uint32_t RATE{2000};               // 芯片输出速率 2000 Hz
	static constexpr float FIFO_SAMPLE_DT{1e6f / RATE}; // 相邻两个样本的时间间隔（μs）

	// 一次最多搬多少样本：FIFO 容量（600B）/ 单样本 6B = 100，再受 uORB 消息数组大小的限制
	static constexpr int32_t FIFO_MAX_SAMPLES{math::min(FIFO::SIZE / sizeof(FIFO::DATA), sizeof(sensor_gyro_fifo_s::x) / sizeof(sensor_gyro_fifo_s::x[0]))};

	// —— SPI 传输缓冲：一次 FIFO 读的完整字节流 ——
	// 和加速度计不一样：陀螺仪 SPI 读不用哑字节，也不用回读 FIFO 字节数，1 字节命令头 + 样本区即可
	struct FIFOTransferBuffer {
		uint8_t cmd{static_cast<uint8_t>(Register::FIFO_DATA) | DIR_READ};  // 读命令（最高位置 1）
		FIFO::DATA f[FIFO_MAX_SAMPLES] {};   // 样本区
	};
	static_assert(sizeof(FIFOTransferBuffer) == (1 + FIFO_MAX_SAMPLES *sizeof(FIFO::DATA)));
	// 编译期保证结构体没有空洞——SPI 收发靠逐字节布局，多一个空洞数据就错位

	// 配置表一行（和加速度计同款）：寄存器 + 置 1 位 + 清 0 位
	struct register_config_t {
		Register reg;
		uint8_t set_bits{0};
		uint8_t clear_bits{0};
	};

	int probe() override;   // device::SPI 虚函数：查芯片 ID（0x0F，陀螺仪上电就在 SPI 模式，不用哑读）

	bool Configure();       // 写配置表 + 回读验证 + 量程换算
	void ConfigureGyro();   // 按 GYRO_RANGE 寄存器算比例系数/量程，交给 _px4_gyro
	void ConfigureSampleRate(int sample_rate = 0);   // 算 FIFO 水位和空转间隔
	void ConfigureFIFOWatermark(uint8_t samples);    // 把水位写进配置表 FIFO_CONFIG_0 行

	// —— DRDY 中断（和加速度计同款）——
	static int DataReadyInterruptCallback(int irq, void *context, void *arg); // 硬件中断入口（static：裸函数指针）
	void DataReady();                       // 中断里真正干的：记采样时刻 + 立刻预约 RunImpl
	bool DataReadyInterruptConfigure();     // 把 DRDY 引脚注册成中断（下降沿触发）
	bool DataReadyInterruptDisable();       // 注销中断

	bool RegisterCheck(const register_config_t &reg_cfg);  // 回读验证一个配置寄存器

	// —— 寄存器三原语（陀螺仪版：读 2 字节即可，无哑字节）——
	uint8_t RegisterRead(Register reg);
	void RegisterWrite(Register reg, uint8_t value);
	void RegisterSetAndClearBits(Register reg, uint8_t setbits, uint8_t clearbits);

	// —— FIFO ——
	bool FIFORead(const hrt_abstime &timestamp_sample, uint8_t samples);  // 批量搬样本 → 发布
	void FIFOReset();           // 清空 FIFO（写两个 FIFO_CONFIG 寄存器）

	PX4Gyroscope _px4_gyro;   // 官方帮手：updateFIFO 填 sensor_gyro_fifo 并 publish

	// perf 计数器（status 时打印）：坏寄存器/坏传输/FIFO 空/FIFO 溢出/FIFO 复位/DRDY 漏拍
	perf_counter_t _bad_register_perf{perf_alloc(PC_COUNT, MODULE_NAME "_gyro: bad register")};
	perf_counter_t _bad_transfer_perf{perf_alloc(PC_COUNT, MODULE_NAME "_gyro: bad transfer")};
	perf_counter_t _fifo_empty_perf{perf_alloc(PC_COUNT, MODULE_NAME "_gyro: FIFO empty")};
	perf_counter_t _fifo_overflow_perf{perf_alloc(PC_COUNT, MODULE_NAME "_gyro: FIFO overflow")};
	perf_counter_t _fifo_reset_perf{perf_alloc(PC_COUNT, MODULE_NAME "_gyro: FIFO reset")};
	perf_counter_t _drdy_missed_perf{nullptr};   // 没配 DRDY 引脚时用不到，构造时才申请

	uint8_t _fifo_samples{static_cast<uint8_t>(_fifo_empty_interval_us / (1000000 / RATE))};
	// 每次读多少个样本：空转间隔 2500μs ÷ 单样本 500μs = 5

	uint8_t _checked_register{0};            // 配置抽查轮到的行号
	static constexpr uint8_t size_register_cfg{8};   // 配置表行数（INT3/INT4 二选一时是 8 行）
	register_config_t _register_cfg[size_register_cfg] {
		// 寄存器                 | 置 1 的位, 清 0 的位
		{ Register::GYRO_RANGE,       GYRO_RANGE_BIT::gyro_range_2000_dps, 0 },   // 量程 ±2000°/s
		{ Register::GYRO_BANDWIDTH,   0, GYRO_BANDWIDTH_BIT::gyro_bw_532_Hz },    // 关 532Hz 滤波
		{ Register::GYRO_INT_CTRL,    GYRO_INT_CTRL_BIT::fifo_en, 0 },            // 开 FIFO 中断
		{ Register::FIFO_WM_ENABLE,   FIFO_WM_ENABLE_BIT::fifo_wm_enable, 0 },    // 开水位中断
		{ Register::FIFO_CONFIG_0,    0, 0 },   // FIFO 水位（ConfigureFIFOWatermark 运行时填）
		{ Register::FIFO_CONFIG_1,    FIFO_CONFIG_1_BIT::FIFO_MODE, 0 },          // 开 FIFO 模式
#if defined(CONFIG_BMI088_GYROSCOPE_INT3)
		{ Register::INT3_INT4_IO_CONF, 0, INT3_INT4_IO_CONF_BIT::Int3_od | INT3_INT4_IO_CONF_BIT::Int3_lvl },
		// INT3：推挽输出、低有效（触发时拉低，正好配下降沿中断）
		{ Register::INT3_INT4_IO_MAP,  INT3_INT4_IO_MAP_BIT::Int3_fifo, 0 },     // INT3 映射到 FIFO 中断
#elif defined(CONFIG_BMI088_GYROSCOPE_INT4)
		{ Register::INT3_INT4_IO_CONF, 0, INT3_INT4_IO_CONF_BIT::Int4_od | INT3_INT4_IO_CONF_BIT::Int4_lvl },
		{ Register::INT3_INT4_IO_MAP,  INT3_INT4_IO_MAP_BIT::Int4_fifo, 0 },
#endif
	};
};

} // namespace Bosch::BMI088::Gyroscope
