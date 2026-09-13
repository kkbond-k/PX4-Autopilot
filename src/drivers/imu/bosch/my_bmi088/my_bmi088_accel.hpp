// my_bmi088_accel 声明文件：加速度计子类——照抄官方 BMI088_Accelerometer.hpp，类名换 MY 前缀
#pragma once

#include "my_bmi088.hpp"                                        // 基类：SPI 传输 + 调度 + 状态机成员

#include <lib/drivers/accelerometer/PX4Accelerometer.hpp>       // 官方帮手：填 sensor_accel 并 publish

#include "Bosch_BMI088_Accelerometer_Registers.hpp"

// 类住在官方命名空间里（照抄官方结构）：accel/gyro 两个寄存器名册里有大量同名定义
// （Register、FIFO、DIR_READ、Bit0~Bit7…），只有放进各自的命名空间才不撞名——
// 基类文件同时包含两个 hpp，用 using namespace 简写会撞出编译错误
namespace Bosch::BMI088::Accelerometer
{

class MYBMI088_Accelerometer : public MYBMI088
{
public:
	MYBMI088_Accelerometer(const I2CSPIDriverConfig &config);
	~MYBMI088_Accelerometer() override;

	void RunImpl() override;       // 还债①：状态机每一步在这走（基类纯虚）
	void print_status() override;  // 还债②：打印状态 + perf 计数器

private:
	void exit_and_cleanup() override;   // stop 时：先关 DRDY 中断再走基类清理

	// —— 采样配置 ——
	static constexpr uint32_t RATE{1600};              // 芯片输出速率 1600 Hz
	static constexpr float FIFO_SAMPLE_DT{1e6f / RATE}; // 相邻两个样本的时间间隔（μs）

	// 一次最多搬多少样本：FIFO 容量（1024B）/ 单样本 7B ≈ 146，再受 uORB 消息数组大小的限制
	static constexpr int32_t FIFO_MAX_SAMPLES{math::min(FIFO::SIZE / sizeof(FIFO::DATA), sizeof(sensor_accel_fifo_s::x) / sizeof(sensor_accel_fifo_s::x[0]))};

	// —— SPI 传输缓冲：一次 FIFO 读的完整字节流 ——
	struct FIFOTransferBuffer {
		uint8_t cmd{static_cast<uint8_t>(Register::FIFO_LENGTH_0) | DIR_READ}; // 读命令（最高位置 1）
		uint8_t dummy{0};            // 加速度计 SPI 读要先发一个哑字节，芯片才吐真数据
		uint8_t FIFO_LENGTH_0{0};    // 芯片回填：FIFO 字节计数 [7:0]
		uint8_t FIFO_LENGTH_1{0};    // FIFO 字节计数 [13:8]
		FIFO::DATA f[FIFO_MAX_SAMPLES] {};   // 样本区
	};
	static_assert(sizeof(FIFOTransferBuffer) == (4 + FIFO_MAX_SAMPLES *sizeof(FIFO::DATA)));
	// 编译期保证结构体没有空洞——SPI 收发靠逐字节布局，多一个空洞数据就错位

	// 配置表一行（和 qmc5883l 同款）：寄存器 + 置 1 位 + 清 0 位
	struct register_config_t {
		Register reg;
		uint8_t set_bits{0};
		uint8_t clear_bits{0};
	};

	int probe() override;   // device::SPI 虚函数：查芯片 ID（0x1E）

	bool Configure();       // 写配置表 + 回读验证 + 量程换算
	void ConfigureAccel();  // 按 ACC_RANGE 寄存器算比例系数/量程，交给 _px4_accel
	void ConfigureSampleRate(int sample_rate = 0);   // 算 FIFO 水位和空转间隔
	void ConfigureFIFOWatermark(uint8_t samples);    // 把水位写进配置表两行

	// —— DRDY 中断 ——
	static int DataReadyInterruptCallback(int irq, void *context, void *arg); // 硬件中断入口（static：裸函数指针）
	void DataReady();                       // 中断里真正干的：记采样时刻 + 立刻预约 RunImpl
	bool DataReadyInterruptConfigure();     // 把 DRDY 引脚注册成中断（下降沿触发）
	bool DataReadyInterruptDisable();       // 注销中断

	bool RegisterCheck(const register_config_t &reg_cfg);  // 回读验证一个配置寄存器

	// —— 寄存器三原语（SPI 版：加速度计读要发哑字节）——
	uint8_t RegisterRead(Register reg);
	void RegisterWrite(Register reg, uint8_t value);
	void RegisterSetAndClearBits(Register reg, uint8_t setbits, uint8_t clearbits);

	// —— FIFO ——
	uint16_t FIFOReadCount();   // 查 FIFO 里现在有多少字节
	bool FIFORead(const hrt_abstime &timestamp_sample, uint8_t samples);  // 批量搬样本 → 发布
	void FIFOReset();           // 清空 FIFO（写 0xB0）

	void UpdateTemperature();   // 读芯片温度（~1Hz 节流）

	PX4Accelerometer _px4_accel;   // 官方帮手：updateFIFO 填 sensor_accel_fifo 并 publish

	// perf 计数器（status 时打印）：坏寄存器/坏传输/FIFO 空/FIFO 溢出/FIFO 复位/DRDY 漏拍
	perf_counter_t _bad_register_perf{perf_alloc(PC_COUNT, MODULE_NAME "_accel: bad register")};
	perf_counter_t _bad_transfer_perf{perf_alloc(PC_COUNT, MODULE_NAME "_accel: bad transfer")};
	perf_counter_t _fifo_empty_perf{perf_alloc(PC_COUNT, MODULE_NAME "_accel: FIFO empty")};
	perf_counter_t _fifo_overflow_perf{perf_alloc(PC_COUNT, MODULE_NAME "_accel: FIFO overflow")};
	perf_counter_t _fifo_reset_perf{perf_alloc(PC_COUNT, MODULE_NAME "_accel: FIFO reset")};
	perf_counter_t _drdy_missed_perf{nullptr};   // 没配 DRDY 引脚时用不到，构造时才申请

	uint8_t _fifo_samples{static_cast<uint8_t>(_fifo_empty_interval_us / (1000000 / RATE))};
	// 每次读多少个样本：空转间隔 2500μs ÷ 单样本 625μs = 4

	uint8_t _checked_register{0};            // 配置抽查轮到的行号
	static constexpr uint8_t size_register_cfg{10};   // 配置表行数（INT1/INT2 二选一时是 10 行）
	register_config_t _register_cfg[size_register_cfg] {
		// 寄存器                   | 置 1 的位, 清 0 的位
		{ Register::ACC_PWR_CONF,       0, ACC_PWR_CONF_BIT::acc_pwr_save },   // 关低功耗
		{ Register::ACC_PWR_CTRL,       ACC_PWR_CTRL_BIT::acc_enable, 0 },     // 开测量
		{ Register::ACC_CONF,           ACC_CONF_BIT::acc_bwp_Normal | ACC_CONF_BIT::acc_odr_1600, Bit1 | Bit0 },
		{ Register::ACC_RANGE,          ACC_RANGE_BIT::acc_range_24g, 0 },     // 量程 ±24g
		{ Register::FIFO_WTM_0,         0, 0 },   // FIFO 水位（ConfigureFIFOWatermark 运行时填）
		{ Register::FIFO_WTM_1,         0, 0 },
		{ Register::FIFO_CONFIG_0,      FIFO_CONFIG_0_BIT::BIT1_ALWAYS | FIFO_CONFIG_0_BIT::FIFO_mode, 0 },
		{ Register::FIFO_CONFIG_1,      FIFO_CONFIG_1_BIT::BIT4_ALWAYS | FIFO_CONFIG_1_BIT::Acc_en, 0 },
#if defined(CONFIG_BMI088_ACCELEROMETER_INT1)
		{ Register::INT1_IO_CONF,       INT1_IO_CONF_BIT::int1_out, 0 },      // INT1 设为输出
		{ Register::INT1_INT2_MAP_DATA, INT1_INT2_MAP_DATA_BIT::int1_fwm, 0}, // INT1 映射到 FIFO 水位中断
#elif defined(CONFIG_BMI088_ACCELEROMETER_INT2)
		{ Register::INT2_IO_CONF,       INT2_IO_CONF_BIT::int2_out, 0 },
		{ Register::INT1_INT2_MAP_DATA, INT1_INT2_MAP_DATA_BIT::int2_fwm, 0},
#endif
	};
};

} // namespace Bosch::BMI088::Accelerometer
