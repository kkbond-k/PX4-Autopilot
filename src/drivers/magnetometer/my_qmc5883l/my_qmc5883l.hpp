// my_qmc5883l 声明文件：只声明"有什么、能干什么"，函数体在 my_qmc5883l.cpp
//
// 复现2 与复现1 的区别：官方 QMC5883L 没有 spl06 那种接口层冗余（本来就只走 I2C），
// 所以这次整体照抄官方结构——状态机 + 寄存器自检 + perf 计数器全保留。
// 改的只有类名（QMC5883L → MYQMC5883L）和注释。
// 注意：没有 instantiate()——单传感器可以用框架的模板默认版（new + init，见 i2c_spi_buses.h:354-366）。
#pragma once  // 头文件守卫：同一编译单元里只展开一次，防重复定义

#include "QST_QMC5883L_registers.hpp"

#include <drivers/drv_hrt.h>                   // hrt_abstime：微秒时间戳类型
#include <lib/drivers/device/i2c.h>            // device::I2C：transfer 收发字节 + virtual probe()
#include <lib/drivers/magnetometer/PX4Magnetometer.hpp> // PX4Magnetometer：填 sensor_mag 并 publish 的帮手
#include <lib/perf/perf_counter.h>             // perf_alloc / perf_count：性能计数器（统计复位/坏传输次数）
#include <px4_platform_common/i2c_spi_buses.h> // I2CSPIDriver：调度框架；I2CSPIDriverConfig：配置行李箱

using namespace QST_QMC5883L;   // 直接用寄存器定义（Register::CNTL1、CNTL1_BIT::OSR_512 等），省前缀

class MYQMC5883L : public device::I2C,        // 继承①：怎么在 I2C 总线上收发字节
	public I2CSPIDriver<MYQMC5883L>           // 继承②：什么时候干活（调度），尖括号传自己的类名（CRTP）
{
public: // 给外部的接口：框架、命令行都能调

	MYQMC5883L(const I2CSPIDriverConfig &config);  // 构造函数：把板级配置（总线/地址/频率）存进对象
	~MYQMC5883L() override;                        // 析构：释放 perf 计数器

	static void print_usage();                  // 打印命令行用法（参数敲错时调用）

	void RunImpl();                             // 调度框架的回调：状态机的一步（不写 override，见复现1步骤0踩坑）

	int init() override;                        // 上电初始化：开总线 → Reset() 进状态机
	void print_status() override;               // 打印驱动状态 + perf 计数（my_qmc5883l status 命令触发）

private: // 只有自己用

	// 传感器配置表的一行：一个寄存器 + 要置 1 的位 + 要清 0 的位
	struct register_config_t {
		Register reg;
		uint8_t set_bits{0};
		uint8_t clear_bits{0};
	};

	int probe() override;                       // 总线探测（device::I2C 的虚函数）：读 0x0D 比 ID

	bool Reset();                               // 回到 RESET 状态重新开始
	bool Configure();                           // 按配置表写三个寄存器，写完逐个回读验证
	bool RegisterCheck(const register_config_t &reg_cfg);  // 回读一个寄存器，验证置位/清位生效

	uint8_t RegisterRead(Register reg);         // 读一个寄存器
	void RegisterWrite(Register reg, uint8_t value);   // 写一个寄存器
	void RegisterSetAndClearBits(Register reg, uint8_t setbits, uint8_t clearbits);  // 读-改-写

	PX4Magnetometer _px4_mag;                   // 磁力计发布帮手（READ 状态用 update 填数据并 publish）

	perf_counter_t _bad_register_perf{perf_alloc(PC_COUNT, MODULE_NAME ": bad register")};
	perf_counter_t _bad_transfer_perf{perf_alloc(PC_COUNT, MODULE_NAME ": bad transfer")};
	perf_counter_t _reset_perf{perf_alloc(PC_COUNT, MODULE_NAME ": reset")};
	// 三个计数器：寄存器自检失败 / I2C 传输失败 / 复位次数——status 时打印，量性能也量健康

	hrt_abstime _reset_timestamp{0};            // 本次复位开始的时刻（判断复位/配置是否超时）
	hrt_abstime _last_config_check_timestamp{0}; // 上次回读验证配置的时刻（每 100ms 抽查一个）
	int _failure_count{0};                      // 连续失败计数（>10 次强制复位）

	int16_t _prev_data[3] {};                   // 上次发布的 XYZ（数据没变就不重复发布）

	// 运行状态机：复位 → 等复位完成 → 配置 → 读数（每个状态在 RunImpl 里走一步）
	enum class STATE : uint8_t {
		RESET,
		WAIT_FOR_RESET,
		CONFIGURE,
		READ,
	} _state{STATE::RESET};

	uint8_t _checked_register{0};               // 上次抽查的是配置表里第几个寄存器（轮流查）
	static constexpr uint8_t size_register_cfg{3};   // 配置表行数
	register_config_t _register_cfg[size_register_cfg] {
		// 寄存器                      | 置 1 的位, 清 0 的位
		{ Register::CNTL1,            CNTL1_BIT::ODR_50HZ | CNTL1_BIT::Mode_Continuous, CNTL1_BIT::OSR_512 | CNTL1_BIT::RNG_2G},
		{ Register::CNTL2,            CNTL2_BIT::ROL_PNT, CNTL2_BIT::SOFT_RST},
		{ Register::SET_RESET_PERIOD, SET_RESET_PERIOD_BIT::FBR, 0 },
	};
	// 配置表 = "我要的配置"的清单：OSR_512/RNG_2G 是 00 位（清 0），50Hz 连续模式要置 1；
	// 写好之后每隔一会儿回读抽查，被意外改回去就强制复位（官方防干扰的设计）
};
