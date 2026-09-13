// my_bmi088 基类声明文件：只声明"有什么、能干什么"，函数体全部在 my_bmi088.cpp
#pragma once  // 头文件守卫：同一编译单元里只展开一次，防重复定义

#include <drivers/drv_hrt.h>                   // hrt_abstime：微秒时间戳类型
#include <lib/drivers/device/spi.h>            // device::SPI：SPI 传输基类
#include <px4_platform_common/i2c_spi_buses.h> // I2CSPIDriver：调度框架；I2CSPIDriverConfig：配置行李箱

// 大端拼 16 位：高字节 << 8 | 低字节（accel/gyro 拼 XYZ 原始值都用它，基类共享；官方 BMI088.hpp:41 同款）
static constexpr int16_t combine(uint8_t msb, uint8_t lsb) { return (msb << 8u) | lsb; }

class MYBMI088 : public device::SPI,             // 继承①：怎么在 SPI 总线上收发字节
	public I2CSPIDriver<MYBMI088>               // 继承②：什么时候干活（调度），尖括号传自己的类名（CRTP）
{
public: // 给外部的接口：框架、命令行都能调

	MYBMI088(const I2CSPIDriverConfig &config);  // 声明构造函数：对象造出来时执行一次，把板级配置（总线/CS/DRDY 引脚）存进对象
	virtual ~MYBMI088() = default;               // 析构函数：= default 让编译器自动生成；抽象类析构必须 virtual

	static I2CSPIDriverBase *instantiate(const I2CSPIDriverConfig &config, int runtime_instance);
	// 工厂：按设备类型码 new 出加速度计/陀螺仪子类，返回对象指针

	static void print_usage();                   // 打印命令行用法（用户参数敲错时调用）

	virtual void RunImpl() = 0;                  // 纯虚（= 0）：基类不实现、逼子类实现；子类在这里写每步干什么
	int init() override;                         // 上电初始化：开 SPI 总线 + 芯片复位；返回 0=成功、负数=失败
	virtual void print_status() = 0;             // 纯虚：打印驱动状态（my_bmi088 status 命令触发）

protected: // 自己和子类用：accel/gyro 子类实现 RunImpl 时要读写这些

	bool Reset();                     //bool类型，布尔只能返回真或假    
	       // 复位：状态机推回 RESET，并立刻预约一次 RunImpl

	const spi_drdy_gpio_t _drdy_gpio;            // DRDY 引脚号（总线表里的 PC14/PC15），构造时存进，之后不可改

	hrt_abstime _reset_timestamp{0};             // 上次复位的时刻（μs），等复位完成时用来算"过了多久"
	hrt_abstime _last_config_check_timestamp{0}; // 上次检查配置的时刻（μs），CONFIGURE 态定期重查用
	hrt_abstime _temperature_update_timestamp{0}; // 上次读芯片温度的时刻（μs）——温度读着贵，节流用
	int _failure_count{0};                        // 连续失败计数（>10 强制复位，qmc5883l 同款）

	px4::atomic<hrt_abstime> _drdy_timestamp_sample{0};
	// DRDY 中断回调里记的采样时刻：中断线程写、RunImpl 读。跨线程读写要用原子类型，
	// 防止 64 位时间戳被撕成两半（读到一半旧值一半新值）

	bool _data_ready_interrupt_enabled{false};   // 中断开没开的标志（配置/关闭中断时翻转）

	enum class STATE : uint8_t {                 // 状态机名册：驱动当前走到哪一步
		RESET,             // 复位中
		WAIT_FOR_RESET,    // 等芯片复位完成
		CONFIGURE,         // 配置量程/采样率
		FIFO_RESET,        // 清空 FIFO
		FIFO_READ,         // 正常读数据
	} _state{STATE::RESET};                      // 当前状态，上电默认 RESET

	uint16_t _fifo_empty_interval_us{2500};      // FIFO 空转间隔 2500μs（= 400Hz 检查频率）

};
