// my_spl06 声明文件：只声明"有什么、能干什么"，函数体在 my_spl06.cpp
//
// my_spl06 要补的 5 步（步骤0 骨架之后）：
//   1. 寄存器读写：get_reg / set_reg / read（对照 SPL06_I2C.cpp 的 transfer 写法）
//   2. init()：复位 → 查 ID(0x10) → 等校准系数就绪 → 读 9 个校准系数
//   3. 采集：读 6 字节数据 → 24 位补码 → 补偿公式 → Pa / °C
//   4. RunImpl 定时循环 + publish(sensor_baro)
//   5. 板级接入：px4board 加 CONFIG，rc.board_sensors 换启动命令
#pragma once  // 头文件守卫：同一编译单元里只展开一次，防重复定义

#include <px4_platform_common/i2c_spi_buses.h>  // I2CSPIDriver：调度框架；I2CSPIDriverConfig：配置行李箱

// 和 MYBMI088（: public device::SPI, public I2CSPIDriver<...>）不同，这里只继承一个基类：
// I2CSPIDriverBase 自带 I2C 寄存器读写，不用再继承 device::I2C。
// 官方 spl06 额外拆了 ISPL06 接口层是因为它要同时支持 I2C 和 SPI；我们板子只走 I2C，砍掉这层。
class MYSPL06 : public I2CSPIDriver<MYSPL06>   // 调度框架（尖括号传自己的类名，CRTP）
{
public: // 给外部的接口：框架、命令行都能调

	MYSPL06(const I2CSPIDriverConfig &config);  // 构造函数：把板级配置（总线/地址/频率）存进对象
	virtual ~MYSPL06() = default;               // 析构函数：= default 让编译器自动生成

	static I2CSPIDriverBase *instantiate(const I2CSPIDriverConfig &config, int runtime_instance);
	// 工厂：new 出对象并立刻 init，返回对象指针

	static void print_usage();                  // 打印命令行用法（参数敲错时调用）

	int init();                                 // 上电初始化（步骤2 补复位/查 ID/读校准系数）
	                                            // 不写 override：I2CSPIDriverBase 没有 virtual init()，init 由 instantiate() 直接调
	void print_status() override;               // 打印驱动状态（my_spl06 status 命令触发）
	
	void RunImpl();                             // 调度框架的回调：每步干什么（步骤4 实现采集+发布）
	                                            // 不写 override：框架的虚函数叫 Run()，RunImpl 是 Run() 里经 CRTP 直调的名字
};
