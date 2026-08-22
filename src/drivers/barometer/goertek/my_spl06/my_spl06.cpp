// MYSPL06 定义文件：构造函数 / instantiate / init 的函数体

#include "my_spl06.hpp"

#include <px4_platform_common/log.h>   // PX4_ERR / DEVICE_DEBUG 日志宏

// 工厂：框架在总线表里找到匹配的总线后调这里，new 出对象
I2CSPIDriverBase *MYSPL06::instantiate(const I2CSPIDriverConfig &config, int runtime_instance)
{
	MYSPL06 *instance = new MYSPL06(config);   // 单传感器驱动：不用像 bmi088 那样按类型码挑子类

	if (!instance) {                           // new 失败（内存不够）时指针为空
		PX4_ERR("alloc failed");
		return nullptr;
	}

	if (PX4_OK != instance->init()) {          // new 完立刻初始化；失败就销毁
		delete instance;
		return nullptr;
	}

	return instance;                           // 把对象地址交给框架保管
}

// 构造函数：初始化列表里先初始化基类（调度框架），自己的成员后续步骤再加
MYSPL06::MYSPL06(const I2CSPIDriverConfig &config) :
	I2CSPIDriver(config)                       // 基类：调度框架（work queue 回调 + I2C 读写）
{
	
}

// init：instantiate 里 new 完立刻调
int MYSPL06::init()
{
	// 注意：和 MYBMI088 的 SPI::init() 不同，I2CSPIDriverBase 没有要调的总线 init——
	// 总线在基类构造时已按配置打开（现代 I2C 气压计 dps310 也是这个套路：init 直接查 ID）

	return PX4_OK;                             // TODO 步骤2：复位 → 查 ID(0x10) → 读校准系数
}

// RunImpl：调度框架的回调，驱动每步要干的活在这里写（步骤4 实现）
void MYSPL06::RunImpl()
{
	// TODO 步骤4：collect() 采集一次 → publish(sensor_baro) → ScheduleDelayed 预约下一次
}

// print_status：my_spl06 status 命令触发
void MYSPL06::print_status()
{
	I2CSPIDriverBase::print_status();          // 基类打印"跑在 I2C 总线几、地址多少"
}
