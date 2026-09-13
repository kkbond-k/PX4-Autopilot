// MYBMI088 基类定义文件：构造函数 / instantiate / init / Reset 的函数体

#include "my_bmi088.hpp"

#include "my_bmi088_accel.hpp"
#include "my_bmi088_gyro.hpp"

#include <drivers/drv_sensor.h>            // DRV_ACC_DEVTYPE_BMI088 等设备类型码
#include <px4_platform_common/log.h>       // PX4_ERR / DEVICE_DEBUG 日志宏

// 子类住在各自的寄存器命名空间里：各借一个短名。
// 不能 using namespace——两个名册里 Register/FIFO 等同名定义会撞名
using Bosch::BMI088::Accelerometer::MYBMI088_Accelerometer;
using Bosch::BMI088::Gyroscope::MYBMI088_Gyroscope;

// 工厂：框架在总线表里找到匹配行后调这里，按设备类型码 new 出对应子类
I2CSPIDriverBase *MYBMI088::instantiate(const I2CSPIDriverConfig &config, int runtime_instance)
{
	MYBMI088 *instance = nullptr;          // 先拿个空指针，new 成功再填地址

	if (config.devid_driver_index == DRV_ACC_DEVTYPE_BMI088) {
		instance = new MYBMI088_Accelerometer(config);   // 设备类型码 = 加速度计 → new 加速度计

	} else if (config.devid_driver_index == DRV_GYR_DEVTYPE_BMI088) {
		instance = new MYBMI088_Gyroscope(config);   // 设备类型码 = 陀螺仪 → new 陀螺仪
	}

	if (!instance) {                       // new 失败（内存不够）时指针还是空
		PX4_ERR("alloc failed");
		return nullptr;
	}

	if (PX4_OK != instance->init()) {      // new 完立刻初始化；失败就销毁
		delete instance;
		return nullptr;
	}

	return instance;                       // 把对象地址交给框架保管
}

// 构造函数：三个初始化列表项——两个基类先初始化，再初始化自己的成员
MYBMI088::MYBMI088(const I2CSPIDriverConfig &config) :
	SPI(config),                           // 基类①：SPI 设备（总线/CS/频率）
	I2CSPIDriver(config),                  // 基类②：调度框架（work queue 回调）
	_drdy_gpio(config.drdy_gpio)           // 自己的成员：DRDY 引脚号
{
}

// init：instantiate 里 new 完立刻调。开总线 → 复位 → 转起状态机
int MYBMI088::init()
{
	int ret = SPI::init();                 // 调基类的 init 开总线；写成 init() 会调自己 → 无限递归

	if (ret != PX4_OK) {                   // 开总线失败：报错返回
		DEVICE_DEBUG("SPI::init failed (%i)", ret);
		return ret;
	}

	return Reset() ? 0 : -1;               // 复位成功 = 启动成功（0）；失败返回 -1
}

// Reset：状态机推回起点，并立刻预约一次 RunImpl（心跳第一次响）
bool MYBMI088::Reset()
{
	_state = STATE::RESET;                 // 状态机回到第 0 步
	ScheduleClear();                       // 取消旧预约
	ScheduleNow();                         // 立刻预约一次 RunImpl
	return true;
}
