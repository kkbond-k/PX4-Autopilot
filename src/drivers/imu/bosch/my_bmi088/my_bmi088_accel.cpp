
#include "my_bmi088_accel.hpp"

#include <px4_platform_common/log.h>   // PX4_INFO：日志宏，打印到 nsh 控制台

MYBMI088_Accelerometer::MYBMI088_Accelerometer(const I2CSPIDriverConfig &config) :
	MYBMI088(config)                   // 构造函数定义，初始化列表：把 config 转交给基类构造函数
{
}

MYBMI088_Accelerometer::~MYBMI088_Accelerometer() = default;   // 析构照旧交给编译器

void MYBMI088_Accelerometer::RunImpl()
{
	PX4_INFO("MYBMI088_Accelerometer::RunImpl()");   // 打一行日志：证明心跳在跳
	ScheduleOnInterval(1000000);                     // 预约 1 秒后再调我一次（单位 μs）
}

void MYBMI088_Accelerometer::print_status()
{
	PX4_INFO("MYBMI088_Accelerometer running");      // status 命令的响应：先一行
}
