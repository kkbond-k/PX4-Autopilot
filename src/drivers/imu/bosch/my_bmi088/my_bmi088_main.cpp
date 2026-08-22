/****************************************************************************
 *
 * my_bmi088_main.cpp
 *
 * CLI 入口：解析 -A/-G 参数，把启动流程交给框架（对照 bmi088_main.cpp）
 *
 ****************************************************************************/

#include <px4_platform_common/getopt.h>   // cli.getOpt() 参数解析
#include <px4_platform_common/module.h>   // PRINT_MODULE_USAGE_* 帮助宏

#include <string.h>                        // strcmp

#include "my_bmi088.hpp"

// 帮助文本：敲错参数时打印（my_bmi088.hpp 里声明的那个 static 函数）
void MYBMI088::print_usage()
{
	PRINT_MODULE_USAGE_NAME("my_bmi088", "driver");
	PRINT_MODULE_USAGE_SUBCATEGORY("imu");
	PRINT_MODULE_USAGE_COMMAND("start");
	PRINT_MODULE_USAGE_PARAM_FLAG('A', "Accel", true);
	PRINT_MODULE_USAGE_PARAM_FLAG('G', "Gyro", true);
	PRINT_MODULE_USAGE_PARAMS_I2C_SPI_DRIVER(false, true);
	PRINT_MODULE_USAGE_PARAM_INT('R', 0, 0, 35, "Rotation", true);
	PRINT_MODULE_USAGE_DEFAULT_COMMANDS();
}

extern "C" __EXPORT int my_bmi088_main(int argc, char *argv[])
{
	int ch;
	using ThisDriver = MYBMI088;              // 类型别名：给类起个外号 ThisDriver
	BusCLIArguments cli{false, true};         // 本驱动不支持 I2C（false），支持 SPI（true）
	uint16_t type = 0;                        // 设备类型码：-A 填加速度计、-G 填陀螺仪
	cli.default_spi_frequency = 10000000;     // 默认 SPI 频率 10 MHz
	const char *name = MODULE_NAME;           // MODULE_NAME 由 CMake 自动定义成 "my_bmi088"

	while ((ch = cli.getOpt(argc, argv, "AGR:")) != EOF) {   // 逐个解析参数
		switch (ch) {
		case 'A':                              // -A：驱动加速度计
			type = DRV_ACC_DEVTYPE_BMI088;
			name = MODULE_NAME "_accel";
			break;

		case 'G':                              // -G：驱动陀螺仪
			type = DRV_GYR_DEVTYPE_BMI088;
			name = MODULE_NAME "_gyro";
			break;

		case 'R':                              // -R n：传感器旋转角
			cli.rotation = (enum Rotation)atoi(cli.optArg());
			break;
		}
	}

	const char *verb = cli.optArg();          // 拿命令动词（start/stop/status）

	if (!verb || type == 0) {                 // 没带命令或没带 -A/-G → 打印用法
		ThisDriver::print_usage();
		return -1;
	}

	BusInstanceIterator iterator(name, cli, type);   // 迭代器：拿着设备类型码去总线表找匹配行

	if (!strcmp(verb, "start")) {             // start：框架遍历总线表 → instantiate → init
		return ThisDriver::module_start(cli, iterator);
	}

	if (!strcmp(verb, "stop")) {              // stop：销毁所有实例
		return ThisDriver::module_stop(iterator);
	}

	if (!strcmp(verb, "status")) {            // status：逐个调 print_status()
		return ThisDriver::module_status(iterator);
	}

	ThisDriver::print_usage();
	return -1;
}
