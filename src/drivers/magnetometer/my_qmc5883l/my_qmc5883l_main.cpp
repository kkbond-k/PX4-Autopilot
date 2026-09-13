/****************************************************************************
 *
 * my_qmc5883l_main.cpp
 *
 * CLI 入口：解析参数，把启动流程交给框架（对照 qmc5883l_main.cpp）
 *
 ****************************************************************************/

#include <px4_platform_common/getopt.h>   // cli.getOpt() 参数解析
#include <px4_platform_common/module.h>   // PRINT_MODULE_USAGE_* 帮助宏

#include <stdlib.h>                        // atoi
#include <string.h>                        // strcmp

#include "my_qmc5883l.hpp"
#include <drivers/drv_sensor.h>            // DRV_MAG_DEVTYPE_QMC5883L 设备类型码

// 帮助文本：敲错参数时打印（my_qmc5883l.hpp 里声明的那个 static 函数）
void MYQMC5883L::print_usage()
{
	PRINT_MODULE_USAGE_NAME("my_qmc5883l", "driver");
	PRINT_MODULE_USAGE_SUBCATEGORY("magnetometer");
	PRINT_MODULE_USAGE_COMMAND("start");
	PRINT_MODULE_USAGE_PARAMS_I2C_SPI_DRIVER(true, false);   // 只支持 I2C（true），不支持 SPI（false）
	PRINT_MODULE_USAGE_PARAMS_I2C_ADDRESS(0x0D);
	PRINT_MODULE_USAGE_PARAM_INT('R', 0, 0, 35, "Rotation", true);  // 安装朝向（私有参数）
	PRINT_MODULE_USAGE_DEFAULT_COMMANDS();
}

extern "C" __EXPORT int my_qmc5883l_main(int argc, char *argv[])
{
	using ThisDriver = MYQMC5883L;           // 类型别名：给类起个外号 ThisDriver
	BusCLIArguments cli{true, false};        // 本驱动支持 I2C（true），不支持 SPI（false）
	cli.default_i2c_frequency = 400 * 1000;  // 默认 I2C 频率 400 kHz（照官方）
	cli.i2c_address = 0x0D;                  // 默认 I2C 地址 0x0D（板子上这颗 QMC5883L 的地址）

	// 和 my_spl06 的 parseDefaultArguments 不同：这里多一个私有参数 -R（安装朝向），
	// 所以像官方一样手写 getOpt 循环，先把 -R 摘出来，剩下的动词在 cli.optArg() 里
	int ch;

	while ((ch = cli.getOpt(argc, argv, "R:")) != EOF) {
		switch (ch) {
		case 'R':
			cli.rotation = (enum Rotation)atoi(cli.optArg());
			break;
		}
	}

	const char *verb = cli.optArg();

	if (!verb) {                             // 没带命令 → 打印用法
		ThisDriver::print_usage();
		return -1;
	}

	BusInstanceIterator iterator(MODULE_NAME, cli, DRV_MAG_DEVTYPE_QMC5883L);
	// 迭代器：拿设备类型码去 I2C 总线表找匹配总线

	if (!strcmp(verb, "start")) {            // start：框架遍历总线表 → instantiate → init
		return ThisDriver::module_start(cli, iterator);
	}

	if (!strcmp(verb, "stop")) {             // stop：销毁所有实例
		return ThisDriver::module_stop(iterator);
	}

	if (!strcmp(verb, "status")) {           // status：逐个调 print_status()
		return ThisDriver::module_status(iterator);
	}

	ThisDriver::print_usage();
	return -1;
}