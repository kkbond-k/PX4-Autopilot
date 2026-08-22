/****************************************************************************
 *
 * my_spl06_main.cpp
 *
 * CLI 入口：解析参数，把启动流程交给框架（对照 spl06_main.cpp）
 *
 ****************************************************************************/

#include <px4_platform_common/getopt.h>   // cli.parseDefaultArguments() 参数解析
#include <px4_platform_common/module.h>   // PRINT_MODULE_USAGE_* 帮助宏

#include <string.h>                        // strcmp

#include "my_spl06.hpp"
#include <drivers/drv_sensor.h>            // DRV_BARO_DEVTYPE_SPL06 设备类型码

// 帮助文本：敲错参数时打印（my_spl06.hpp 里声明的那个 static 函数）
void MYSPL06::print_usage()
{
	PRINT_MODULE_USAGE_NAME("my_spl06", "driver");
	PRINT_MODULE_USAGE_SUBCATEGORY("baro");
	PRINT_MODULE_USAGE_COMMAND("start");
	PRINT_MODULE_USAGE_PARAMS_I2C_SPI_DRIVER(true, false);   // 只支持 I2C（true），不支持 SPI（false）
	PRINT_MODULE_USAGE_PARAMS_I2C_ADDRESS(0x77);
	PRINT_MODULE_USAGE_DEFAULT_COMMANDS();
}

extern "C" __EXPORT int my_spl06_main(int argc, char *argv[])
{
	using ThisDriver = MYSPL06;              // 类型别名：给类起个外号 ThisDriver
	BusCLIArguments cli{true, false};        // 本驱动支持 I2C（true），不支持 SPI（false）
	cli.default_i2c_frequency = 100 * 1000;  // 默认 I2C 频率 100 kHz（照官方 spl06）
	cli.i2c_address = 0x77;                  // 默认 I2C 地址 0x77（板子上这颗 SPL06 的地址）

	// 和 my_bmi088 的手写 getOpt 循环不同：这里没有 -A/-G 之类的私有参数，
	// 直接调框架的 parseDefaultArguments 一次解析完（-I/-a/-b/start/stop/status）
	const char *verb = cli.parseDefaultArguments(argc, argv);

	if (!verb) {                             // 没带命令 → 打印用法
		ThisDriver::print_usage();
		return -1;
	}

	BusInstanceIterator iterator(MODULE_NAME, cli, DRV_BARO_DEVTYPE_SPL06);
	// 迭代器：拿设备类型码去 I2C 总线表找匹配总线（板表 initI2CBusExternal(1) 就是它）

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
