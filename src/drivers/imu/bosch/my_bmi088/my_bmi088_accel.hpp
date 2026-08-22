// MYBMI088_Accelerometer 声明文件：加速度计子类，只声明，函数体在 my_bmi088_accel.cpp
#pragma once  // 头文件守卫：同一编译单元里只展开一次

#include "my_bmi088.hpp"  // 继承要用基类的声明（SPI 传输 + 调度能力都从这来）

class MYBMI088_Accelerometer : public MYBMI088  // 子类：继承基类 = 白拿 SPI 传输和调度，自己只写加速度计特有的部分
{
public:

	MYBMI088_Accelerometer(const I2CSPIDriverConfig &config);  // 构造函数：参数是配置行李箱，基类的初始化写在 .cpp 的初始化列表里
	~MYBMI088_Accelerometer() override;                        // 析构：override 让编译器核对基类真有这个虚函数

	void RunImpl() override;        // 还债①：实现基类的纯虚 RunImpl——加速度计每步干什么写这里
	void print_status() override;   // 还债②：实现基类的纯虚 print_status——打印一行加速度计状态
};
