px4_add_module(
	MODULE drivers__imu__bosch__my_bmi088
	MAIN my_bmi088
	COMPILE_FLAGS
	SRCS
		my_bmi088_main.cpp
		my_bmi088.cpp
		my_bmi088_accel.cpp
		my_bmi088_gyro.cpp
		Bosch_BMI088_Accelerometer_Registers.hpp
		Bosch_BMI088_Gyroscope_Registers.hpp
	DEPENDS
	)
