px4_add_module(
	MODULE drivers__magnetometer__my_qmc5883l
	MAIN my_qmc5883l
	SRCS
		my_qmc5883l.cpp
		my_qmc5883l.hpp
		my_qmc5883l_main.cpp
		QST_QMC5883L_registers.hpp
	DEPENDS
		drivers_magnetometer
		px4_work_queue
	)