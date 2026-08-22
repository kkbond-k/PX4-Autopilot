px4_add_module(
	MODULE drivers__barometer__goertek__my_spl06
	MAIN my_spl06
	SRCS
		my_spl06.cpp
		my_spl06.hpp
		my_spl06_main.cpp
	DEPENDS
		px4_work_queue
	)
