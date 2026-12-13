# Client side of the control channel: static library, command line tool and tests.
add_library(ovrmc_client STATIC
	ovrmc_client.cpp
	ovrmc_client.h
	client_internal.h
	client_util.h)
target_link_libraries(ovrmc_client PUBLIC ovrmc_shared)

add_executable(ovrmc-ctl ovrmc_ctl.cpp)
target_link_libraries(ovrmc-ctl PRIVATE ovrmc_client)

if(OVRMC_BUILD_TESTS)
	add_executable(ovrmc_client_tests tests/client_tests.cpp)
	target_link_libraries(ovrmc_client_tests PRIVATE ovrmc_client)
	add_test(NAME ovrmc_client_tests COMMAND ovrmc_client_tests)
	set_tests_properties(ovrmc_client_tests PROPERTIES TIMEOUT 120)
endif()
