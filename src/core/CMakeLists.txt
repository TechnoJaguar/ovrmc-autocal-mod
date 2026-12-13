# Pure-math motion-compensation core (no OpenVR dependency).
add_library(ovrmc_core STATIC
	compensator.cpp
	compensator.h
	filters.h
	glitch.cpp
	glitch.h
	modifier.cpp
	modifier.h
	stabilizer.cpp
	stabilizer.h
	virtual_tracker.cpp
	virtual_tracker.h
)
target_link_libraries(ovrmc_core PUBLIC ovrmc_shared)

if(OVRMC_BUILD_TESTS)
	add_executable(ovrmc_core_tests tests/core_tests.cpp)
	target_link_libraries(ovrmc_core_tests PRIVATE ovrmc_core)
	add_test(NAME ovrmc_core_tests COMMAND ovrmc_core_tests)
endif()

# Automatic centre-of-rotation calibration solver.
target_sources(ovrmc_core PRIVATE autocal.cpp autocal.h)
if(OVRMC_BUILD_TESTS)
	add_executable(ovrmc_autocal_tests tests/autocal_tests.cpp)
	target_link_libraries(ovrmc_autocal_tests PRIVATE ovrmc_core)
	add_test(NAME ovrmc_autocal_tests COMMAND ovrmc_autocal_tests)
endif()
