cmake_minimum_required(VERSION 3.24)
project(OpenVRMotionCompensation VERSION 1.0.0 LANGUAGES C CXX)

if(NOT WIN32 OR NOT CMAKE_SIZEOF_VOID_P EQUAL 8)
	message(FATAL_ERROR "Only 64-bit Windows is supported.")
endif()

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_MSVC_RUNTIME_LIBRARY "MultiThreaded$<$<CONFIG:Debug>:Debug>DLL")
add_compile_definitions(NOMINMAX WIN32_LEAN_AND_MEAN _CRT_SECURE_NO_WARNINGS UNICODE _UNICODE)
if(MSVC)
	add_compile_options(/W4 /permissive- /utf-8 /wd4100)
endif()

# Version shown by the programs and used by the update check; release builds leave the suffix empty.
set(OVRMC_VERSION_SUFFIX "" CACHE STRING "Pre-release suffix appended to the version, e.g. -rc1")
set(OVRMC_APP_VERSION "${PROJECT_VERSION}${OVRMC_VERSION_SUFFIX}")

# Build a single component (core | runtime | client | panel | wizard | driver | screen) plus what it depends on.
set(OVRMC_ONLY "" CACHE STRING "Restrict the build to one component")
option(OVRMC_BUILD_TESTS "Build unit tests" ON)
option(OVRMC_BUILD_PANEL "Build the Qt control panel (needs Qt 6)" ON)
if(OVRMC_BUILD_TESTS)
	enable_testing()
endif()

function(ovrmc_want out name)
	if(OVRMC_ONLY STREQUAL "" OR OVRMC_ONLY STREQUAL "${name}" OR ";${ARGN};" MATCHES ";${OVRMC_ONLY};")
		if(EXISTS "${CMAKE_SOURCE_DIR}/src/${name}/CMakeLists.txt")
			set(${out} TRUE PARENT_SCOPE)
			return()
		endif()
	endif()
	set(${out} FALSE PARENT_SCOPE)
endfunction()

# shared: protocol names + logger (always built)
add_library(ovrmc_shared STATIC src/shared/shared.cpp)
target_include_directories(ovrmc_shared PUBLIC src)

# ovrmc_want(<var> <component> <components that depend on it...>)
ovrmc_want(WANT_CORE core driver screen)
ovrmc_want(WANT_RUNTIME runtime driver screen)
ovrmc_want(WANT_CLIENT client panel wizard)
ovrmc_want(WANT_DRIVER driver)
ovrmc_want(WANT_PANEL panel)
ovrmc_want(WANT_WIZARD wizard)
ovrmc_want(WANT_SCREEN screen)

if(WANT_CORE)
	add_subdirectory(src/core)     # target: ovrmc_core
endif()
if(WANT_RUNTIME)
	add_subdirectory(src/runtime)  # target: ovrmc_runtime
endif()
if(WANT_CLIENT)
	add_subdirectory(src/client)   # targets: ovrmc_client (lib), ovrmc-ctl (exe)
endif()
if(WANT_DRIVER)
	add_subdirectory(src/driver)   # target: driver_00vrmotioncompensation
endif()
if(WANT_WIZARD AND OVRMC_BUILD_PANEL)
	add_subdirectory(src/wizard)   # targets: ovrmc-wizard (+ ovrmc_rig_sim test host)
endif()
if(WANT_PANEL AND OVRMC_BUILD_PANEL)
	add_subdirectory(src/panel)    # target: ovrmc-panel
endif()
if(WANT_SCREEN AND OVRMC_BUILD_PANEL)
	add_subdirectory(src/screen)   # targets: ovrmc_screen_core, client DLLs, ovrmc-screen
endif()

# The application icon (src/panel) for the screen-correction program as well.
if(TARGET ovrmc-panel AND TARGET ovrmc-screen AND OVRMC_APP_ICON_RC)
	target_sources(ovrmc-screen PRIVATE "${OVRMC_APP_ICON_RC}")
endif()

# Update check (src/shared/updater.cpp) in the two desktop programs.
foreach(_app ovrmc-panel ovrmc-screen)
	if(TARGET ${_app})
		target_sources(${_app} PRIVATE src/shared/updater.cpp src/shared/updater.h)
		target_compile_definitions(${_app} PRIVATE "OVRMC_APP_VERSION=\"${OVRMC_APP_VERSION}\"")
		target_link_libraries(${_app} PRIVATE winhttp bcrypt)
	endif()
endforeach()

# End-user distribution (opt-in target):  cmake --build <build dir> --config Release --target ovrmc_dist
if(EXISTS "${CMAKE_SOURCE_DIR}/packaging/CMakeLists.txt")
	add_subdirectory(packaging)    # target: ovrmc_dist; test: ovrmc_packaging_tests
endif()
