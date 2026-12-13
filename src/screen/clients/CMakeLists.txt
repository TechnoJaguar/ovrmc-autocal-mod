# Client DLLs games load to talk to ovrmc-screen, and the TrackIR.exe stand-in.
#
# Used in two ways:
#   - add_subdirectory() from src/screen (x64: freetrackclient64.dll, NPClient64.dll, TrackIR.exe)
#   - as a stand-alone project for the 32-bit DLLs (freetrackclient.dll, NPClient.dll):
#       cmake -S src/screen/clients -B <dir> -G "Visual Studio 18 2026" -A Win32 -DOVRMC_CLIENT_OUTPUT_DIR=<out>
#       cmake --build <dir> --config Release
#     (src/screen/CMakeLists.txt does exactly this when the x86 toolset is installed.)
cmake_minimum_required(VERSION 3.24)
if(CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR)
	project(OvrmcScreenClients LANGUAGES C CXX)
	set(CMAKE_CXX_STANDARD 20)
	set(CMAKE_CXX_STANDARD_REQUIRED ON)
	add_compile_definitions(NOMINMAX WIN32_LEAN_AND_MEAN _CRT_SECURE_NO_WARNINGS)
	if(MSVC)
		add_compile_options(/W4 /utf-8)
	endif()
	option(OVRMC_BUILD_NPCLIENT "Build the TrackIR-API client DLL" ON)
endif()
if(NOT OVRMC_CLIENT_OUTPUT_DIR)
	set(OVRMC_CLIENT_OUTPUT_DIR "${CMAKE_BINARY_DIR}/screen")
endif()

if(CMAKE_SIZEOF_VOID_P EQUAL 8)
	set(_ft_name freetrackclient64)
	set(_np_name NPClient64)
else()
	set(_ft_name freetrackclient)
	set(_np_name NPClient)
endif()

function(ovrmc_client_target target)
	# Static CRT: a game must be able to load these without any Visual C++ redistributable.
	set_target_properties(${target} PROPERTIES
		MSVC_RUNTIME_LIBRARY "MultiThreaded$<$<CONFIG:Debug>:Debug>"
		PREFIX ""
		RUNTIME_OUTPUT_DIRECTORY "${OVRMC_CLIENT_OUTPUT_DIR}"
		RUNTIME_OUTPUT_DIRECTORY_RELEASE "${OVRMC_CLIENT_OUTPUT_DIR}"
		RUNTIME_OUTPUT_DIRECTORY_RELWITHDEBINFO "${OVRMC_CLIENT_OUTPUT_DIR}"
		RUNTIME_OUTPUT_DIRECTORY_MINSIZEREL "${OVRMC_CLIENT_OUTPUT_DIR}"
		RUNTIME_OUTPUT_DIRECTORY_DEBUG "${OVRMC_CLIENT_OUTPUT_DIR}")
endfunction()

add_library(ovrmc_ftclient SHARED freetrackclient.c freetrackclient.def fttypes.h)
set_target_properties(ovrmc_ftclient PROPERTIES OUTPUT_NAME ${_ft_name})
ovrmc_client_target(ovrmc_ftclient)

if(OVRMC_BUILD_NPCLIENT)
	add_library(ovrmc_npclient SHARED npclient.cpp npclient.def np_interop.h fttypes.h)
	set_target_properties(ovrmc_npclient PROPERTIES OUTPUT_NAME ${_np_name})
	ovrmc_client_target(ovrmc_npclient)

	if(CMAKE_SIZEOF_VOID_P EQUAL 8)
		add_executable(ovrmc_trackir_dummy WIN32 trackir_dummy.c)
		set_target_properties(ovrmc_trackir_dummy PROPERTIES OUTPUT_NAME TrackIR)
		ovrmc_client_target(ovrmc_trackir_dummy)
	endif()
endif()
