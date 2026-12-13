# ovrmc-panel: Qt 6 Widgets control panel. Skipped (not an error) when Qt 6 is not available.
# Configure with -DCMAKE_PREFIX_PATH=C:/Qt/6.5.3/msvc2019_64 (or wherever the Qt MSVC kit lives).
find_package(Qt6 QUIET COMPONENTS Widgets)
if(NOT Qt6_FOUND OR NOT TARGET Qt6::Widgets)
	message(STATUS "ovrmc-panel: Qt 6 (Widgets) not found - the control panel is skipped. "
	               "Pass -DCMAKE_PREFIX_PATH=<Qt dir>, e.g. C:/Qt/6.5.3/msvc2019_64, to build it.")
	return()
endif()
message(STATUS "ovrmc-panel: using Qt ${Qt6_VERSION} from ${Qt6_DIR}")

# Application icon: ovrmc.ico (drawn by packaging/tools/make_icon.ps1) as Windows resource IDI_ICON1, so the exe,
# its shortcuts and (through Qt's default) its windows show it. OVRMC_APP_ICON_RC can be added to other programs.
set(OVRMC_APP_ICON_FILE "${CMAKE_CURRENT_SOURCE_DIR}/ovrmc.ico")
set(OVRMC_APP_ICON_RC "${CMAKE_BINARY_DIR}/generated/ovrmc_app_icon.rc" CACHE INTERNAL "Resource script with the application icon")
configure_file("${CMAKE_CURRENT_SOURCE_DIR}/app_icon.rc.in" "${OVRMC_APP_ICON_RC}" @ONLY)

add_executable(ovrmc-panel WIN32
	main.cpp
	main_window.cpp
	main_window.h
	ini_reader.h
	qt_msvc_compat.h
	"${OVRMC_APP_ICON_RC}")
set_target_properties(ovrmc-panel PROPERTIES AUTOMOC ON)
target_link_libraries(ovrmc-panel PRIVATE ovrmc_client Qt6::Widgets)
if(MSVC)
	# See qt_msvc_compat.h: lets the Qt 6.5 headers build with the VS 2026 standard library.
	target_compile_options(ovrmc-panel PRIVATE "/FI${CMAKE_CURRENT_SOURCE_DIR}/qt_msvc_compat.h")
endif()

# Copy the Qt runtime next to the exe so it runs straight from the build output. Manual equivalent:
#   C:/Qt/6.5.3/msvc2019_64/bin/windeployqt.exe --no-translations --no-compiler-runtime <path>/ovrmc-panel.exe
option(OVRMC_PANEL_DEPLOY "Run windeployqt after building ovrmc-panel" ON)
if(OVRMC_PANEL_DEPLOY)
	get_target_property(_ovrmc_qmake Qt6::qmake IMPORTED_LOCATION)
	get_filename_component(_ovrmc_qt_bin "${_ovrmc_qmake}" DIRECTORY)
	find_program(OVRMC_WINDEPLOYQT windeployqt HINTS "${_ovrmc_qt_bin}")
	if(OVRMC_WINDEPLOYQT)
		add_custom_command(TARGET ovrmc-panel POST_BUILD
			COMMAND "${OVRMC_WINDEPLOYQT}" --no-translations --no-compiler-runtime --no-system-d3d-compiler
			        --no-opengl-sw "$<TARGET_FILE:ovrmc-panel>"
			COMMENT "windeployqt ovrmc-panel"
			VERBATIM)
	else()
		message(STATUS "ovrmc-panel: windeployqt not found - run it manually on the built exe.")
	endif()
endif()
