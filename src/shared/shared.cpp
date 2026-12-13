#include "log.h"
#include "protocol.h"

#include <atomic>
#include <cstdarg>
#include <cstdio>
#include <cstring>
#include <mutex>

#define WIN32_LEAN_AND_MEAN
#include <windows.h>

namespace ovrmc {

namespace {
std::mutex g_logMutex;
FILE* g_logFile = nullptr;
std::atomic<bool> g_verbose{false};

struct ActionName { Action action; const char* name; };
const ActionName kActionNames[] = {
	{Action::ToggleActive, "activate"},
	{Action::Calibrate, "calibrate"},
	{Action::LockReferencePose, "lock_reference_pose"},
	{Action::ReleaseReferencePose, "release_reference_pose"},
	{Action::TranslationFilterInc, "translation_increase"},
	{Action::TranslationFilterDec, "translation_decrease"},
	{Action::RotationFilterInc, "rotation_increase"},
	{Action::RotationFilterDec, "rotation_decrease"},
	{Action::ToggleStabilizer, "toggle_stabilizer"},
	{Action::StabilizerInc, "stabilizer_increase"},
	{Action::StabilizerDec, "stabilizer_decrease"},
	{Action::OffsetForward, "offset_forward"},
	{Action::OffsetBack, "offset_back"},
	{Action::OffsetUp, "offset_up"},
	{Action::OffsetDown, "offset_down"},
	{Action::OffsetRight, "offset_right"},
	{Action::OffsetLeft, "offset_left"},
	{Action::RotateRight, "rotate_right"},
	{Action::RotateLeft, "rotate_left"},
	{Action::TogglePoseModifier, "toggle_pose_modifier"},
	{Action::ToggleControllers, "toggle_controllers"},
	{Action::SaveConfig, "save_config"},
	{Action::ReloadConfig, "reload_config"},
	{Action::ToggleVerboseLogging, "toggle_verbose_logging"},
	{Action::ToggleRecording, "toggle_recording"},
	{Action::LogTrackerPose, "log_tracker_pose"},
};
} // namespace

const char* actionName(Action a) {
	for (const auto& e : kActionNames)
		if (e.action == a) return e.name;
	return nullptr;
}

Action actionFromName(const char* name) {
	if (!name) return Action::None;
	for (const auto& e : kActionNames)
		if (_stricmp(e.name, name) == 0) return e.action;
	return Action::None;
}

void logOpen(const std::wstring& path) {
	std::lock_guard lock(g_logMutex);
	if (g_logFile) fclose(g_logFile);
	g_logFile = _wfsopen(path.c_str(), L"w", _SH_DENYWR);
}

void logClose() {
	std::lock_guard lock(g_logMutex);
	if (g_logFile) fclose(g_logFile);
	g_logFile = nullptr;
}

void logSetVerbose(bool verbose) { g_verbose.store(verbose, std::memory_order_relaxed); }

void logWrite(LogLevel level, const char* fmt, ...) {
	if (level == LogLevel::Debug && !g_verbose.load(std::memory_order_relaxed)) return;
	char msg[1024];
	va_list args;
	va_start(args, fmt);
	vsnprintf(msg, sizeof(msg), fmt, args);
	va_end(args);

	SYSTEMTIME st;
	GetLocalTime(&st);
	static const char* const kLevel[] = {"DEBUG", "INFO ", "WARN ", "ERROR"};
	std::lock_guard lock(g_logMutex);
	if (!g_logFile) return;
	fprintf(g_logFile, "%04d-%02d-%02d %02d:%02d:%02d.%03d [%s] %s\n", st.wYear, st.wMonth, st.wDay, st.wHour, st.wMinute,
	        st.wSecond, st.wMilliseconds, kLevel[static_cast<int>(level)], msg);
	fflush(g_logFile);
}

} // namespace ovrmc
