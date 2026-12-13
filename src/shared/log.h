// Tiny thread-safe file logger. Never call from the pose hook hot path except on rare events.
#pragma once
#include <string>

namespace ovrmc {

enum class LogLevel { Debug = 0, Info = 1, Warn = 2, Error = 3 };

void logOpen(const std::wstring& path);      // truncates; safe to call once at startup
void logClose();
void logSetVerbose(bool verbose);            // false (default) drops Debug lines
void logWrite(LogLevel level, const char* fmt, ...);

} // namespace ovrmc

#define LOG_DEBUG(...) ::ovrmc::logWrite(::ovrmc::LogLevel::Debug, __VA_ARGS__)
#define LOG_INFO(...) ::ovrmc::logWrite(::ovrmc::LogLevel::Info, __VA_ARGS__)
#define LOG_WARN(...) ::ovrmc::logWrite(::ovrmc::LogLevel::Warn, __VA_ARGS__)
#define LOG_ERROR(...) ::ovrmc::logWrite(::ovrmc::LogLevel::Error, __VA_ARGS__)
