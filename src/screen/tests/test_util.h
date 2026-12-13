// Shared helpers of the screen-correction tests.
//
// Safety: every kernel object, registry key and UDP port used by these tests is private to the
// test process. The real FT_SharedMem / FT_Mutext objects, the real
// HKCU\Software\Freetrack|NaturalPoint keys and the motion software's ports are never touched;
// no vJoy device is ever acquired.
#pragma once
#include <winsock2.h>
#include <ws2tcpip.h>
#include <windows.h>

#include <cmath>
#include <cstdio>
#include <filesystem>
#include <string>

#include "../clients/fttypes.h"
#include "../outputs.h"

extern int g_failures;
extern int g_checks;

#define CHECK(cond)                                                                      \
	do {                                                                                 \
		++g_checks;                                                                      \
		if (!(cond)) {                                                                   \
			++g_failures;                                                                \
			std::printf("  FAILED %s:%d: %s\n", __FILE__, __LINE__, #cond);              \
		}                                                                                \
	} while (0)

#define CHECK_NEAR(a, b, tol)                                                            \
	do {                                                                                 \
		++g_checks;                                                                      \
		const double va_ = (a), vb_ = (b);                                               \
		if (!(std::fabs(va_ - vb_) <= (tol))) {                                          \
			++g_failures;                                                                \
			std::printf("  FAILED %s:%d: %s = %.12g, expected %s = %.12g (tol %g)\n", __FILE__, __LINE__, #a, va_, #b, vb_, \
			            static_cast<double>(tol));                                       \
		}                                                                                \
	} while (0)

inline std::string privateName(const char* what) {
	return std::string("OVRMC_Test_") + what + "_" + std::to_string(GetCurrentProcessId());
}

inline double nowSeconds() {
	LARGE_INTEGER f, c;
	QueryPerformanceFrequency(&f);
	QueryPerformanceCounter(&c);
	return static_cast<double>(c.QuadPart) / static_cast<double>(f.QuadPart);
}

// Private names for the FreeTrack objects, also handed to the client DLLs through the
// environment (they read it when they first attach).
struct FtEnv {
	ovrmc::screen::FreeTrackNames names;
	FtEnv() {
		names.mapping = privateName("FT_SharedMem");
		names.mutex = privateName("FT_Mutext");
		SetEnvironmentVariableA(OVRMC_FT_HEAP_ENV, names.mapping.c_str());
		SetEnvironmentVariableA(OVRMC_FT_MUTEX_ENV, names.mutex.c_str());
	}
};
inline FtEnv& ftEnv() {
	static FtEnv env;
	return env;
}

// Our freetrackclient64.dll, loaded like a game would.
struct FtClient {
	HMODULE dll = nullptr;
	BOOL (*getData)(FTData*) = nullptr;
	const char* (*version)() = nullptr;
	const char* (*provider)() = nullptr;
	void (*reportName)(int) = nullptr;
	void (*reportId)(int) = nullptr;
	bool load() {
		ftEnv();
		const std::filesystem::path p = std::filesystem::path(OVRMC_SCREEN_DIR) / "freetrackclient64.dll";
		dll = LoadLibraryW(p.c_str());
		if (!dll) return false;
		getData = reinterpret_cast<BOOL (*)(FTData*)>(GetProcAddress(dll, "FTGetData"));
		version = reinterpret_cast<const char* (*)()>(GetProcAddress(dll, "FTGetDllVersion"));
		provider = reinterpret_cast<const char* (*)()>(GetProcAddress(dll, "FTProvider"));
		reportName = reinterpret_cast<void (*)(int)>(GetProcAddress(dll, "FTReportName"));
		reportId = reinterpret_cast<void (*)(int)>(GetProcAddress(dll, "FTReportID"));
		return getData && version && provider && reportName && reportId;
	}
	~FtClient() {
		if (dll) FreeLibrary(dll);
	}
};
