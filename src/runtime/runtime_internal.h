// Private helpers and test hooks of ovrmc_runtime. Not part of the public interface (runtime.h);
// only the runtime sources and src/runtime/tests include this.
#pragma once
#include <cstddef>
#include <cstdint>
#include <string>
#include <string_view>
#include "runtime.h"

namespace ovrmc::detail {

// ---------- configuration ----------
// The config directory can be redirected with the environment variable OVRMC_CONFIG_DIR
// (read on every call of configDirectory()). Used by the tests; also handy for portable setups.
inline constexpr wchar_t kConfigDirEnvVar[] = L"OVRMC_CONFIG_DIR";

// ---------- hotkeys ----------
inline constexpr int kMaxShortcutKeys = 8;
struct ParsedShortcut {
	uint8_t keys[kMaxShortcutKeys] = {}; // virtual-key codes
	int count = 0;                       // 0 = unbound ("NONE" or empty)
};
// Parses "CTRL+SHIFT+HOME". Returns false (and fills `error`) for unknown key names, empty tokens,
// "NONE" combined with other keys, or more than kMaxShortcutKeys keys.
bool parseShortcut(std::string_view text, ParsedShortcut& out, std::string* error = nullptr);
// Upper-cased, whitespace-free form ("ctrl + ins" -> "CTRL+INS"; "" -> "NONE"). Does not validate.
std::string normalizeShortcut(std::string_view text);
// Replaces GetAsyncKeyState as the key-state source of every Hotkeys instance (nullptr restores it).
using KeyStateFn = bool (*)(int vk);
void setKeyStateSource(KeyStateFn fn);
inline constexpr double kRepeatDelay = 0.3;    // seconds until auto-repeat starts
inline constexpr double kRepeatInterval = 0.1; // seconds between repeats

// ---------- audio ----------
struct WavView {
	const uint8_t* data = nullptr;
	size_t size = 0;
};
// The complete in-memory WAV file (RIFF header + 16-bit mono PCM) of a sound. Built once, lazily.
WavView soundWav(Sound sound);
// Stops playback and ends the audio worker thread. Optional; call before the hosting DLL unloads.
void shutdownSound();

// ---------- recorder ----------
inline constexpr int kRecorderMaxRows = 36000;
inline constexpr unsigned kRecorderFlushMs = 500;

// ---------- control channel ----------
// Overrides the kernel object names (tests must not collide with a running driver). nullptr restores
// the names from protocol.h. The strings must outlive every ControlServer::open() call.
void setControlNamesForTest(const wchar_t* mappingName, const wchar_t* mutexName);

} // namespace ovrmc::detail
