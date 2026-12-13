// Audio feedback: short synthesised tone patterns, played from memory by a small worker thread so
// that the caller (the driver's 1 ms service loop) never waits for the audio stack.
#include "runtime.h"
#include "runtime_internal.h"
#include "../shared/log.h"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstring>
#include <mutex>

#include <windows.h>
#include <mmsystem.h>

namespace ovrmc {

namespace {

constexpr int kSoundCount = static_cast<int>(Sound::RecordingStopped) + 1;
constexpr int kSampleRate = 22050;
constexpr double kAmplitude = 0.25; // about -12 dBFS

struct Tone {
	double freq;  // Hz, 0 = silence
	int ms;
	bool buzz;    // harsh (square-like) timbre for error cues
};
struct Pattern {
	Tone tones[5];
	int count;
};

Pattern patternFor(Sound s) {
	switch (s) {
	case Sound::Activated: return {{{660, 90, false}, {880, 130, false}}, 2};          // rising two-tone
	case Sound::Deactivated: return {{{880, 90, false}, {660, 130, false}}, 2};        // falling two-tone
	case Sound::Calibrated: return {{{784, 180, false}}, 1};                           // single tone
	case Sound::CalibrationFailed: return {{{150, 110, true}, {0, 40, false}, {150, 110, true}}, 3}; // double buzz
	case Sound::ConnectionLost: return {{{440, 100, false}, {330, 100, false}, {165, 160, true}}, 3}; // falling into a buzz
	case Sound::Plus: return {{{1500, 35, false}}, 1};                                 // high tick
	case Sound::Minus: return {{{800, 35, false}}, 1};                                 // low tick
	case Sound::Max: return {{{1800, 35, false}, {0, 40, false}, {1800, 35, false}}, 3}; // double high tick
	case Sound::Min: return {{{600, 35, false}, {0, 40, false}, {600, 35, false}}, 3};   // double low tick
	case Sound::ToggleOn: return {{{1000, 50, false}, {1320, 60, false}}, 2};          // short rising chirp
	case Sound::ToggleOff: return {{{1320, 50, false}, {1000, 60, false}}, 2};         // short falling chirp
	case Sound::Saved: return {{{523, 60, false}, {659, 60, false}, {784, 100, false}}, 3};  // arpeggio up
	case Sound::Loaded: return {{{784, 60, false}, {659, 60, false}, {523, 100, false}}, 3}; // arpeggio down
	case Sound::Error: return {{{110, 300, true}}, 1};                                 // long low buzz
	case Sound::CountdownTick: return {{{1000, 60, false}}, 1};
	case Sound::RecordingStarted: return {{{600, 60, false}, {0, 30, false}, {600, 60, false}, {0, 30, false}, {900, 110, false}}, 5};
	case Sound::RecordingStopped: return {{{900, 60, false}, {0, 30, false}, {900, 60, false}, {0, 30, false}, {600, 110, false}}, 5};
	}
	return {{{440, 100, false}}, 1};
}

struct WavBuffer {
	uint8_t* data = nullptr;
	size_t size = 0;
};

void put16(uint8_t* p, uint32_t v) { p[0] = static_cast<uint8_t>(v); p[1] = static_cast<uint8_t>(v >> 8); }
void put32(uint8_t* p, uint32_t v) { put16(p, v & 0xffff); put16(p + 2, v >> 16); }

WavBuffer buildWav(const Pattern& pattern) {
	size_t samples = 0;
	for (int i = 0; i < pattern.count; ++i) samples += static_cast<size_t>(pattern.tones[i].ms) * kSampleRate / 1000;
	const size_t dataBytes = samples * 2;
	WavBuffer w;
	w.size = 44 + dataBytes;
	w.data = new uint8_t[w.size]; // lives until process exit: the audio stack may still be reading it
	uint8_t* h = w.data;
	std::memcpy(h, "RIFF", 4);
	put32(h + 4, static_cast<uint32_t>(36 + dataBytes));
	std::memcpy(h + 8, "WAVEfmt ", 8);
	put32(h + 16, 16);              // fmt chunk size
	put16(h + 20, 1);               // PCM
	put16(h + 22, 1);               // mono
	put32(h + 24, kSampleRate);
	put32(h + 28, kSampleRate * 2); // byte rate
	put16(h + 32, 2);               // block align
	put16(h + 34, 16);              // bits per sample
	std::memcpy(h + 36, "data", 4);
	put32(h + 40, static_cast<uint32_t>(dataBytes));

	uint8_t* p = h + 44;
	const int fade = kSampleRate * 4 / 1000; // 4 ms ramps avoid clicks
	for (int i = 0; i < pattern.count; ++i) {
		const Tone& t = pattern.tones[i];
		const int n = t.ms * kSampleRate / 1000;
		for (int k = 0; k < n; ++k) {
			double v = 0;
			if (t.freq > 0) {
				const double ph = 2.0 * kPi * t.freq * k / kSampleRate;
				// buzz: fundamental plus odd harmonics, scaled to stay within the amplitude budget
				v = t.buzz ? (std::sin(ph) + std::sin(3 * ph) / 3 + std::sin(5 * ph) / 5 + std::sin(7 * ph) / 7) * 0.8 : std::sin(ph);
				double env = 1.0;
				if (k < fade) env = static_cast<double>(k) / fade;
				if (n - 1 - k < fade) env = std::min(env, static_cast<double>(n - 1 - k) / fade);
				v *= env * kAmplitude;
			}
			const int s = static_cast<int>(std::lround(std::clamp(v, -1.0, 1.0) * 32767.0));
			put16(p, static_cast<uint32_t>(static_cast<uint16_t>(static_cast<int16_t>(s))));
			p += 2;
		}
	}
	return w;
}

// All state is trivially destructible / leaked on purpose: nothing here may run destructors while
// a worker thread or the audio stack could still be using it during process shutdown.
std::once_flag g_buildOnce;
WavBuffer g_wavs[kSoundCount];
std::atomic<bool> g_wavsReady{false};

std::mutex& workerMutex() {
	static std::mutex* m = new std::mutex;
	return *m;
}
HANDLE g_wakeEvent = nullptr;
HANDLE g_thread = nullptr;
std::atomic<int> g_pending{-1};
std::atomic<bool> g_quit{false};

void buildAll() {
	try {
		for (int i = 0; i < kSoundCount; ++i) g_wavs[i] = buildWav(patternFor(static_cast<Sound>(i)));
		g_wavsReady.store(true);
	} catch (...) {
		// out of memory: stay silent
	}
}

DWORD WINAPI soundThread(LPVOID) {
	for (;;) {
		WaitForSingleObject(g_wakeEvent, INFINITE);
		if (g_quit.load()) break;
		const int s = g_pending.exchange(-1);
		if (s < 0 || s >= kSoundCount) continue;
		std::call_once(g_buildOnce, buildAll);
		if (!g_wavsReady.load()) continue;
		// SND_ASYNC: returns at once and replaces a sound that is still playing
		PlaySoundW(reinterpret_cast<LPCWSTR>(g_wavs[s].data), nullptr, SND_MEMORY | SND_ASYNC | SND_NODEFAULT);
	}
	PlaySoundW(nullptr, nullptr, 0);
	return 0;
}

} // namespace

namespace detail {

WavView soundWav(Sound sound) {
	const int s = static_cast<int>(sound);
	if (s < 0 || s >= kSoundCount) return {};
	try {
		std::call_once(g_buildOnce, buildAll);
	} catch (...) {
		return {};
	}
	if (!g_wavsReady.load()) return {};
	return {g_wavs[s].data, g_wavs[s].size};
}

void shutdownSound() {
	try {
		std::lock_guard lock(workerMutex());
		if (!g_thread) return;
		g_quit.store(true);
		SetEvent(g_wakeEvent);
		WaitForSingleObject(g_thread, 2000);
		CloseHandle(g_thread);
		g_thread = nullptr;
		g_quit.store(false);
	} catch (...) {
	}
}

} // namespace detail

void playSound(Sound sound) {
	const int s = static_cast<int>(sound);
	if (s < 0 || s >= kSoundCount) return;
	try {
		{
			std::lock_guard lock(workerMutex());
			if (!g_wakeEvent) g_wakeEvent = CreateEventW(nullptr, FALSE, FALSE, nullptr);
			if (!g_wakeEvent) return;
			if (!g_thread) {
				g_thread = CreateThread(nullptr, 64 * 1024, soundThread, nullptr, 0, nullptr);
				if (!g_thread) {
					LOG_WARN("audio feedback unavailable (thread creation failed, error %lu)", GetLastError());
					return;
				}
			}
		}
		g_pending.store(s);
		SetEvent(g_wakeEvent);
	} catch (...) {
	}
}

} // namespace ovrmc
