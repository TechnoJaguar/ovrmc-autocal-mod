#include "games.h"

#include <windows.h>
#include <tlhelp32.h>

#include <algorithm>
#include <cctype>
#include <sstream>

namespace ovrmc::screen {
namespace {

std::string lowerAscii(std::string s) {
	for (char& c : s) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
	return s;
}

std::vector<std::string> tokens(const std::string& text) {
	std::vector<std::string> out;
	std::string cur;
	auto flush = [&] {
		if (!cur.empty()) out.push_back(cur);
		cur.clear();
	};
	for (const char c : text) {
		if (c == ';' || c == ',' || std::isspace(static_cast<unsigned char>(c))) flush();
		else cur += c;
	}
	flush();
	return out;
}

std::string narrow(const wchar_t* w) {
	const int n = WideCharToMultiByte(CP_UTF8, 0, w, -1, nullptr, 0, nullptr, nullptr);
	if (n <= 1) return {};
	std::string s(static_cast<size_t>(n - 1), '\0');
	WideCharToMultiByte(CP_UTF8, 0, w, -1, s.data(), n, nullptr, nullptr);
	return s;
}

constexpr uint8_t kRoll = axisBit(5);

} // namespace

const std::vector<GamePreset>& gamePresets() {
	// Keep this list to games whose behaviour is known. Sources: docs/screen-correction.md, "Game
	// profiles", and docs/game-axis-conventions.md (research of other games: no other confirmed case).
	static const std::vector<GamePreset> presets = {
	    {"Assetto Corsa", {"acs.exe", "acs_x86.exe"}, {1002}, kRoll, false,
	     "Measured on a rig (Dec 2026): yaw, pitch and TX/TY/TZ standard, roll reversed. Physics run at 333 Hz.", 333},
	};
	return presets;
}

const GamePreset* findPreset(const std::set<std::string>& runningExes, int trackirId) {
	for (const GamePreset& p : gamePresets())
		for (const std::string& exe : p.exes)
			if (runningExes.count(exe)) return &p;
	if (trackirId != 0)
		for (const GamePreset& p : gamePresets())
			if (std::find(p.trackirIds.begin(), p.trackirIds.end(), trackirId) != p.trackirIds.end()) return &p;
	return nullptr;
}

std::string connectedGameName(const std::set<std::string>& runningExes, int trackirId, const std::string& tableName) {
	if (trackirId != 0)
		for (const GamePreset& p : gamePresets()) {
			const bool usesId = std::find(p.trackirIds.begin(), p.trackirIds.end(), trackirId) != p.trackirIds.end();
			const bool running = std::any_of(p.exes.begin(), p.exes.end(), [&](const std::string& e) { return runningExes.count(e) != 0; });
			if (usesId && running) return p.name;
		}
	return tableName;
}

std::set<std::string> runningExecutables() {
	std::set<std::string> out;
	const HANDLE snap = CreateToolhelp32Snapshot(TH32CS_SNAPPROCESS, 0);
	if (snap == INVALID_HANDLE_VALUE) return out;
	PROCESSENTRY32W e{};
	e.dwSize = sizeof(e);
	for (BOOL ok = Process32FirstW(snap, &e); ok; ok = Process32NextW(snap, &e)) out.insert(lowerAscii(narrow(e.szExeFile)));
	CloseHandle(snap);
	return out;
}

std::vector<std::string> parseExeList(const std::string& text) {
	std::vector<std::string> out;
	for (std::string t : tokens(text)) {
		t = lowerAscii(t);
		const size_t slash = t.find_last_of("\\/");
		if (slash != std::string::npos) t.erase(0, slash + 1);
		if (t.empty()) continue;
		if (t.size() < 4 || t.compare(t.size() - 4, 4, ".exe") != 0) t += ".exe";
		if (std::find(out.begin(), out.end(), t) == out.end()) out.push_back(t);
	}
	return out;
}

std::string formatExeList(const std::vector<std::string>& exes) {
	std::string s;
	for (const std::string& e : exes) s += (s.empty() ? "" : "; ") + e;
	return s;
}

std::vector<int> parseIdList(const std::string& text) {
	std::vector<int> out;
	for (const std::string& t : tokens(text)) {
		char* end = nullptr;
		const long v = std::strtol(t.c_str(), &end, 10);
		if (end == t.c_str() || *end != '\0' || v <= 0 || v > 1000000) continue;
		if (std::find(out.begin(), out.end(), static_cast<int>(v)) == out.end()) out.push_back(static_cast<int>(v));
	}
	return out;
}

std::string formatIdList(const std::vector<int>& ids) {
	std::string s;
	for (const int id : ids) s += (s.empty() ? "" : "; ") + std::to_string(id);
	return s;
}

bool profileMatches(const Profile& profile, const std::set<std::string>& runningExes, int trackirId) {
	for (const std::string& exe : profile.gameExes)
		if (runningExes.count(exe)) return true;
	return trackirId != 0 && std::find(profile.gameIds.begin(), profile.gameIds.end(), trackirId) != profile.gameIds.end();
}

Profile profileFromPreset(const Profile& base, const GamePreset& preset, const std::string& name) {
	Profile p = base;
	p.name = name;
	p.gameExes = preset.exes;
	p.gameIds = preset.trackirIds;
	for (int i = 0; i < 6; ++i)
		if (preset.invert & axisBit(i)) p.axes[static_cast<size_t>(i)].invertPost = !p.axes[static_cast<size_t>(i)].invertPost;
	if (preset.rotationOnly) {
		for (int i = 0; i < 3; ++i) p.axes[static_cast<size_t>(i)].enabled = false;
		p.geometry.mixEnabled = true;
	}
	if (preset.updateRate > 0) p.updateRate = std::clamp(preset.updateRate, kMinUpdateRate, kMaxUpdateRate);
	std::string inverted;
	for (int i = 0; i < 6; ++i)
		if (preset.invert & axisBit(i)) inverted += (inverted.empty() ? "" : ", ") + std::string(axisName(i));
	p.notes = std::string(preset.name) + " profile, created from \"" + base.name + "\". " +
	          (inverted.empty() ? "No axis inverted for this game." : "Inverted for this game: " + inverted + ".") +
	          (preset.rotationOnly ? " Rotation only: TX/TY/TZ off, translation mixed into yaw and pitch." : "") +
	          (preset.updateRate > 0 ? " Update rate " + std::to_string(static_cast<int>(preset.updateRate)) + " Hz (the game's physics rate)." : "") +
	          "\nSource: " + preset.note;
	return p;
}

// ---------- AutoSwitcher ----------

AutoSwitcher::Decision AutoSwitcher::update(const std::vector<Profile>& profiles, const std::string& active,
                                            const std::set<std::string>& runningExes, int trackirId) {
	Decision d;
	// The matching game profile: executables first, then the TrackIR id.
	const Profile* match = nullptr;
	for (const Profile& p : profiles) {
		if (std::any_of(p.gameExes.begin(), p.gameExes.end(), [&](const std::string& e) { return runningExes.count(e) != 0; })) {
			match = &p;
			break;
		}
	}
	if (!match && trackirId != 0)
		for (const Profile& p : profiles)
			if (std::find(p.gameIds.begin(), p.gameIds.end(), trackirId) != p.gameIds.end()) {
				match = &p;
				break;
			}

	const std::string matchName = match ? match->name : std::string();
	if (matchName != override_) override_.clear(); // the overridden game closed (or another one started)
	matched_ = matchName;

	if (match) {
		// Overridden by hand, or already on the game profile (if the user picked it before the game
		// started there is nothing to undo when it closes).
		if (!override_.empty() || active == matchName) return d;
		if (!automatic_) base_ = active;
		automatic_ = true;
		d.change = true;
		d.profile = matchName;
		d.reason = "game detected";
		return d;
	}

	if (automatic_) {
		automatic_ = false;
		const bool baseExists = std::any_of(profiles.begin(), profiles.end(), [&](const Profile& p) { return p.name == base_; });
		if (baseExists && base_ != active) {
			d.change = true;
			d.profile = base_;
			d.reason = "game closed";
		}
	}
	return d;
}

void AutoSwitcher::noteManualSelection(const std::string& name) {
	if (automatic_) {
		// Overriding the automatic choice: keep the user's profile until this game closes.
		override_ = matched_;
		automatic_ = false;
		return;
	}
	if (matched_.empty()) base_ = name;
}

void AutoSwitcher::renamed(const std::string& from, const std::string& to) {
	if (base_ == from) base_ = to;
	if (matched_ == from) matched_ = to;
	if (override_ == from) override_ = to;
}

} // namespace ovrmc::screen
