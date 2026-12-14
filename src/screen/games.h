// Per-game profile switching. No Qt.
//
// Games disagree about the sign of some head-tracking axes (Assetto Corsa reads roll the other way
// round, for example). Profiles therefore carry a list of games they are meant for, and the
// AutoSwitcher selects the matching profile while such a game runs and returns to the previously
// selected profile when it closes. A built-in table of known games (gamePresets) lets the user
// create a game profile with that game's axis inversions in one click.
#pragma once
#include <cstdint>
#include <set>
#include <string>
#include <vector>
#include "profile.h"

namespace ovrmc::screen {

// Bit per output axis (TX, TY, TZ, yaw, pitch, roll), as in Profile::axes.
constexpr uint8_t axisBit(int axis) { return static_cast<uint8_t>(1u << axis); }

struct GamePreset {
	const char* name;
	std::vector<std::string> exes;  // lower-case executable names
	std::vector<int> trackirIds;    // TrackIR game ids the game registers (0 entries = unknown)
	// Axes this game reads with the opposite sign to the standard (opentrack) convention.
	uint8_t invert = 0;
	bool rotationOnly = false;      // the game ignores TX / TY / TZ
	const char* note;               // where the information comes from
	double updateRate = 0;          // Hz to run at for this game (its physics rate); 0 = keep the base profile's
};

// Known games. Every entry is either measured on this project's rig or documented by a source
// quoted in docs/screen-correction.md; games with unknown behaviour are not listed.
const std::vector<GamePreset>& gamePresets();
// First preset matching one of the running executables (lower case), else the TrackIR id.
const GamePreset* findPreset(const std::set<std::string>& runningExes, int trackirId);
// Name to show for the connected TrackIR game. Several games reuse one id (Assetto Corsa reports
// 1002, opentrack's table calls it "Lock-On: Modern Air Combat"), so a known game whose executable
// is running and that uses this id wins over the table name. Empty `tableName` and no match: "".
std::string connectedGameName(const std::set<std::string>& runningExes, int trackirId, const std::string& tableName);

// Lower-case base names of all running processes (Toolhelp snapshot). Empty on failure.
std::set<std::string> runningExecutables();

// "a.exe; B.EXE" -> {"a.exe", "b.exe"}: split on ';' ',' and whitespace, lower-cased, ".exe"
// appended when missing, duplicates removed, order kept.
std::vector<std::string> parseExeList(const std::string& text);
std::string formatExeList(const std::vector<std::string>& exes);
std::vector<int> parseIdList(const std::string& text); // positive integers, duplicates removed
std::string formatIdList(const std::vector<int>& ids);

// True if `profile` is meant for a game that is running (by executable) or connected (TrackIR id).
bool profileMatches(const Profile& profile, const std::set<std::string>& runningExes, int trackirId);

// Profile for a known game: a copy of `base` (which should be set up for a game that follows the
// standard convention) with the preset's inversions applied on top, its games filled in and, for a
// rotation-only game, TX / TY / TZ switched off and translation mixing switched on.
Profile profileFromPreset(const Profile& base, const GamePreset& preset, const std::string& name);

class AutoSwitcher {
public:
	struct Decision {
		bool change = false;
		std::string profile;   // profile to select when `change`
		std::string reason;    // human-readable, for the status line
	};

	// Call every poll with the profile list, the active profile and what is running. Returns the
	// profile to switch to, if any:
	//  - a game profile matches (executables first, then the TrackIR id; first in list order) and is
	//    not active: switch to it, remembering the active profile as the one to return to;
	//  - no game profile matches any more after an automatic switch: switch back.
	// A profile the user picks by hand while a game profile is active stays until that game closes.
	Decision update(const std::vector<Profile>& profiles, const std::string& active,
	                const std::set<std::string>& runningExes, int trackirId);
	// The user selected `name` by hand.
	void noteManualSelection(const std::string& name);
	// Rename / delete bookkeeping.
	void renamed(const std::string& from, const std::string& to);

	bool automatic() const { return automatic_; }   // the active profile was chosen automatically
	const std::string& returnTo() const { return base_; }
	const std::string& matched() const { return matched_; } // matching game profile ("" = none)

private:
	bool automatic_ = false;
	std::string base_;      // profile to go back to
	std::string matched_;   // game profile currently matching
	std::string override_;  // game profile the user overrode by hand (until it stops matching)
};

} // namespace ovrmc::screen
