// Per-game profile switching (games.h): list parsing, preset table, profile creation from a preset,
// the AutoSwitcher state machine and the ini round trip of the new keys.
#include "test_util.h"

#include <fstream>

#include "../../runtime/runtime.h"
#include "../engine.h"
#include "../model.h"
#include "../games.h"

#include <thread>

using namespace ovrmc;
using namespace ovrmc::screen;

namespace {

Profile named(const std::string& name, std::vector<std::string> exes = {}, std::vector<int> ids = {}) {
	Profile p;
	p.name = name;
	p.gameExes = std::move(exes);
	p.gameIds = std::move(ids);
	return p;
}

void testLists() {
	std::printf("games: lists\n");
	const auto exes = parseExeList(" ACS.exe;AC2-Win64-Shipping ,  C:\\Games\\rf2\\rFactor2.exe;; acs.exe");
	CHECK(exes.size() == 3);
	CHECK(exes.size() == 3 && exes[0] == "acs.exe" && exes[1] == "ac2-win64-shipping.exe" && exes[2] == "rfactor2.exe");
	CHECK(formatExeList(exes) == "acs.exe; ac2-win64-shipping.exe; rfactor2.exe");
	CHECK(parseExeList(formatExeList(exes)) == exes);
	CHECK(parseExeList("").empty());
	const auto ids = parseIdList("1002, 1002; abc 7x -3 0 2015");
	CHECK(ids.size() == 2 && ids[0] == 1002 && ids[1] == 2015);
	CHECK(formatIdList(ids) == "1002; 2015");
	CHECK(parseIdList(formatIdList(ids)) == ids);
}

void testPresets() {
	std::printf("games: presets\n");
	CHECK(!gamePresets().empty());
	for (const GamePreset& p : gamePresets()) {
		CHECK(p.name && *p.name);
		CHECK(p.note && *p.note);
		CHECK(!p.exes.empty() || !p.trackirIds.empty());
		for (const std::string& e : p.exes) CHECK(parseExeList(e).size() == 1 && parseExeList(e)[0] == e); // already normalised
	}
	const GamePreset* ac = findPreset({"explorer.exe", "acs.exe"}, 0);
	CHECK(ac && std::string(ac->name) == "Assetto Corsa");
	CHECK(ac && ac->invert == axisBit(5));
	CHECK(findPreset({"explorer.exe"}, 1002) == ac);
	CHECK(findPreset({"explorer.exe"}, 0) == nullptr);
	CHECK(findPreset({}, 999999) == nullptr);

	Profile base = named("Default");
	base.axes[4].invertPost = false;
	base.axes[5].invertPost = false;
	base.source.gain = {-1.65, 1, 1.39, 1, -1.13, -1.1};
	const Profile acProfile = profileFromPreset(base, *ac, "Assetto Corsa");
	CHECK(acProfile.name == "Assetto Corsa");
	CHECK(acProfile.gameExes == ac->exes && acProfile.gameIds == ac->trackirIds);
	CHECK(acProfile.axes[5].invertPost && !acProfile.axes[4].invertPost && !acProfile.axes[3].invertPost);
	CHECK(acProfile.source == base.source && acProfile.geometry == base.geometry);
	CHECK(acProfile.notes.find("Roll") != std::string::npos);
	CHECK(ac && ac->updateRate == 333 && acProfile.updateRate == 333);
	CHECK(base.updateRate == kDefaultUpdateRate);

	// Game name: the running known game wins over the shared id's table name.
	CHECK(connectedGameName({"acs.exe"}, 1002, "Lock-On: Modern Air Combat") == "Assetto Corsa");
	CHECK(connectedGameName({"lockon.exe"}, 1002, "Lock-On: Modern Air Combat") == "Lock-On: Modern Air Combat");
	CHECK(connectedGameName({"acs.exe"}, 2015, "Other") == "Other");
	CHECK(connectedGameName({"acs.exe"}, 0, "") == "");

	GamePreset rot{"Rotation game", {"rot.exe"}, {}, axisBit(3), true, "test"};
	const Profile r = profileFromPreset(acProfile, rot, "Rot"); // applied on top of the base's own inversions
	CHECK(r.axes[3].invertPost && r.axes[5].invertPost);
	CHECK(!r.axes[0].enabled && !r.axes[1].enabled && !r.axes[2].enabled && r.geometry.mixEnabled);
}

void testSwitcher() {
	std::printf("games: auto switcher\n");
	std::vector<Profile> profiles = {named("Default"), named("Assetto Corsa", {"acs.exe"}, {1002}),
	                                 named("rF2", {"rfactor2.exe"}), named("By id", {}, {2015})};
	AutoSwitcher sw;
	std::string active = "Default";
	auto step = [&](std::set<std::string> running, int id) {
		const AutoSwitcher::Decision d = sw.update(profiles, active, running, id);
		if (d.change) active = d.profile;
		return d;
	};

	// Nothing running: no change.
	CHECK(!step({"explorer.exe"}, 0).change);
	CHECK(active == "Default" && !sw.automatic());

	// Game starts: switch, then return when it closes.
	CHECK(step({"explorer.exe", "acs.exe"}, 0).change);
	CHECK(active == "Assetto Corsa" && sw.automatic() && sw.returnTo() == "Default");
	CHECK(!step({"acs.exe"}, 1002).change); // stays
	const auto back = step({"explorer.exe"}, 0);
	CHECK(back.change && active == "Default" && !sw.automatic());

	// TrackIR id alone matches when no executable does.
	CHECK(step({"unknown.exe"}, 2015).change && active == "By id");
	CHECK(step({"unknown.exe"}, 0).change && active == "Default");

	// Executable beats id; list order breaks ties.
	CHECK(step({"rfactor2.exe"}, 2015).change && active == "rF2");
	CHECK(step({}, 0).change && active == "Default");

	// Manual choice while a game profile is active sticks until the game closes, and is kept after.
	CHECK(step({"acs.exe"}, 0).change && active == "Assetto Corsa");
	active = "rF2";
	sw.noteManualSelection("rF2");
	CHECK(!step({"acs.exe"}, 0).change && active == "rF2");
	CHECK(!step({"acs.exe"}, 1002).change && active == "rF2");
	CHECK(!step({}, 0).change && active == "rF2");
	// ... and the next game start switches again, returning to the manual choice.
	CHECK(step({"acs.exe"}, 0).change && active == "Assetto Corsa" && sw.returnTo() == "rF2");
	CHECK(step({}, 0).change && active == "rF2");

	// A manual choice with no game running becomes the profile to return to.
	active = "Default";
	sw.noteManualSelection("Default");
	CHECK(step({"acs.exe"}, 0).change && sw.returnTo() == "Default");
	// Renaming the return profile is followed.
	profiles[0].name = "Standard";
	sw.renamed("Default", "Standard");
	CHECK(step({}, 0).change && active == "Standard");

	// The return profile was deleted meanwhile: stay where we are.
	CHECK(step({"acs.exe"}, 0).change && active == "Assetto Corsa");
	profiles.erase(profiles.begin());
	CHECK(!step({}, 0).change && active == "Assetto Corsa" && !sw.automatic());

	// Profile selected by hand before the game starts: nothing to undo when it closes.
	AutoSwitcher sw2;
	active = "rF2";
	sw2.noteManualSelection("rF2");
	CHECK(!sw2.update(profiles, active, {"rfactor2.exe"}, 0).change);
	CHECK(!sw2.update(profiles, active, {}, 0).change && active == "rF2");
}

void testIni() {
	std::printf("games: ini round trip\n");
	wchar_t tmp[MAX_PATH];
	GetTempPathW(MAX_PATH, tmp);
	const std::filesystem::path file =
	    std::filesystem::path(tmp) / ("ovrmc-screen-games-" + std::to_string(GetCurrentProcessId()) + ".ini");
	AppSettings s;
	s.autoSwitch = false;
	s.profiles = {named("Default"), named("Assetto Corsa", {"acs.exe", "acs_x86.exe"}, {1002, 7})};
	s.profiles[1].updateRate = 333;
	s.activeProfile = "Assetto Corsa";
	std::string err;
	CHECK(saveScreenSettings(s, file, &err));
	AppSettings loaded;
	CHECK(loadScreenSettings(loaded, file, &err));
	CHECK(loaded == s);
	CHECK(!loaded.autoSwitch);
	// Old files without the keys: no games, auto switching on.
	{
		std::ofstream out(file, std::ios::trunc);
		out << "[app]\nactive_profile = Default\n[profile:Default]\nnotes = x\n";
	}
	AppSettings old;
	CHECK(loadScreenSettings(old, file, &err));
	CHECK(old.autoSwitch && old.profiles.size() == 1 && old.profiles[0].gameExes.empty() && old.profiles[0].gameIds.empty());
	CHECK(old.profiles[0].updateRate == kDefaultUpdateRate);
	{
		std::ofstream out(file, std::ios::trunc);
		out << "[profile:A]\nupdate_rate = 5000\n[profile:B]\nupdate_rate = 2\n";
	}
	AppSettings clamped;
	CHECK(loadScreenSettings(clamped, file, &err));
	CHECK(clamped.profiles.size() == 2 && clamped.profiles[0].updateRate == kMaxUpdateRate && clamped.profiles[1].updateRate == kMinUpdateRate);
	std::error_code ec;
	std::filesystem::remove(file, ec);
}

} // namespace

void testRate() {
	std::printf("games: engine follows the profile's update rate\n");
	EngineOptions eo;
	eo.ftNames.mapping = "OVRMC_Test_FT_Rate_" + std::to_string(GetCurrentProcessId());
	eo.ftNames.mutex = "OVRMC_Test_FT_RateMutex_" + std::to_string(GetCurrentProcessId());
	eo.dryOutputs = true;
	eo.telemetryMapping = L"OVRMC_Test_NoTelemetry_Rate"; // never the real motion software
	Engine engine(eo);
	Profile p;
	p.updateRate = 333;
	engine.setProfile(p);
	engine.start();
	std::this_thread::sleep_for(std::chrono::milliseconds(1500));
	const double r333 = engine.snapshot().tickRate;
	p.updateRate = 100;
	engine.setProfile(p); // changes while running
	std::this_thread::sleep_for(std::chrono::milliseconds(2500));
	const double r100 = engine.snapshot().tickRate;
	engine.stop();
	std::printf("  measured %.1f Hz (333 set), %.1f Hz (100 set)\n", r333, r100);
	CHECK(std::fabs(r333 - 333) < 15);
	CHECK(std::fabs(r100 - 100) < 6);
}

void testMasterGain() {
	std::printf("games: master gain\n");
	Profile p;
	p.geometry.eyeUp = 90;
	p.geometry.eyeForward = 39;
	p.geometry.screenWidth = 120;
	p.geometry.eyeDistance = 80;
	p.geometry.gameFov = 60;
	p.geometry.mixEnabled = true;
	p.axes[4].factor = 0.8; // per-axis factor still applies
	const Dof dof{30, -20, 15, 4, -3, 5};
	auto run = [&](double gain) {
		p.masterGain = gain;
		Model m;
		m.configure(p);
		return m.step(TrackerType::FlyPt, dof, 0.004);
	};
	const ModelOutput full = run(1.0), half = run(0.5), none = run(0.0), twice = run(2.0);
	for (size_t i = 0; i < 6; ++i) {
		CHECK_NEAR(half.mixed[i], 0.5 * full.mixed[i], 1e-9);
		CHECK_NEAR(twice.mixed[i], 2.0 * full.mixed[i], 1e-9);
		CHECK_NEAR(none.output[i], 0.0, 1e-12);
		CHECK_NEAR(half.physical[i], full.physical[i], 1e-12); // the physical pose itself is not scaled
	}
	CHECK(std::fabs(full.mixed[3]) > 0.1 && std::fabs(full.mixed[4]) > 0.1); // the case exercises mixing

	wchar_t tmp[MAX_PATH];
	GetTempPathW(MAX_PATH, tmp);
	const std::filesystem::path file =
	    std::filesystem::path(tmp) / ("ovrmc-screen-gain-" + std::to_string(GetCurrentProcessId()) + ".ini");
	AppSettings s;
	s.profiles = {named("A")};
	s.profiles[0].masterGain = 0.65;
	s.activeProfile = "A";
	s.hotkeyGainUp = "CTRL+F10";
	s.hotkeyGainDown = "NONE";
	std::string err;
	CHECK(saveScreenSettings(s, file, &err));
	AppSettings loaded;
	CHECK(loadScreenSettings(loaded, file, &err));
	CHECK(loaded == s);
	{
		std::ofstream out(file, std::ios::trunc);
		out << "[profile:A]\nmaster_gain = 7\n[profile:B]\nmaster_gain = -1\n[profile:C]\nnotes = old\n";
	}
	AppSettings c;
	CHECK(loadScreenSettings(c, file, &err));
	CHECK(c.profiles.size() == 3 && c.profiles[0].masterGain == kMasterGainMax && c.profiles[1].masterGain == 0.0 &&
	      c.profiles[2].masterGain == 1.0);
	CHECK(c.hotkeyGainUp == "CTRL+ALT+PGUP" && c.hotkeyGainDown == "CTRL+ALT+PGDN");
	std::error_code ec;
	std::filesystem::remove(file, ec);
}

void testGames() {
	testMasterGain();
	testRate();
	testLists();
	testPresets();
	testSwitcher();
	testIni();
	const auto running = runningExecutables();
	CHECK(!running.empty());
	CHECK(running.count("ovrmc_screen_tests.exe") == 1); // this process, lower case
}
