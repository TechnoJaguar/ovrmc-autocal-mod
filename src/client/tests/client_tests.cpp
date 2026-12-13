// Tests for ovrmc::Client against a fake driver that implements the server side of
// shared/protocol.h inside this process (private object names, so a real driver is not disturbed).
#include "../client_internal.h"
#include "../ovrmc_client.h"

#include <atomic>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <thread>
#include <vector>

#include <windows.h>

using namespace ovrmc;

namespace {

int g_checks = 0;

#define CHECK(cond)                                                                    \
	do {                                                                               \
		++g_checks;                                                                    \
		if (!(cond)) {                                                                 \
			fprintf(stderr, "FAILED %s:%d: %s\n", __FILE__, __LINE__, #cond);          \
			fflush(stderr);                                                            \
			std::exit(1);                                                              \
		}                                                                              \
	} while (0)

std::wstring g_mappingName, g_mutexName;

// Server side of the protocol, written from protocol.h only.
class FakeDriver {
public:
	FakeDriver() = default;
	~FakeDriver() { close(); }

	void open(uint32_t magic = kProtocolMagic, uint32_t version = kProtocolVersion,
	          uint32_t size = static_cast<uint32_t>(sizeof(ControlBlock)), uint32_t pid = GetCurrentProcessId()) {
		mapping_ = CreateFileMappingW(INVALID_HANDLE_VALUE, nullptr, PAGE_READWRITE, 0, sizeof(ControlBlock),
		                              g_mappingName.c_str());
		CHECK(mapping_ != nullptr);
		CHECK(GetLastError() != ERROR_ALREADY_EXISTS);
		block_ = static_cast<ControlBlock*>(MapViewOfFile(mapping_, FILE_MAP_ALL_ACCESS, 0, 0, sizeof(ControlBlock)));
		CHECK(block_ != nullptr);
		mutex_ = CreateMutexW(nullptr, FALSE, g_mutexName.c_str());
		CHECK(mutex_ != nullptr);
		std::memset(block_, 0, sizeof(ControlBlock));
		block_->version = version;
		block_->size = size;
		block_->driverPid = pid;
		block_->magic = magic;
	}

	void close() {
		stopPublishing();
		if (block_) UnmapViewOfFile(block_);
		if (mapping_) CloseHandle(mapping_);
		if (mutex_) CloseHandle(mutex_);
		block_ = nullptr;
		mapping_ = mutex_ = nullptr;
	}

	// Every byte of the status is derived from n, so a torn read is detectable.
	static void fill(Status& s, uint64_t n) {
		const double v = static_cast<double>(n);
		s.flags = static_cast<uint32_t>(n);
		s.trackerType = static_cast<uint32_t>(n % 5);
		s.translationStrength = v;
		s.rotationStrength = v + 1;
		s.stabilizerStrength = v + 2;
		s.offsetForward = v + 3;
		s.offsetDown = v + 4;
		s.offsetRight = v + 5;
		s.offsetYaw = v + 6;
		for (PoseStatus* p : {&s.reference, &s.tracker, &s.delta}) {
			for (double& x : p->p) x = v;
			for (double& x : p->q) x = -v;
		}
		s.poseRateHz = v;
		s.hookMicrosAvg = v;
		s.hookMicrosMax = v;
		s.uptimeMs = n;
		const char c = static_cast<char>('A' + n % 26);
		std::memset(s.message, c, sizeof(s.message) - 1);
		s.message[sizeof(s.message) - 1] = 0;
		for (DeviceStatus& d : s.devices) {
			d.present = 1;
			d.deviceClass = static_cast<uint8_t>(n % 6);
			d.role = static_cast<uint8_t>(n % 3);
			d.reserved = 0;
			std::memset(d.serial, c, sizeof(d.serial) - 1);
			d.serial[sizeof(d.serial) - 1] = 0;
		}
	}

	static bool consistent(const Status& s) {
		Status expected{};
		fill(expected, s.uptimeMs);
		expected.statusCounter = s.statusCounter;
		return std::memcmp(&expected, &s, sizeof(Status)) == 0;
	}

	void publish(uint64_t n) {
		Status s{};
		fill(s, n);
		s.statusCounter = ++counter_;
		InterlockedIncrement(&block_->statusSeq); // odd: write in progress
		std::memcpy(&block_->status, &s, sizeof(Status));
		InterlockedIncrement(&block_->statusSeq);
	}

	// intervalMs 0 = publish as fast as possible.
	void startPublishing(unsigned intervalMs) {
		stopPublishing();
		stop_ = false;
		publisher_ = std::thread([this, intervalMs] {
			uint64_t n = 0;
			while (!stop_) {
				publish(++n);
				if (intervalMs) Sleep(intervalMs);
			}
		});
	}

	void stopPublishing() {
		stop_ = true;
		if (publisher_.joinable()) publisher_.join();
	}

	bool poll(Command& out) {
		const long read = block_->readIndex;
		if (read == block_->writeIndex) return false;
		std::memcpy(&out, &block_->commands[static_cast<uint32_t>(read) % kCommandSlots], sizeof(Command));
		InterlockedIncrement(&block_->readIndex);
		return true;
	}

	ControlBlock* block() { return block_; }
	HANDLE mutex() { return mutex_; }

private:
	HANDLE mapping_ = nullptr;
	HANDLE mutex_ = nullptr;
	ControlBlock* block_ = nullptr;
	uint64_t counter_ = 0;
	std::thread publisher_;
	std::atomic<bool> stop_{false};
};

void testNoMapping() {
	Client c;
	std::string error;
	CHECK(!c.connect(&error));
	CHECK(!error.empty());
	CHECK(error.find("not running") != std::string::npos);
	CHECK(!c.connected());
	CHECK(!c.connect()); // error pointer is optional
	Status s{};
	CHECK(!c.status(s));
	CHECK(!c.driverAlive());
	CHECK(!c.sendAction(Action::Calibrate));
	CHECK(!c.setActive(true));
	CHECK(!c.setValue("tracker.type", "yaw"));
	c.disconnect(); // harmless when not connected
}

void testHeaderValidation() {
	{
		FakeDriver d;
		d.open(kProtocolMagic, kProtocolVersion + 1);
		Client c;
		std::string error;
		CHECK(!c.connect(&error));
		CHECK(error.find("version") != std::string::npos);
		CHECK(!c.connected());
	}
	{
		FakeDriver d;
		d.open(0x12345678);
		Client c;
		std::string error;
		CHECK(!c.connect(&error));
		CHECK(!error.empty());
		CHECK(!c.connected());
	}
	{
		FakeDriver d;
		d.open(kProtocolMagic, kProtocolVersion, static_cast<uint32_t>(sizeof(ControlBlock)) - 8);
		Client c;
		std::string error;
		CHECK(!c.connect(&error));
		CHECK(error.find("size") != std::string::npos);
	}
	{ // mapping smaller than the header
		HANDLE tiny = CreateFileMappingW(INVALID_HANDLE_VALUE, nullptr, PAGE_READWRITE, 0, 16, g_mappingName.c_str());
		CHECK(tiny != nullptr);
		Client c;
		CHECK(!c.connect());
		CloseHandle(tiny);
	}
	{ // mapping of a smaller size that claims to be complete
		HANDLE small = CreateFileMappingW(INVALID_HANDLE_VALUE, nullptr, PAGE_READWRITE, 0, 4096, g_mappingName.c_str());
		CHECK(small != nullptr);
		auto* header = static_cast<ControlBlock*>(MapViewOfFile(small, FILE_MAP_ALL_ACCESS, 0, 0, 0));
		CHECK(header != nullptr);
		header->magic = kProtocolMagic;
		header->version = kProtocolVersion;
		header->size = static_cast<uint32_t>(sizeof(ControlBlock));
		Client c;
		CHECK(!c.connect());
		UnmapViewOfFile(header);
		CloseHandle(small);
	}
	{ // after all those failures a good mapping still connects
		FakeDriver d;
		d.open();
		Client c;
		std::string error;
		CHECK(c.connect(&error));
		CHECK(c.connected());
		c.disconnect();
		CHECK(!c.connected());
		Status s{};
		CHECK(!c.status(s));
		CHECK(c.connect()); // reconnect works
	}
}

void testStaleMapping() {
	// A mapping whose owning process has exited (kept alive by another client) must be rejected.
	STARTUPINFOW si{sizeof(si)};
	PROCESS_INFORMATION pi{};
	wchar_t cmd[] = L"cmd.exe /c exit 0";
	CHECK(CreateProcessW(nullptr, cmd, nullptr, nullptr, FALSE, CREATE_NO_WINDOW, nullptr, nullptr, &si, &pi));
	CHECK(WaitForSingleObject(pi.hProcess, 20000) == WAIT_OBJECT_0);
	{
		FakeDriver d; // holding pi.hProcess keeps the pid from being reused
		d.open(kProtocolMagic, kProtocolVersion, static_cast<uint32_t>(sizeof(ControlBlock)), pi.dwProcessId);
		Client c;
		std::string error;
		CHECK(!c.connect(&error));
		CHECK(error.find("not running") != std::string::npos);
	}
	CloseHandle(pi.hThread);
	CloseHandle(pi.hProcess);
}

void testStatusNotTorn() {
	FakeDriver d;
	d.open();
	d.publish(1);
	Client c;
	CHECK(c.connect());
	Status s{};
	CHECK(c.status(s));
	CHECK(s.uptimeMs == 1 && s.statusCounter == 1);
	CHECK(FakeDriver::consistent(s));

	d.startPublishing(0);
	std::atomic<int> failures{0};
	std::atomic<long long> reads{0}, distinct{0};
	std::vector<std::thread> readers;
	for (int t = 0; t < 3; ++t) {
		readers.emplace_back([&] {
			Client own;
			if (!own.connect()) { ++failures; return; }
			const ULONGLONG end = GetTickCount64() + 1500;
			uint64_t last = 0;
			while (GetTickCount64() < end) {
				Status snap{};
				if (!own.status(snap)) continue; // bounded retries exhausted under a hammering writer: allowed
				++reads;
				if (!FakeDriver::consistent(snap)) ++failures;
				if (snap.statusCounter < last) ++failures; // never goes backwards
				if (snap.statusCounter != last) ++distinct;
				last = snap.statusCounter;
			}
		});
	}
	for (auto& r : readers) r.join();
	d.stopPublishing();
	printf("  status: %lld snapshots read, %lld distinct, %d inconsistent\n", reads.load(), distinct.load(), failures.load());
	CHECK(failures == 0);
	CHECK(reads > 1000);
	CHECK(distinct > 100);

	// Writer stuck mid-update (odd sequence): status() gives up quickly instead of hanging.
	InterlockedIncrement(&d.block()->statusSeq);
	const ULONGLONG t0 = GetTickCount64();
	CHECK(!c.status(s));
	CHECK(GetTickCount64() - t0 < 1000);
	InterlockedIncrement(&d.block()->statusSeq);
	CHECK(c.status(s));
}

void testCommandsInOrder() {
	FakeDriver d;
	d.open();
	Client c;
	CHECK(c.connect());

	const int kTotal = 1000; // far beyond kCommandSlots: exercises index wraparound
	std::vector<Command> received;
	std::atomic<bool> done{false};
	std::thread consumer([&] {
		Command cmd;
		while (!done || d.block()->readIndex != d.block()->writeIndex) {
			if (d.poll(cmd)) received.push_back(cmd);
			else SwitchToThread();
		}
	});
	const int actionCount = static_cast<int>(Action::Count) - 1;
	for (int i = 0; i < kTotal; ++i) {
		bool ok = false;
		for (int attempt = 0; attempt < 2000 && !ok; ++attempt) { // retry while the queue is momentarily full
			switch (i % 3) {
			case 0: ok = c.sendAction(static_cast<Action>(1 + i % actionCount), (i & 1) != 0); break;
			case 1: ok = c.setActive((i / 3) % 2 == 0); break;
			default: ok = c.setValue("translation_filter.strength", std::to_string(i)); break;
			}
			if (!ok) Sleep(1);
		}
		CHECK(ok);
	}
	done = true;
	consumer.join();

	CHECK(received.size() == static_cast<size_t>(kTotal));
	for (int i = 0; i < kTotal; ++i) {
		const Command& r = received[static_cast<size_t>(i)];
		Command expected{};
		switch (i % 3) {
		case 0:
			expected.type = static_cast<uint32_t>(CommandType::Action);
			expected.action = static_cast<uint32_t>(1 + i % actionCount);
			expected.flags = (i & 1) ? 1u : 0u;
			break;
		case 1:
			expected.type = static_cast<uint32_t>(CommandType::SetActive);
			expected.value = (i / 3) % 2 == 0 ? 1.0 : 0.0;
			break;
		default:
			expected.type = static_cast<uint32_t>(CommandType::SetValue);
			snprintf(expected.text, sizeof(expected.text), "translation_filter.strength=%d", i);
			break;
		}
		CHECK(std::memcmp(&expected, &r, sizeof(Command)) == 0); // intact, including zeroed padding fields
	}
	CHECK(d.block()->writeIndex == kTotal);
	CHECK(d.block()->readIndex == kTotal);
}

void testQueueFull() {
	FakeDriver d;
	d.open();
	// Start close to the 32-bit wrap of the indices to cover that arithmetic as well.
	d.block()->writeIndex = d.block()->readIndex = -10; // 0xFFFFFFF6
	Client c;
	CHECK(c.connect());
	for (uint32_t i = 0; i < kCommandSlots; ++i) CHECK(c.setValue("k.v", std::to_string(i)));
	CHECK(!c.setValue("k.v", "overflow"));
	CHECK(!c.sendAction(Action::Calibrate));
	CHECK(!c.setActive(true));
	CHECK(static_cast<uint32_t>(d.block()->writeIndex) - static_cast<uint32_t>(d.block()->readIndex) == kCommandSlots);

	Command cmd;
	CHECK(d.poll(cmd));
	CHECK(std::string(cmd.text) == "k.v=0");
	CHECK(c.setValue("k.v", "64")); // one slot free again
	CHECK(!c.setValue("k.v", "65"));
	for (uint32_t i = 1; i <= kCommandSlots; ++i) {
		CHECK(d.poll(cmd));
		CHECK(cmd.type == static_cast<uint32_t>(CommandType::SetValue));
		CHECK(std::string(cmd.text) == "k.v=" + std::to_string(i));
	}
	CHECK(!d.poll(cmd));
}

void testArgumentValidation() {
	FakeDriver d;
	d.open();
	Client c;
	CHECK(c.connect());
	CHECK(!c.sendAction(Action::None));
	CHECK(!c.sendAction(Action::Count));
	CHECK(!c.setValue("", "1"));
	CHECK(!c.setValue("a=b", "1"));
	const std::string key = "section.key";
	const size_t capacity = sizeof(Command{}.text);
	CHECK(c.setValue(key, std::string(capacity - key.size() - 2, 'x')));  // exactly fills text incl. NUL
	CHECK(!c.setValue(key, std::string(capacity - key.size() - 1, 'x'))); // one too long
	Command cmd;
	CHECK(d.poll(cmd));
	CHECK(cmd.text[capacity - 1] == 0);
	CHECK(std::strlen(cmd.text) == capacity - 1);
	CHECK(!d.poll(cmd)); // rejected commands were not queued
	CHECK(c.setValue("tracker.serial", "")); // empty value is legal ("first generic tracker")
	CHECK(d.poll(cmd));
	CHECK(std::string(cmd.text) == "tracker.serial=");
}

void testMultipleProducers() {
	FakeDriver d;
	d.open();
	const int kThreads = 4, kPerThread = 400;
	std::vector<std::vector<int>> seen(kThreads);
	std::atomic<bool> done{false};
	std::atomic<int> bad{0};
	std::thread consumer([&] {
		Command cmd;
		while (!done || d.block()->readIndex != d.block()->writeIndex) {
			if (!d.poll(cmd)) { SwitchToThread(); continue; }
			int thread = -1, index = -1;
			if (cmd.type != static_cast<uint32_t>(CommandType::SetValue) ||
			    sscanf(cmd.text, "producer.%d=%d", &thread, &index) != 2 || thread < 0 || thread >= kThreads) {
				++bad;
				continue;
			}
			seen[static_cast<size_t>(thread)].push_back(index);
		}
	});
	std::vector<std::thread> producers;
	for (int t = 0; t < kThreads; ++t) {
		producers.emplace_back([&, t] {
			Client own;
			if (!own.connect()) { ++bad; return; }
			for (int i = 0; i < kPerThread; ++i) {
				bool ok = false;
				for (int attempt = 0; attempt < 5000 && !ok; ++attempt) {
					ok = own.setValue("producer." + std::to_string(t), std::to_string(i), 1000);
					if (!ok) Sleep(1);
				}
				if (!ok) ++bad;
			}
		});
	}
	for (auto& p : producers) p.join();
	done = true;
	consumer.join();
	CHECK(bad == 0);
	for (int t = 0; t < kThreads; ++t) {
		const auto& v = seen[static_cast<size_t>(t)];
		CHECK(v.size() == static_cast<size_t>(kPerThread));
		for (int i = 0; i < kPerThread; ++i) CHECK(v[static_cast<size_t>(i)] == i); // per-producer order kept
	}
}

void testMutexTimeoutAndAbandon() {
	FakeDriver d;
	d.open();
	Client c;
	CHECK(c.connect());

	// Another client holds the mutex: send must give up after its timeout.
	HANDLE acquired = CreateEventW(nullptr, TRUE, FALSE, nullptr);
	HANDLE release = CreateEventW(nullptr, TRUE, FALSE, nullptr);
	std::thread holder([&] {
		WaitForSingleObject(d.mutex(), INFINITE);
		SetEvent(acquired);
		WaitForSingleObject(release, INFINITE);
		ReleaseMutex(d.mutex());
	});
	WaitForSingleObject(acquired, INFINITE);
	const ULONGLONG t0 = GetTickCount64();
	CHECK(!c.sendAction(Action::Calibrate, false, 100));
	const ULONGLONG elapsed = GetTickCount64() - t0;
	CHECK(elapsed >= 80 && elapsed < 2000);
	CHECK(d.block()->writeIndex == 0);
	SetEvent(release);
	holder.join();
	CHECK(c.sendAction(Action::Calibrate, false, 100));

	// A client that died while holding the mutex must not lock everybody else out.
	std::thread dying([&] { WaitForSingleObject(d.mutex(), INFINITE); }); // exits without releasing
	dying.join();
	CHECK(c.sendAction(Action::SaveConfig, true, 100));
	CHECK(c.sendAction(Action::ReloadConfig, false, 100)); // and the mutex was released properly afterwards
	Command cmd;
	CHECK(d.poll(cmd) && cmd.action == static_cast<uint32_t>(Action::Calibrate));
	CHECK(d.poll(cmd) && cmd.action == static_cast<uint32_t>(Action::SaveConfig) && cmd.flags == 1);
	CHECK(d.poll(cmd) && cmd.action == static_cast<uint32_t>(Action::ReloadConfig) && cmd.flags == 0);
	CloseHandle(acquired);
	CloseHandle(release);
}

void testDriverAlive() {
	FakeDriver d;
	d.open();
	d.startPublishing(50); // like the real driver: ~20 Hz
	Client c;
	CHECK(c.connect());
	for (int i = 0; i < 10; ++i) {
		CHECK(c.driverAlive(300));
		Sleep(60);
	}
	d.stopPublishing();
	CHECK(c.driverAlive(300)); // last publish was less than 300 ms ago
	Sleep(500);
	CHECK(!c.driverAlive(300));
	CHECK(!c.driverAlive(300));
	Status s{};
	CHECK(c.status(s)); // last snapshot is still readable
	CHECK(c.driverAlive(60000)); // a generous limit still accepts it
	d.startPublishing(50);
	Sleep(150);
	CHECK(c.driverAlive(300)); // recovers when the driver publishes again
	d.stopPublishing();
	c.disconnect();
	CHECK(!c.driverAlive(60000));
}

struct Test { const char* name; void (*fn)(); };
const Test kTests[] = {
	{"connect fails cleanly without a mapping", testNoMapping},
	{"header validation (magic, version, size)", testHeaderValidation},
	{"stale mapping of an exited driver is rejected", testStaleMapping},
	{"status snapshots are never torn", testStatusNotTorn},
	{"commands arrive intact and in order (wraparound)", testCommandsInOrder},
	{"queue full handling", testQueueFull},
	{"argument validation", testArgumentValidation},
	{"multiple producers", testMultipleProducers},
	{"mutex timeout and abandoned mutex", testMutexTimeoutAndAbandon},
	{"driverAlive follows the status counter", testDriverAlive},
};

// Manual aid, not run by ctest: `ovrmc_client_tests --serve [seconds]` stands in for the driver under the
// real object names so ovrmc-ctl and the panel can be tried without SteamVR. Refuses if a driver is running.
int serve(int seconds) {
	g_mappingName = kControlMappingName;
	g_mutexName = kControlMutexName;
	HANDLE probe = OpenFileMappingW(FILE_MAP_READ, FALSE, kControlMappingName);
	if (probe) {
		CloseHandle(probe);
		fprintf(stderr, "a driver (or another fake) already owns the control channel\n");
		return 1;
	}
	FakeDriver d;
	d.open();
	Status s{};
	s.flags = kStatusEnabled | kStatusHooked | kStatusHmdSeen | kStatusTrackerConnected;
	s.translationStrength = 0.5;
	s.rotationStrength = 0.4;
	s.stabilizerStrength = 0.3;
	s.offsetForward = 12;
	s.offsetYaw = -3;
	for (PoseStatus* p : {&s.reference, &s.tracker, &s.delta}) p->q[0] = 1;
	s.reference.p[1] = 0.8;
	s.poseRateHz = 1000;
	s.hookMicrosAvg = 1.5;
	s.hookMicrosMax = 9;
	const char* serials[] = {"LHR-HMD00001", "LHR-CTRL0001", "LHR-CTRL0002", "LHR-TRACKER1"};
	const uint8_t classes[] = {1, 2, 2, 3};
	for (int i = 0; i < 4; ++i) {
		s.devices[i].present = 1;
		s.devices[i].deviceClass = classes[i];
		s.devices[i].role = static_cast<uint8_t>(i == 0 ? DeviceRole::Compensated : i == 3 ? DeviceRole::Reference : DeviceRole::None);
		strcpy(s.devices[i].serial, serials[i]);
	}
	strcpy(s.message, "fake driver started");
	const ULONGLONG start = GetTickCount64();
	uint64_t counter = 0;
	while (GetTickCount64() - start < static_cast<ULONGLONG>(seconds) * 1000) {
		Command c;
		while (d.poll(c)) {
			printf("command type=%u action=%u (%s) flags=%u value=%g text='%s'\n", c.type, c.action,
			       actionName(static_cast<Action>(c.action)) ? actionName(static_cast<Action>(c.action)) : "-", c.flags,
			       c.value, c.text);
			fflush(stdout);
			if (c.type == static_cast<uint32_t>(CommandType::SetActive)) {
				s.flags = c.value != 0 ? (s.flags | kStatusActive | kStatusCalibrated) : (s.flags & ~kStatusActive);
				strcpy(s.message, c.value != 0 ? "activated" : "deactivated");
			} else if (c.type == static_cast<uint32_t>(CommandType::Action)) {
				if (c.action == static_cast<uint32_t>(Action::ToggleActive)) s.flags ^= kStatusActive;
				if (c.action == static_cast<uint32_t>(Action::ToggleRecording)) s.flags ^= kStatusRecording;
				if (c.action == static_cast<uint32_t>(Action::OffsetForward)) s.offsetForward += (c.flags & 1) ? 10 : 1;
				snprintf(s.message, sizeof(s.message), "action %s", actionName(static_cast<Action>(c.action)));
			} else {
				double v = 0;
				if (sscanf(c.text, "translation_filter.strength=%lf", &v) == 1) s.translationStrength = v;
				snprintf(s.message, sizeof(s.message), "set %s", c.text);
			}
		}
		const double t = static_cast<double>(GetTickCount64() - start) / 1000.0;
		s.tracker.p[0] = 0.05 * t;
		s.uptimeMs = GetTickCount64() - start;
		s.statusCounter = ++counter;
		InterlockedIncrement(&d.block()->statusSeq);
		std::memcpy(&d.block()->status, &s, sizeof(Status));
		InterlockedIncrement(&d.block()->statusSeq);
		Sleep(50);
	}
	return 0;
}

} // namespace

int main(int argc, char** argv) {
	if (argc >= 2 && std::strcmp(argv[1], "--serve") == 0) return serve(argc >= 3 ? std::atoi(argv[2]) : 60);
	const std::wstring suffix = std::to_wstring(GetCurrentProcessId());
	g_mappingName = L"Local\\OVRMC_Test_Control_" + suffix;
	g_mutexName = L"Local\\OVRMC_Test_Mutex_" + suffix;
	detail::setChannelNamesForTesting(g_mappingName.c_str(), g_mutexName.c_str());

	static_assert(sizeof(Command) == 128, "Command layout changed");
	for (const Test& t : kTests) {
		printf("[ RUN  ] %s\n", t.name);
		fflush(stdout);
		const int before = g_checks;
		t.fn();
		printf("[  OK  ] %s (%d checks)\n", t.name, g_checks - before);
	}
	printf("All %zu tests passed (%d checks).\n", sizeof(kTests) / sizeof(kTests[0]), g_checks);
	return 0;
}
