// End-to-end integration test of the driver DLL without SteamVR: this executable plays the role
// of vrserver.exe. It loads the built driver, hands it a fake IVRDriverContext (fake
// IVRServerDriverHost_006 + IVRProperties), submits poses for an HMD, a tracker and a controller
// from "driver" threads through the (MinHook-patched) host interface, drives the driver over its
// real control channel with ovrmc::Client and checks what the fake host receives.
//
// Poses are stamped by the driver with QueryPerformanceCounter, so the simulation runs in real
// time: the rig trajectory is evaluated at the actual QPC time of every submission.
#include <atomic>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <mutex>
#include <set>
#include <string>
#include <thread>
#include <vector>

#include <windows.h>
#include <intrin.h>
#include <openvr_driver.h>

#include "../../client/ovrmc_client.h"
#include "../pose_math.h"

#ifndef OVRMC_DRIVER_DLL
#error "OVRMC_DRIVER_DLL must be defined to the path of the driver DLL"
#endif

using namespace ovrmc;

namespace {

// ------------------------------------------------------------------ reporting

int g_failures = 0;
int g_passes = 0;

void check(bool ok, const char* fmt, ...) {
	char text[512];
	va_list args;
	va_start(args, fmt);
	vsnprintf(text, sizeof(text), fmt, args);
	va_end(args);
	std::printf("[%s] %s\n", ok ? "PASS" : "FAIL", text);
	if (ok) ++g_passes;
	else ++g_failures;
}

void info(const char* fmt, ...) {
	char text[1024];
	va_list args;
	va_start(args, fmt);
	vsnprintf(text, sizeof(text), fmt, args);
	va_end(args);
	std::printf("       %s\n", text);
}

LONG WINAPI crashFilter(EXCEPTION_POINTERS* e) {
	std::printf("[FAIL] CRASH: exception 0x%08lX at %p\n", e->ExceptionRecord->ExceptionCode, e->ExceptionRecord->ExceptionAddress);
	HMODULE mod = nullptr;
	char name[MAX_PATH] = "?";
	if (GetModuleHandleExA(GET_MODULE_HANDLE_EX_FLAG_FROM_ADDRESS | GET_MODULE_HANDLE_EX_FLAG_UNCHANGED_REFCOUNT,
	                       static_cast<LPCSTR>(e->ExceptionRecord->ExceptionAddress), &mod) && mod) {
		GetModuleFileNameA(mod, name, sizeof(name));
		std::printf("       in module %s + 0x%llX\n", name,
		            static_cast<unsigned long long>(static_cast<const char*>(e->ExceptionRecord->ExceptionAddress) - reinterpret_cast<const char*>(mod)));
	} else {
		std::printf("       address is not inside any loaded module (unloaded DLL?)\n");
	}
	std::fflush(stdout);
	TerminateProcess(GetCurrentProcess(), 3);
	return EXCEPTION_EXECUTE_HANDLER;
}

// ------------------------------------------------------------------ clock

double g_secondsPerTick = 0;
double nowSec() {
	LARGE_INTEGER t;
	QueryPerformanceCounter(&t);
	return static_cast<double>(t.QuadPart) * g_secondsPerTick;
}

struct Pacer {
	double period, next;
	explicit Pacer(double hz) : period(1.0 / hz), next(nowSec()) {}
	void wait() {
		next += period;
		if (nowSec() > next + 0.02) next = nowSec(); // fell behind badly: do not burst
		while (nowSec() < next) YieldProcessor();
	}
};

// ------------------------------------------------------------------ fake vrserver

constexpr char kTrackerSerial[] = "FAKE-TRACKER-REF";
constexpr vr::PropertyContainerHandle_t kContainerBase = 0xD00000000ull;

struct FakeDeviceInfo {
	int32_t deviceClass;
	const char* serial;
};
const FakeDeviceInfo kFakeDevices[] = {
	{vr::TrackedDeviceClass_HMD, "FAKE-HMD"},
	{vr::TrackedDeviceClass_GenericTracker, kTrackerSerial},
	{vr::TrackedDeviceClass_Controller, "FAKE-CTRL"},
};
constexpr uint32_t kFakeDeviceCount = 3;

// What the calling thread's last TrackedDevicePoseUpdated delivered to "vrserver". The driver's
// detour calls the original on the submitting thread, so this pairs every submission with exactly
// what the host received for it, even with many threads submitting for the same id.
struct Capture {
	bool got = false;
	uint32_t id = 0;
	uint32_t size = 0;
	vr::DriverPose_t pose;
};
thread_local Capture t_capture;

class FakeHost : public vr::IVRServerDriverHost {
public:
	bool TrackedDeviceAdded(const char*, vr::ETrackedDeviceClass, vr::ITrackedDeviceServerDriver*) override { return false; }

	__declspec(noinline) void TrackedDevicePoseUpdated(uint32_t unWhichDevice, const vr::DriverPose_t& newPose, uint32_t unPoseStructSize) override {
		Capture& c = t_capture;
		c.got = true;
		c.id = unWhichDevice;
		c.size = unPoseStructSize;
		std::memcpy(&c.pose, &newPose, sizeof(vr::DriverPose_t));
		calls.fetch_add(1, std::memory_order_relaxed);
		if (unWhichDevice < vr::k_unMaxTrackedDeviceCount) {
			Slot& s = slots[unWhichDevice];
			while (s.lock.test_and_set(std::memory_order_acquire)) YieldProcessor();
			std::memcpy(&s.last, &newPose, sizeof(vr::DriverPose_t));
			++s.count;
			s.lock.clear(std::memory_order_release);
		}
	}

	void VsyncEvent(double) override {}
	void VendorSpecificEvent(uint32_t, vr::EVREventType, const vr::VREvent_Data_t&, double) override {}
	bool IsExiting() override { return false; }
	bool PollNextEvent(vr::VREvent_t*, uint32_t) override { return false; }
	void GetRawTrackedDevicePoses(float, vr::TrackedDevicePose_t* poses, uint32_t count) override {
		if (poses) std::memset(poses, 0, sizeof(vr::TrackedDevicePose_t) * count);
	}
	void RequestRestart(const char*, const char*, const char*, const char*) override {}
	uint32_t GetFrameTimings(vr::Compositor_FrameTiming*, uint32_t) override { return 0; }
	void SetDisplayEyeToHead(uint32_t, const vr::HmdMatrix34_t&, const vr::HmdMatrix34_t&) override {}
	void SetDisplayProjectionRaw(uint32_t, const vr::HmdRect2_t&, const vr::HmdRect2_t&) override {}
	void SetRecommendedRenderTargetSize(uint32_t, uint32_t, uint32_t) override {}

	// "what vrserver sees": last pose per device id
	bool lastPose(uint32_t id, vr::DriverPose_t& out, uint64_t* count = nullptr) {
		Slot& s = slots[id];
		while (s.lock.test_and_set(std::memory_order_acquire)) YieldProcessor();
		const bool have = s.count != 0;
		out = s.last;
		if (count) *count = s.count;
		s.lock.clear(std::memory_order_release);
		return have;
	}

	std::atomic<uint64_t> calls{0};

private:
	struct Slot {
		std::atomic_flag lock = ATOMIC_FLAG_INIT;
		uint64_t count = 0;
		vr::DriverPose_t last{};
	};
	Slot slots[vr::k_unMaxTrackedDeviceCount];
};

class FakeProperties : public vr::IVRProperties {
public:
	vr::ETrackedPropertyError ReadPropertyBatch(vr::PropertyContainerHandle_t container, vr::PropertyRead_t* batch, uint32_t count) override {
		readCalls.fetch_add(1, std::memory_order_relaxed);
		const FakeDeviceInfo* dev = nullptr;
		bool validContainer = false;
		if (container >= kContainerBase && container < kContainerBase + vr::k_unMaxTrackedDeviceCount) {
			validContainer = true;
			const uint32_t id = static_cast<uint32_t>(container - kContainerBase);
			if (id < kFakeDeviceCount) dev = &kFakeDevices[id];
		}
		vr::ETrackedPropertyError first = vr::TrackedProp_Success;
		for (uint32_t i = 0; i < count; ++i) {
			vr::PropertyRead_t& e = batch[i];
			e.unTag = vr::k_unInvalidPropertyTag;
			e.unRequiredBufferSize = 0;
			if (!validContainer) {
				e.eError = vr::TrackedProp_InvalidContainer;
			} else if (!dev) {
				e.eError = vr::TrackedProp_UnknownProperty; // container of a device that never activated
			} else if (e.prop == vr::Prop_DeviceClass_Int32) {
				e.unTag = vr::k_unInt32PropertyTag;
				e.unRequiredBufferSize = sizeof(int32_t);
				if (!e.pvBuffer || e.unBufferSize < sizeof(int32_t)) {
					e.eError = vr::TrackedProp_BufferTooSmall;
				} else {
					std::memcpy(e.pvBuffer, &dev->deviceClass, sizeof(int32_t));
					e.eError = vr::TrackedProp_Success;
				}
			} else if (e.prop == vr::Prop_SerialNumber_String) {
				const uint32_t needed = static_cast<uint32_t>(std::strlen(dev->serial)) + 1;
				e.unTag = vr::k_unStringPropertyTag;
				e.unRequiredBufferSize = needed;
				if (!e.pvBuffer || e.unBufferSize < needed) {
					e.eError = vr::TrackedProp_BufferTooSmall;
				} else {
					std::memcpy(e.pvBuffer, dev->serial, needed);
					e.eError = vr::TrackedProp_Success;
				}
			} else {
				e.eError = vr::TrackedProp_UnknownProperty;
			}
			if (first == vr::TrackedProp_Success) first = e.eError;
		}
		return first;
	}

	vr::ETrackedPropertyError WritePropertyBatch(vr::PropertyContainerHandle_t, vr::PropertyWrite_t* batch, uint32_t count) override {
		for (uint32_t i = 0; i < count; ++i) batch[i].eError = vr::TrackedProp_PermissionDenied;
		return vr::TrackedProp_PermissionDenied;
	}

	const char* GetPropErrorNameFromEnum(vr::ETrackedPropertyError) override { return "FakePropError"; }

	vr::PropertyContainerHandle_t TrackedDeviceToPropertyContainer(vr::TrackedDeviceIndex_t device) override {
		containerCalls.fetch_add(1, std::memory_order_relaxed);
		if (device >= vr::k_unMaxTrackedDeviceCount) return vr::k_ulInvalidPropertyContainer;
		return kContainerBase + device;
	}

	std::atomic<uint64_t> readCalls{0};
	std::atomic<uint64_t> containerCalls{0};
};

class FakeSettings : public vr::IVRSettings {
public:
	const char* GetSettingsErrorNameFromEnum(vr::EVRSettingsError) override { return "FakeSettingsError"; }
	void SetBool(const char*, const char*, bool, vr::EVRSettingsError* e) override { fail(e); }
	void SetInt32(const char*, const char*, int32_t, vr::EVRSettingsError* e) override { fail(e); }
	void SetFloat(const char*, const char*, float, vr::EVRSettingsError* e) override { fail(e); }
	void SetString(const char*, const char*, const char*, vr::EVRSettingsError* e) override { fail(e); }
	bool GetBool(const char*, const char*, vr::EVRSettingsError* e) override { fail(e); return false; }
	int32_t GetInt32(const char*, const char*, vr::EVRSettingsError* e) override { fail(e); return 0; }
	float GetFloat(const char*, const char*, vr::EVRSettingsError* e) override { fail(e); return 0; }
	void GetString(const char*, const char*, char* value, uint32_t len, vr::EVRSettingsError* e) override {
		if (value && len) value[0] = 0;
		fail(e);
	}
	void RemoveSection(const char*, vr::EVRSettingsError* e) override { fail(e); }
	void RemoveKeyInSection(const char*, const char*, vr::EVRSettingsError* e) override { fail(e); }
	std::atomic<uint64_t> calls{0};

private:
	void fail(vr::EVRSettingsError* e) {
		calls.fetch_add(1, std::memory_order_relaxed);
		if (e) *e = vr::VRSettingsError_UnsetSettingHasNoDefault;
	}
};

class FakeDriverLog : public vr::IVRDriverLog {
public:
	void Log(const char* message) override { std::printf("       [vrserver log] %s", message ? message : "(null)\n"); }
};

class FakeDriverManager : public vr::IVRDriverManager {
public:
	uint32_t GetDriverCount() const override { return 0; }
	uint32_t GetDriverName(vr::DriverId_t, char* value, uint32_t size) override {
		if (value && size) value[0] = 0;
		return 0;
	}
	vr::DriverHandle_t GetDriverHandle(const char*) override { return vr::k_ulInvalidDriverHandle; }
	bool IsEnabled(vr::DriverId_t) const override { return false; }
};

class FakeResources : public vr::IVRResources {
public:
	uint32_t LoadSharedResource(const char*, char*, uint32_t) override { return 0; }
	uint32_t GetResourceFullPath(const char*, const char*, char* path, uint32_t len) override {
		if (path && len) path[0] = 0;
		return 0;
	}
};

FakeHost g_host;
FakeProperties g_properties;
FakeSettings g_settings;
FakeDriverLog g_driverLog;
FakeDriverManager g_driverManager;
FakeResources g_resources;

class FakeContext : public vr::IVRDriverContext {
public:
	__declspec(noinline) void* GetGenericInterface(const char* version, vr::EVRInitError* error) override {
		void* result = nullptr;
		if (version) {
			{
				std::lock_guard lock(mutex_);
				requested_.insert(version);
			}
			// Only _006 is served: the driver must cope with _004/_005 being absent.
			if (std::strcmp(version, "IVRServerDriverHost_006") == 0) result = static_cast<vr::IVRServerDriverHost*>(&g_host);
			else if (std::strcmp(version, vr::IVRProperties_Version) == 0) result = static_cast<vr::IVRProperties*>(&g_properties);
			else if (std::strcmp(version, vr::IVRSettings_Version) == 0) result = static_cast<vr::IVRSettings*>(&g_settings);
			else if (std::strcmp(version, vr::IVRDriverLog_Version) == 0) result = static_cast<vr::IVRDriverLog*>(&g_driverLog);
			else if (std::strcmp(version, vr::IVRDriverManager_Version) == 0) result = static_cast<vr::IVRDriverManager*>(&g_driverManager);
			else if (std::strcmp(version, vr::IVRResources_Version) == 0) result = static_cast<vr::IVRResources*>(&g_resources);
		}
		if (error) *error = result ? vr::VRInitError_None : vr::VRInitError_Init_InterfaceNotFound;
		return result;
	}
	vr::DriverHandle_t GetDriverHandle() override { return 0x7700000001ull; }

	std::string requestedList() {
		std::lock_guard lock(mutex_);
		std::string out;
		for (const auto& s : requested_) out += (out.empty() ? "" : ", ") + s;
		return out;
	}

private:
	std::mutex mutex_;
	std::set<std::string> requested_;
};

FakeContext g_context;
// Laundered through a volatile pointer so the optimiser cannot devirtualise/inline the fake host
// into its callers: every submission must be a genuine virtual call like in a real driver.
vr::IVRDriverContext* volatile g_contextPtr = &g_context;

vr::IVRServerDriverHost* acquireHost() {
	vr::IVRDriverContext* context = g_contextPtr;
	vr::EVRInitError error = vr::VRInitError_None;
	return static_cast<vr::IVRServerDriverHost*>(context->GetGenericInterface(vr::IVRServerDriverHost_Version, &error));
}

// ------------------------------------------------------------------ rig simulation

std::atomic<double> g_moveStart{-1.0}; // QPC seconds at which the rig started moving; < 0 = at rest

double envelope(double s) { // smooth start: pose and velocity are continuous at s = 0
	if (s <= 0) return 0;
	if (s >= 0.5) return 1;
	const double x = std::sin(kPi * s);
	return x * x;
}

// Same 6-DOF trajectory as pose_math_tests.cpp, faded in. Identity while s <= 0.
Pose rigPose(double s) {
	const double w = envelope(s);
	Pose p;
	p.p = Vec3{0.10 * std::sin(2.0 * s), 0.05 * std::sin(3.0 * s), 0.08 * std::cos(1.5 * s)} * w;
	p.q = fromEuler({0.10 * std::sin(2.5 * s) * w, 0.20 * std::sin(1.0 * s) * w, 0.15 * std::cos(2.0 * s) * w});
	return p;
}

// World state of a point rigidly mounted on the rig at `mount`, by central differences.
Kinematics mounted(const Pose& mount, double s) {
	const double h = 1e-5;
	const Pose a = compose(rigPose(s - h), mount), b = compose(rigPose(s + h), mount);
	Kinematics k;
	k.pose = compose(rigPose(s), mount);
	k.vel = (b.p - a.p) * (1.0 / (2 * h));
	k.angVel = logRot(b.q * conj(a.q)) * (1.0 / (2 * h));
	k.time = s;
	return k;
}

// The DriverPose_t a driver with the given world-from-driver transform would submit:
// vecVelocity in the driver frame, vecAngularVelocity in the DEVICE frame.
vr::DriverPose_t toDriverPose(const Kinematics& k, const Pose& worldFromDriver) {
	vr::DriverPose_t pose;
	std::memset(&pose, 0, sizeof(pose));
	const Quat inv = conj(worldFromDriver.q);
	pose.poseTimeOffset = 0;
	pose.qWorldFromDriverRotation = fromQuat(worldFromDriver.q);
	fromVec3(worldFromDriver.p, pose.vecWorldFromDriverTranslation);
	pose.qDriverFromHeadRotation = {1, 0, 0, 0};
	fromVec3(rotate(inv, k.pose.p - worldFromDriver.p), pose.vecPosition);
	pose.qRotation = fromQuat(inv * k.pose.q);
	fromVec3(rotate(inv, k.vel), pose.vecVelocity);
	fromVec3(rotate(conj(k.pose.q), k.angVel), pose.vecAngularVelocity);
	pose.result = vr::TrackingResult_Running_OK;
	pose.poseIsValid = true;
	pose.deviceIsConnected = true;
	return pose;
}

struct Stats {
	uint64_t n = 0;           // poses submitted
	uint64_t notReceived = 0; // the fake host did not get a pose with the same id/size for a submission
	uint64_t modified = 0;    // host received something that is not bit-identical
	uint64_t badFields = 0;   // a modified pose changed fields the driver must not touch / non-finite
	uint64_t excluded = 0;    // modified poses not measured because this test's own threads were preempted
	uint64_t measured = 0;
	double maxPos = 0, sumPos = 0, maxRot = 0, sumRot = 0;         // compensated, vs. calibration-time pose
	double maxVel = 0, sumVel = 0, maxAngVel = 0, sumAngVel = 0;   // residual world velocities after compensation
	double rawMaxPos = 0, rawSumPos = 0, rawMaxRot = 0, rawSumRot = 0; // what it would be uncompensated
};

struct SimDevice {
	uint32_t id;
	Pose mount;           // on the rig
	Pose worldFromDriver; // of the device's (fake) driver
	Pose restWorld;       // world pose while the rig is at rest = calibration-time pose
	std::mutex mutex;
	Stats stats;
};

SimDevice g_devices[3];
std::atomic<bool> g_trackerTainted{false};
std::atomic<uint64_t> g_trackerModifiedTotal{0};

struct Submission {
	bool received;
	bool identical;
	vr::DriverPose_t out;
};

Submission submit(vr::IVRServerDriverHost* host, uint32_t id, const vr::DriverPose_t& pose, uint32_t size = sizeof(vr::DriverPose_t)) {
	Capture& c = t_capture;
	c.got = false;
	host->TrackedDevicePoseUpdated(id, pose, size); // virtual call into the (possibly patched) function
	Submission r;
	r.received = c.got && c.id == id && c.size == size;
	r.out = c.pose;
	r.identical = r.received && std::memcmp(&c.pose, &pose, sizeof(vr::DriverPose_t)) == 0;
	return r;
}

// A compensated pose may differ from the input only in the world-from-driver transform and the velocities.
bool onlyAllowedFieldsChanged(const vr::DriverPose_t& in, const vr::DriverPose_t& out) {
	vr::DriverPose_t c = out;
	c.qWorldFromDriverRotation = in.qWorldFromDriverRotation;
	std::memcpy(c.vecWorldFromDriverTranslation, in.vecWorldFromDriverTranslation, sizeof(c.vecWorldFromDriverTranslation));
	std::memcpy(c.vecVelocity, in.vecVelocity, sizeof(c.vecVelocity));
	std::memcpy(c.vecAngularVelocity, in.vecAngularVelocity, sizeof(c.vecAngularVelocity));
	return std::memcmp(&c, &in, sizeof(vr::DriverPose_t)) == 0;
}

bool sane(const vr::DriverPose_t& pose) {
	if (!isUsable(pose)) return false;
	const Quat q = toQuat(pose.qWorldFromDriverRotation);
	return std::fabs(dot(q, q) - 1.0) < 1e-6;
}

void feed(vr::IVRServerDriverHost* host, SimDevice& dev) {
	const bool taintedBefore = g_trackerTainted.load(std::memory_order_relaxed);
	const double now = nowSec();
	const double start = g_moveStart.load(std::memory_order_relaxed);
	const Kinematics truth = mounted(dev.mount, start < 0 ? -1.0 : now - start);
	const vr::DriverPose_t in = toDriverPose(truth, dev.worldFromDriver);
	const Submission r = submit(host, dev.id, in);
	const double elapsed = nowSec() - now;
	// The driver stamps the pose when the hook runs. If this thread lost the CPU between sampling
	// the trajectory and the hook, the sample is stale by the test's own doing.
	const bool preempted = elapsed > 0.0003;
	if (dev.id == 1) {
		g_trackerTainted.store(preempted, std::memory_order_relaxed);
		if (r.received && !r.identical) g_trackerModifiedTotal.fetch_add(1, std::memory_order_relaxed);
	}

	const double rawPos = length(truth.pose.p - dev.restWorld.p);
	const double rawRot = length(logRot(truth.pose.q * conj(dev.restWorld.q)));

	std::lock_guard lock(dev.mutex);
	Stats& s = dev.stats;
	++s.n;
	s.rawMaxPos = std::fmax(s.rawMaxPos, rawPos);
	s.rawSumPos += rawPos;
	s.rawMaxRot = std::fmax(s.rawMaxRot, rawRot);
	s.rawSumRot += rawRot;
	if (!r.received) {
		++s.notReceived;
		return;
	}
	if (r.identical) return;
	++s.modified;
	if (!onlyAllowedFieldsChanged(in, r.out) || !sane(r.out)) ++s.badFields;
	if (preempted || taintedBefore || g_trackerTainted.load(std::memory_order_relaxed)) {
		++s.excluded;
		return;
	}
	const Kinematics result = toKinematics(r.out, now);
	const double pos = length(result.pose.p - dev.restWorld.p);
	const double rot = length(logRot(result.pose.q * conj(dev.restWorld.q)));
	const double vel = length(result.vel), angVel = length(result.angVel);
	++s.measured;
	s.maxPos = std::fmax(s.maxPos, pos);
	s.sumPos += pos;
	s.maxRot = std::fmax(s.maxRot, rot);
	s.sumRot += rot;
	s.maxVel = std::fmax(s.maxVel, vel);
	s.sumVel += vel;
	s.maxAngVel = std::fmax(s.maxAngVel, angVel);
	s.sumAngVel += angVel;
}

void resetStats() {
	for (SimDevice& d : g_devices) {
		std::lock_guard lock(d.mutex);
		d.stats = Stats{};
	}
}

Stats snapshot(int index) {
	std::lock_guard lock(g_devices[index].mutex);
	return g_devices[index].stats;
}

std::atomic<bool> g_stopFeeders{false};
std::atomic<bool> g_feedTracker{true};

// "lighthouse driver" thread for the HMD: 1000 Hz
void hmdThread() {
	vr::IVRServerDriverHost* host = acquireHost();
	Pacer pacer(1000.0);
	while (!g_stopFeeders.load(std::memory_order_relaxed)) {
		pacer.wait();
		feed(host, g_devices[0]);
	}
}

// second "driver" thread: tracker at 500 Hz, controller at 250 Hz
void trackerThread() {
	vr::IVRServerDriverHost* host = acquireHost();
	Pacer pacer(500.0);
	for (uint64_t i = 0; !g_stopFeeders.load(std::memory_order_relaxed); ++i) {
		pacer.wait();
		// Controller first: the reference sample it is compensated with is then ~2 ms old, so the
		// engine's extrapolation to the pose timestamp is exercised for it as well.
		if ((i & 1) == 0) feed(host, g_devices[2]);
		if (g_feedTracker.load(std::memory_order_relaxed)) feed(host, g_devices[1]);
	}
}

// ------------------------------------------------------------------ hammer (robustness)

std::atomic<bool> g_stopHammer{false};
std::atomic<uint64_t> g_hammerCalls{0}, g_hammerModifiedOk{0}, g_hammerCorrupt{0}, g_hammerNotReceived{0};
std::atomic<uint32_t> g_hammerFirstCorruptId{0xFFFFFFFFu};

void hammerThread(int index) {
	vr::IVRServerDriverHost* host = acquireHost();
	uint64_t calls = 0, modifiedOk = 0, corrupt = 0, notReceived = 0;
	for (uint64_t iter = 0; !g_stopHammer.load(std::memory_order_relaxed); ++iter) {
		for (uint32_t n = 0; n < 66; ++n) {
			const uint32_t id = n < 64 ? n : (n == 64 ? 64u : 1000u); // includes ids beyond the device table
			const double u = 0.001 * static_cast<double>(iter % 1000) + 0.01 * index + 0.1 * n;
			Kinematics k;
			k.pose.p = {std::sin(u), 1.0 + 0.1 * std::cos(2 * u), 0.5 * std::sin(3 * u)};
			k.pose.q = fromEuler({0.2 * std::sin(u), 0.5 * std::cos(u), 0.1 * std::sin(2 * u)});
			k.vel = {0.1 * std::cos(u), -0.02 * std::sin(u), 0.15};
			k.angVel = {0.05, 0.1 * std::sin(u), -0.03};
			const Pose wfd{{0.1 * index, 0.2, -0.3 * (n % 5)}, fromEuler({0.01 * index, 0.3 * (n % 7), 0.02})};
			const vr::DriverPose_t in = toDriverPose(k, wfd);
			const Submission r = submit(host, id, in);
			++calls;
			if (!r.received) {
				++notReceived;
			} else if (!r.identical) {
				// Only the HMD (0) and, with controller compensation on, the controller (2) may be changed.
				if ((id == 0 || id == 2) && onlyAllowedFieldsChanged(in, r.out) && sane(r.out)) {
					++modifiedOk;
				} else {
					++corrupt;
					uint32_t expected = 0xFFFFFFFFu;
					g_hammerFirstCorruptId.compare_exchange_strong(expected, id);
				}
			}
		}
	}
	g_hammerCalls += calls;
	g_hammerModifiedOk += modifiedOk;
	g_hammerCorrupt += corrupt;
	g_hammerNotReceived += notReceived;
}

// ------------------------------------------------------------------ main-thread helpers

vr::IServerTrackedDeviceProvider* g_provider = nullptr;
bool g_runFrames = false;
Client g_client;

// Hook statistics observed while compensation is active (one sample per published status).
struct HookStats {
	bool collect = false;
	uint64_t lastCounter = 0;
	int samples = 0;
	double sumAvg = 0, maxAvg = 0, maxMax = 0, sumRate = 0, minRate = 1e30, maxRate = 0;
} g_hookStats;

void pollHookStats() {
	if (!g_hookStats.collect || !g_client.connected()) return;
	Status s;
	if (!g_client.status(s) || s.statusCounter == g_hookStats.lastCounter) return;
	const bool first = g_hookStats.lastCounter == 0;
	g_hookStats.lastCounter = s.statusCounter;
	if (first || !(s.flags & kStatusActive)) return; // first snapshot may cover an interval before collection began
	HookStats& h = g_hookStats;
	++h.samples;
	h.sumAvg += s.hookMicrosAvg;
	h.maxAvg = std::fmax(h.maxAvg, s.hookMicrosAvg);
	h.maxMax = std::fmax(h.maxMax, s.hookMicrosMax);
	h.sumRate += s.poseRateHz;
	h.minRate = std::fmin(h.minRate, s.poseRateHz);
	h.maxRate = std::fmax(h.maxRate, s.poseRateHz);
}

// vrserver's main loop: RunFrame at ~500 Hz while time passes.
void pump(double seconds) {
	const double end = nowSec() + seconds;
	do {
		if (g_runFrames && g_provider) g_provider->RunFrame();
		pollHookStats();
		Sleep(2);
	} while (nowSec() < end);
}

template <typename Pred>
bool waitFor(Pred pred, double timeout) {
	const double end = nowSec() + timeout;
	for (;;) {
		if (pred()) return true;
		if (nowSec() >= end) return false;
		pump(0.005);
	}
}

bool waitStatus(uint32_t set, uint32_t clear, double timeout, Status* out = nullptr) {
	Status s{};
	const bool ok = waitFor([&] { return g_client.status(s) && (s.flags & set) == set && (s.flags & clear) == 0; }, timeout);
	if (out) *out = s;
	return ok;
}

std::string statusMessage() {
	Status s{};
	if (!g_client.status(s)) return "(no status)";
	return std::string(s.message, strnlen(s.message, sizeof(s.message)));
}

double mm(double metres) { return metres * 1000.0; }
double deg(double rad) { return rad * kRadToDeg; }
double mean(double sum, uint64_t n) { return n ? sum / static_cast<double>(n) : 0.0; }

void printFile(const std::filesystem::path& path, const char* title) {
	std::ifstream in(path);
	if (!in) {
		info("%s: (not found)", title);
		return;
	}
	std::printf("------ %s ------\n", title);
	std::string line;
	int lines = 0;
	while (std::getline(in, line)) {
		if (++lines <= 120) std::printf("  %s\n", line.c_str());
	}
	if (lines > 120) std::printf("  ... (%d more lines)\n", lines - 120);
	std::printf("------\n");
}

void reportCompensated(const char* name, const Stats& s) {
	info("%s as received by the host (compensated): %llu poses, %llu measured, %llu excluded (test thread preempted)", name,
	     static_cast<unsigned long long>(s.n), static_cast<unsigned long long>(s.measured), static_cast<unsigned long long>(s.excluded));
	info("  position error vs calibration pose: max %.4f mm, mean %.4f mm", mm(s.maxPos), mm(mean(s.sumPos, s.measured)));
	info("  rotation error vs calibration pose: max %.5f deg, mean %.5f deg", deg(s.maxRot), deg(mean(s.sumRot, s.measured)));
	info("  residual world velocity: max %.5f m/s, mean %.5f m/s; angular: max %.5f rad/s, mean %.5f rad/s", s.maxVel,
	     mean(s.sumVel, s.measured), s.maxAngVel, mean(s.sumAngVel, s.measured));
	info("%s uncompensated (contrast): position max %.2f mm, mean %.2f mm; rotation max %.3f deg, mean %.3f deg", name,
	     mm(s.rawMaxPos), mm(mean(s.rawSumPos, s.n)), deg(s.rawMaxRot), deg(mean(s.rawSumRot, s.n)));
}

constexpr double kPosTolerance = 0.002;             // m
constexpr double kRotTolerance = 0.2 * kDegToRad;   // rad

void checkCompensated(const char* step, const char* name, const Stats& s) {
	check(s.n > 0 && s.notReceived == 0, "%s %s: every submitted pose reached the host (%llu submitted, %llu missing)", step, name,
	      static_cast<unsigned long long>(s.n), static_cast<unsigned long long>(s.notReceived));
	check(s.modified == s.n, "%s %s: every pose was compensated (%llu of %llu modified)", step, name,
	      static_cast<unsigned long long>(s.modified), static_cast<unsigned long long>(s.n));
	check(s.badFields == 0, "%s %s: only world-from-driver and velocities were rewritten, all finite (%llu violations)", step, name,
	      static_cast<unsigned long long>(s.badFields));
	check(s.measured > 0 && s.excluded * 20 <= s.n, "%s %s: enough clean samples (%llu measured, %llu excluded)", step, name,
	      static_cast<unsigned long long>(s.measured), static_cast<unsigned long long>(s.excluded));
	check(s.measured > 0 && s.maxPos < kPosTolerance, "%s %s: world position stays at the calibration pose: max error %.4f mm < %.1f mm", step,
	      name, mm(s.maxPos), mm(kPosTolerance));
	check(s.measured > 0 && s.maxRot < kRotTolerance, "%s %s: world rotation stays at the calibration pose: max error %.5f deg < %.2f deg", step,
	      name, deg(s.maxRot), deg(kRotTolerance));
	check(s.measured > 0 && mean(s.sumVel, s.measured) < 0.02 && mean(s.sumAngVel, s.measured) < 0.05,
	      "%s %s: rig motion removed from the reported velocities: mean residual %.5f m/s, %.5f rad/s", step, name,
	      mean(s.sumVel, s.measured), mean(s.sumAngVel, s.measured));
}

void checkUntouched(const char* what, const Stats& s) {
	check(s.n > 0 && s.notReceived == 0 && s.modified == 0, "%s poses arrive bit-identical (%llu submitted, %llu missing, %llu modified)", what,
	      static_cast<unsigned long long>(s.n), static_cast<unsigned long long>(s.notReceived),
	      static_cast<unsigned long long>(s.modified));
}

} // namespace

int main(int argc, char** argv) {
	setvbuf(stdout, nullptr, _IONBF, 0);
	SetUnhandledExceptionFilter(crashFilter);
	LARGE_INTEGER freq;
	QueryPerformanceFrequency(&freq);
	g_secondsPerTick = 1.0 / static_cast<double>(freq.QuadPart);

	const char* dllPath = argc > 1 ? argv[1] : OVRMC_DRIVER_DLL;
	std::printf("OVRMC host harness (fake vrserver)\n       driver: %s\n", dllPath);

	// The control channel uses fixed kernel object names: only one driver instance per session.
	HANDLE single = CreateMutexW(nullptr, FALSE, L"Local\\OVRMC_HostHarness_Single");
	if (!single || GetLastError() == ERROR_ALREADY_EXISTS) {
		std::printf("[FAIL] another ovrmc_host_harness instance is running\n");
		return 2;
	}
	if (HANDLE probe = OpenFileMappingW(FILE_MAP_READ, FALSE, kControlMappingName)) {
		CloseHandle(probe);
		std::printf("[FAIL] the control channel %ls already exists: a real driver (SteamVR) or another test is running\n", kControlMappingName);
		return 2;
	}

	// ---- 1. private config directory
	wchar_t tempBase[MAX_PATH];
	GetTempPathW(MAX_PATH, tempBase);
	const std::filesystem::path configDir = std::filesystem::path(tempBase) /
		(L"ovrmc_harness_" + std::to_wstring(GetCurrentProcessId()) + L"_" + std::to_wstring(GetTickCount64()));
	std::error_code ec;
	std::filesystem::create_directories(configDir, ec);
	{
		std::ofstream ini(configDir / L"OpenVR-MotionCompensation.ini");
		ini << "[startup]\naudio_feedback = 0\n\n[translation_filter]\nstrength = 0\n\n[rotation_filter]\nstrength = 0\n\n"
		    << "[tracker]\ntype = physical\nserial = " << kTrackerSerial << "\n";
	}
	SetEnvironmentVariableW(L"OVRMC_CONFIG_DIR", configDir.c_str());
	info("config dir: %ls", configDir.c_str());

	// ---- simulated devices: rigidly mounted on the rig at different places, different driver frames
	g_devices[0].id = 0;
	g_devices[0].mount = {{-0.1, 0.6, -0.3}, fromEuler({-0.1, 0.2, 0.05})};
	g_devices[0].worldFromDriver = {{-0.5, 0.1, 0.4}, fromEuler({0.02, -1.1, 0.01})};
	g_devices[1].id = 1;
	g_devices[1].mount = {{0.3, -0.4, 0.2}, fromEuler({0.3, 1.0, -0.2})};
	g_devices[1].worldFromDriver = {{1.0, 0.2, -2.0}, fromEuler({0.0, 0.7, 0.0})};
	g_devices[2].id = 2;
	g_devices[2].mount = {{0.25, 0.35, -0.45}, fromEuler({0.4, -0.6, 0.3})};
	g_devices[2].worldFromDriver = {{0.3, -0.2, 0.9}, fromEuler({-0.03, 2.0, 0.04})};
	for (SimDevice& d : g_devices) d.restWorld = compose(rigPose(-1.0), d.mount);

	// ---- 3. load the driver like vrserver does
	HMODULE dll = LoadLibraryA(dllPath);
	check(dll != nullptr, "driver DLL loads (error %lu)", dll ? 0ul : GetLastError());
	if (!dll) return 1;
	using FactoryFn = void* (*)(const char*, int*);
	const FactoryFn factory = reinterpret_cast<FactoryFn>(reinterpret_cast<void*>(GetProcAddress(dll, "HmdDriverFactory")));
	check(factory != nullptr, "HmdDriverFactory is exported");
	if (!factory) return 1;
	int returnCode = 0;
	const void* bogus = factory("IBogusInterface_001", &returnCode);
	check(bogus == nullptr && returnCode == vr::VRInitError_Init_InterfaceNotFound,
	      "HmdDriverFactory rejects an unknown interface (return code %d)", returnCode);
	returnCode = 0;
	g_provider = static_cast<vr::IServerTrackedDeviceProvider*>(factory(vr::IServerTrackedDeviceProvider_Version, &returnCode));
	check(g_provider != nullptr, "HmdDriverFactory(%s) returns the provider", vr::IServerTrackedDeviceProvider_Version);
	if (!g_provider) return 1;
	const char* const* versions = g_provider->GetInterfaceVersions();
	check(versions && versions[0], "GetInterfaceVersions returns a list");

	const vr::EVRInitError initError = g_provider->Init(g_contextPtr);
	check(initError == vr::VRInitError_None, "Init(fake context) returns VRInitError_None (%d)", static_cast<int>(initError));
	info("interfaces the driver requested: %s", g_context.requestedList().c_str());
	g_runFrames = true;

	// ---- 4. start the "drivers"
	vr::IVRServerDriverHost* host = acquireHost();
	check(host != nullptr, "IVRServerDriverHost_006 obtained through the driver context");
	std::thread hmd(hmdThread), tracker(trackerThread);

	// ---- a. before activation
	pump(0.2);
	resetStats();
	pump(0.5);
	checkUntouched("a. before activation: HMD", snapshot(0));
	checkUntouched("a. before activation: tracker", snapshot(1));
	checkUntouched("a. before activation: controller", snapshot(2));
	{
		vr::DriverPose_t last;
		uint64_t count = 0;
		const bool have = g_host.lastPose(0, last, &count);
		check(have && count > 300, "a. fake host has recorded HMD poses (%llu so far)", static_cast<unsigned long long>(count));
	}

	// ---- b. client + status
	std::string error;
	const bool connected = waitFor([&] { return g_client.connect(&error); }, 3.0);
	check(connected, "b. client connects to the control channel%s%s", connected ? "" : ": ", connected ? "" : error.c_str());
	Status st{};
	const uint32_t wantFlags = kStatusEnabled | kStatusHooked | kStatusHmdSeen | kStatusTrackerConnected;
	const bool flagsOk = waitStatus(wantFlags, 0, 5.0, &st);
	check(flagsOk, "b. status shows Enabled|Hooked|HmdSeen|TrackerConnected (flags 0x%X)", st.flags);
	check((st.flags & (kStatusActive | kStatusCalibrated)) == 0, "b. not active / not calibrated yet (flags 0x%X)", st.flags);
	check(st.trackerType == static_cast<uint32_t>(TrackerType::Physical) && st.translationStrength == 0 && st.rotationStrength == 0,
	      "b. ini from OVRMC_CONFIG_DIR was applied (type %u, filter strengths %.2f / %.2f)", st.trackerType, st.translationStrength,
	      st.rotationStrength);
	{
		const bool devicesOk = waitFor([&] {
			if (!g_client.status(st)) return false;
			return st.devices[0].present && st.devices[1].present && st.devices[2].present &&
			       st.devices[1].role == static_cast<uint8_t>(DeviceRole::Reference);
		}, 3.0);
		int present = 0;
		for (const DeviceStatus& d : st.devices) present += d.present ? 1 : 0;
		check(devicesOk && present == 3, "b. status lists exactly 3 devices (%d)", present);
		const struct { int32_t cls; const char* serial; DeviceRole role; const char* roleName; } expect[3] = {
			{vr::TrackedDeviceClass_HMD, "FAKE-HMD", DeviceRole::Compensated, "Compensated"},
			{vr::TrackedDeviceClass_GenericTracker, kTrackerSerial, DeviceRole::Reference, "Reference"},
			{vr::TrackedDeviceClass_Controller, "FAKE-CTRL", DeviceRole::None, "None"},
		};
		for (int i = 0; i < 3; ++i) {
			const DeviceStatus& d = st.devices[i];
			check(d.present && d.deviceClass == expect[i].cls && std::strncmp(d.serial, expect[i].serial, sizeof(d.serial)) == 0 &&
			      d.role == static_cast<uint8_t>(expect[i].role),
			      "b. device %d: class %d, serial \"%.59s\", role %d (expected class %d, \"%s\", %s)", i, d.deviceClass, d.serial, d.role,
			      expect[i].cls, expect[i].serial, expect[i].roleName);
		}
	}
	info("status message: \"%s\"", statusMessage().c_str());

	// ---- c. calibrate at rest, activate
	check(g_client.sendAction(Action::Calibrate), "c. calibrate command sent");
	bool ok = waitStatus(kStatusCalibrated, 0, 2.0, &st);
	check(ok, "c. status shows Calibrated (flags 0x%X, \"%s\")", st.flags, st.message);
	check(g_client.setActive(true), "c. setActive(true) sent");
	ok = waitStatus(kStatusCalibrated | kStatusActive, 0, 2.0, &st);
	check(ok, "c. status shows Calibrated|Active (flags 0x%X, \"%s\")", st.flags, st.message);
	resetStats();
	pump(0.3);
	{
		const Stats s = snapshot(0);
		check(s.n > 0 && s.notReceived == 0 && s.badFields == 0 && s.maxPos < 1e-6 && s.maxRot < 1e-6,
		      "c. rig at rest, active: HMD world pose unchanged (max %.3g m, %.3g rad over %llu poses, %llu rewritten)", s.maxPos, s.maxRot,
		      static_cast<unsigned long long>(s.n), static_cast<unsigned long long>(s.modified));
	}

	// ---- d. move the rig (0.5 s fade-in + 2 s)
	resetStats();
	g_hookStats = HookStats{};
	g_hookStats.collect = true;
	g_moveStart.store(nowSec());
	pump(2.5);
	g_hookStats.collect = false;
	{
		const Stats h = snapshot(0), t = snapshot(1), c = snapshot(2);
		reportCompensated("d. HMD", h);
		checkCompensated("d. moving rig:", "HMD", h);
		check(h.rawMaxPos > 0.05 && h.rawMaxRot > 5 * kDegToRad, "d. the rig really moved the HMD (uncompensated max %.1f mm, %.2f deg)",
		      mm(h.rawMaxPos), deg(h.rawMaxRot));
		checkUntouched("d. moving rig: reference tracker", t);
		checkUntouched("d. moving rig: controller (not compensated)", c);
		vr::DriverPose_t last;
		if (g_host.lastPose(0, last)) {
			const Kinematics k = toKinematics(last, 0);
			info("last HMD pose held by the fake host: world position (%.5f, %.5f, %.5f), calibration (%.5f, %.5f, %.5f)", k.pose.p.x,
			     k.pose.p.y, k.pose.p.z, g_devices[0].restWorld.p.x, g_devices[0].restWorld.p.y, g_devices[0].restWorld.p.z);
		}
	}

	// ---- h. hook statistics while active
	{
		const HookStats& h = g_hookStats;
		info("h. hook statistics while active (%d status snapshots of ~50 ms):", h.samples);
		info("   hookMicrosAvg: mean %.3f us, worst snapshot %.3f us; hookMicrosMax: worst %.2f us", h.samples ? h.sumAvg / h.samples : 0.0,
		     h.maxAvg, h.maxMax);
		info("   poseRateHz: mean %.0f, min %.0f, max %.0f (compensated devices only: HMD at 1000 Hz)", h.samples ? h.sumRate / h.samples : 0.0,
		     h.samples ? h.minRate : 0.0, h.maxRate);
		const double rate = h.samples ? h.sumRate / h.samples : 0.0;
		check(h.samples >= 20 && rate > 850 && rate < 1150 && h.maxAvg > 0 && h.maxAvg < 100,
		      "h. status reports plausible hook statistics (rate %.0f Hz, avg %.3f us)", rate, h.samples ? h.sumAvg / h.samples : 0.0);
	}

	// ---- e. controller compensation
	check(g_client.setValue("startup.compensate_controllers", "1"), "e. set startup.compensate_controllers=1 sent");
	{
		const bool roleOk = waitFor([&] {
			return g_client.status(st) && st.devices[2].role == static_cast<uint8_t>(DeviceRole::Compensated) && (st.flags & kStatusControllers);
		}, 2.0);
		check(roleOk, "e. controller role becomes Compensated (role %d, flags 0x%X, \"%s\")", st.devices[2].role, st.flags, st.message);
		check(st.devices[1].role == static_cast<uint8_t>(DeviceRole::Reference) && st.devices[0].role == static_cast<uint8_t>(DeviceRole::Compensated),
		      "e. tracker stays Reference, HMD stays Compensated");
		check((st.flags & (kStatusActive | kStatusCalibrated)) == (kStatusActive | kStatusCalibrated), "e. still Calibrated|Active (flags 0x%X)", st.flags);
	}
	resetStats();
	pump(1.0);
	{
		const Stats h = snapshot(0), t = snapshot(1), c = snapshot(2);
		reportCompensated("e. controller", c);
		checkCompensated("e.", "controller", c);
		checkCompensated("e.", "HMD", h);
		checkUntouched("e. reference tracker", t);
	}

	// ---- robustness: malformed poses while active (submitted from this thread)
	{
		const auto current = [&] {
			const double start = g_moveStart.load();
			return toDriverPose(mounted(g_devices[0].mount, nowSec() - start), g_devices[0].worldFromDriver);
		};
		vr::DriverPose_t p = current();
		Submission r = submit(host, 0, p);
		check(r.received && !r.identical, "x. sanity: a good HMD pose from the main thread is compensated");

		p = current();
		p.vecPosition[1] = std::nan("");
		r = submit(host, 0, p);
		check(r.identical, "x. HMD pose with NaN position passes through unmodified");
		p = current();
		p.qRotation.x = std::nan("");
		r = submit(host, 0, p);
		check(r.identical, "x. HMD pose with NaN rotation passes through unmodified");
		p = current();
		p.vecVelocity[2] = HUGE_VAL;
		r = submit(host, 0, p);
		check(r.identical, "x. HMD pose with infinite velocity passes through unmodified");
		p = current();
		p.vecWorldFromDriverTranslation[0] = std::nan("");
		r = submit(host, 0, p);
		check(r.identical, "x. HMD pose with NaN world-from-driver passes through unmodified");
		p = current();
		p.poseIsValid = false;
		r = submit(host, 0, p);
		check(r.identical, "x. HMD pose with poseIsValid=false passes through unmodified");
		p = current();
		p.deviceIsConnected = false;
		r = submit(host, 0, p);
		check(r.identical, "x. HMD pose with deviceIsConnected=false passes through unmodified");

		for (const uint32_t size : {static_cast<uint32_t>(sizeof(vr::DriverPose_t) - 8), static_cast<uint32_t>(sizeof(vr::DriverPose_t) + 8), 0u}) {
			p = current();
			r = submit(host, 0, p, size);
			check(r.identical, "x. HMD pose with unPoseStructSize=%u (sizeof is %u) passes through unmodified, size preserved", size,
			      static_cast<unsigned>(sizeof(vr::DriverPose_t)));
		}
		for (const uint32_t id : {63u, 64u, 1000u, 0xFFFFFFFFu}) {
			p = current();
			r = submit(host, id, p);
			check(r.identical, "x. pose for device id %u passes through unmodified", id);
		}
		// A NaN reference sample must not poison the engine, a zero quaternion must not produce garbage.
		p = toDriverPose(mounted(g_devices[1].mount, nowSec() - g_moveStart.load()), g_devices[1].worldFromDriver);
		p.vecPosition[0] = std::nan("");
		r = submit(host, 1, p);
		check(r.identical, "x. tracker pose with NaN position passes through unmodified");
		p = current();
		p.qRotation = {0, 0, 0, 0};
		r = submit(host, 0, p);
		check(r.received && r.identical, "x. HMD pose with an all-zero rotation quaternion passes through unmodified (%s)",
		      r.identical ? "passed through" : "compensated");

		resetStats();
		pump(0.5);
		const Stats h = snapshot(0);
		check(h.measured > 0 && h.modified == h.n && h.maxPos < kPosTolerance && h.maxRot < kRotTolerance,
		      "x. compensation still accurate after the malformed poses (max %.4f mm, %.5f deg)", mm(h.maxPos), deg(h.maxRot));
	}

	// ---- f. deactivate
	check(g_client.setActive(false), "f. setActive(false) sent");
	ok = waitStatus(kStatusCalibrated, kStatusActive, 2.0, &st);
	check(ok, "f. status drops Active, stays Calibrated (flags 0x%X, \"%s\")", st.flags, st.message);
	resetStats();
	pump(0.5);
	checkUntouched("f. deactivated: HMD", snapshot(0));
	checkUntouched("f. deactivated: controller", snapshot(2));
	checkUntouched("f. deactivated: tracker", snapshot(1));

	// ---- g. watchdog
	check(g_client.setValue("tracker.connection_timeout", "0.5"), "g. set tracker.connection_timeout=0.5 sent");
	pump(0.15);
	info("status message: \"%s\"", statusMessage().c_str());
	check(g_client.setActive(true), "g. setActive(true) sent");
	ok = waitStatus(kStatusActive, 0, 2.0, &st);
	check(ok, "g. active again (flags 0x%X, \"%s\")", st.flags, st.message);
	{
		g_feedTracker.store(false);
		const double stopped = nowSec();
		const bool dropped = waitStatus(0, kStatusActive, 3.0, &st);
		const double took = nowSec() - stopped;
		check(dropped && took > 0.4 && took < 1.2, "g. watchdog: Active dropped %.3f s after the tracker stopped (timeout 0.5 s)", took);
		info("status message: \"%s\"", statusMessage().c_str());
		ok = waitStatus(0, kStatusTrackerConnected, 1.0, &st);
		check(ok, "g. status drops TrackerConnected (flags 0x%X)", st.flags);
		resetStats();
		pump(0.2);
		checkUntouched("g. after watchdog: HMD", snapshot(0));
		g_feedTracker.store(true);
		ok = waitStatus(kStatusTrackerConnected, 0, 2.0, &st);
		check(ok, "g. TrackerConnected returns when the tracker resumes (flags 0x%X)", st.flags);
	}

	// ---- 6. hammer: 8 threads, ids 0..63 (+64, 1000), while toggling activation
	{
		uint64_t counterBefore = 0;
		if (g_client.status(st)) counterBefore = st.statusCounter;
		const uint64_t trackerModifiedBefore = g_trackerModifiedTotal.load();
		std::vector<std::thread> threads;
		for (int i = 0; i < 8; ++i) threads.emplace_back(hammerThread, i);
		const double end = nowSec() + 2.0;
		int toggles = 0, activeSeen = 0, sendFailures = 0;
		bool want = true;
		while (nowSec() < end) {
			if (!g_client.setActive(want)) ++sendFailures;
			++toggles;
			pump(0.1);
			if (g_client.status(st) && (st.flags & kStatusActive)) ++activeSeen;
			want = !want;
		}
		g_stopHammer.store(true);
		for (auto& t : threads) t.join();
		pump(0.3);
		info("hammer: %llu submissions from 8 threads in 2 s (%.2f M/s), %llu validly compensated, %d toggles sent (%d send failures), Active seen %d times",
		     static_cast<unsigned long long>(g_hammerCalls.load()), static_cast<double>(g_hammerCalls.load()) / 2e6,
		     static_cast<unsigned long long>(g_hammerModifiedOk.load()), toggles, sendFailures, activeSeen);
		check(g_hammerCalls.load() > 10000 && g_hammerNotReceived.load() == 0, "6. hammer: every submission reached the host (%llu missing)",
		      static_cast<unsigned long long>(g_hammerNotReceived.load()));
		check(g_hammerCorrupt.load() == 0, "6. hammer: no corrupted pose, non-compensated ids bit-identical (%llu violations, first id %u)",
		      static_cast<unsigned long long>(g_hammerCorrupt.load()), g_hammerFirstCorruptId.load());
		check(g_hammerModifiedOk.load() > 0, "6. hammer: compensation was live during the run (%llu poses compensated)",
		      static_cast<unsigned long long>(g_hammerModifiedOk.load()));
		check(g_trackerModifiedTotal.load() == trackerModifiedBefore, "6. hammer: simulated tracker feed still unmodified");
		const bool alive = g_client.status(st) && st.statusCounter > counterBefore + 20;
		check(alive, "6. hammer: driver service still publishing status (%llu publishes during the run)",
		      static_cast<unsigned long long>(st.statusCounter - counterBefore));
		Status devicesNow{};
		g_client.status(devicesNow);
		int present = 0;
		for (const DeviceStatus& d : devicesNow.devices) present += d.present ? 1 : 0;
		check(present == 3, "6. hammer: ids never registered with vrserver did not become devices (%d present)", present);
		info("fake IVRProperties: %llu TrackedDeviceToPropertyContainer calls, %llu ReadPropertyBatch calls so far",
		     static_cast<unsigned long long>(g_properties.containerCalls.load()), static_cast<unsigned long long>(g_properties.readCalls.load()));
	}
	check(g_trackerModifiedTotal.load() == 0, "tracker poses were never modified during the whole run (%llu modified)",
	      static_cast<unsigned long long>(g_trackerModifiedTotal.load()));

	// ---- i. Cleanup while active and while the "drivers" keep submitting
	g_client.setActive(true);
	const bool activeBeforeCleanup = waitStatus(kStatusActive, 0, 2.0, &st);
	info("i. active before Cleanup: %s (flags 0x%X, \"%s\")", activeBeforeCleanup ? "yes" : "NO", st.flags, st.message);
	g_runFrames = false;
	const double cleanupStart = nowSec();
	g_provider->Cleanup();
	info("i. Cleanup() returned after %.1f ms (pose threads still submitting)", (nowSec() - cleanupStart) * 1000.0);
	resetStats();
	pump(0.5);
	checkUntouched("i. after Cleanup (hooks removed): HMD", snapshot(0));
	checkUntouched("i. after Cleanup (hooks removed): tracker", snapshot(1));
	checkUntouched("i. after Cleanup (hooks removed): controller", snapshot(2));
	{
		g_client.driverAlive(300);
		pump(0.6);
		info("i. client.driverAlive() after Cleanup: %s", g_client.driverAlive(300) ? "true" : "false");
	}
	g_client.disconnect();

	g_stopFeeders.store(true);
	hmd.join();
	tracker.join();

	printFile(configDir / L"driver.log", "driver.log");

	const std::string dllName = std::filesystem::path(dllPath).filename().string();
	const BOOL freed = FreeLibrary(dll);
	check(freed && GetModuleHandleA(dllName.c_str()) == nullptr, "i. FreeLibrary succeeded and the driver DLL is unloaded");
	{
		// The patched functions must have been restored: these calls would jump into unmapped memory otherwise.
		vr::IVRServerDriverHost* hostAfter = acquireHost();
		const vr::DriverPose_t p = toDriverPose(mounted(g_devices[0].mount, 1.0), g_devices[0].worldFromDriver);
		const Submission r = submit(hostAfter, 0, p);
		check(hostAfter == host && r.identical, "i. host interface still works and is unmodified after the DLL is gone");
	}

	SetEnvironmentVariableW(L"OVRMC_CONFIG_DIR", nullptr);
	std::filesystem::remove_all(configDir, ec);
	check(!std::filesystem::exists(configDir), "temp config dir removed%s%s", ec ? ": " : "", ec ? ec.message().c_str() : "");
	CloseHandle(single);

	std::printf("\n%d assertion(s) passed, %d failed\n", g_passes, g_failures);
	std::printf(g_failures ? "RESULT: FAILED\n" : "RESULT: all host harness checks passed\n");
	return g_failures ? 1 : 0;
}
