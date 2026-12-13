// Shared-memory contract between the driver (server) and clients (CLI, panel, 3rd-party tools).
// Plain C layout, fixed-width types only. Bump kProtocolVersion on any layout change.
//
//   File mapping : "Local\\OVRMC_Control_v1"   (created by the driver, sizeof(ControlBlock))
//   Named mutex  : "Local\\OVRMC_Control_Mutex" (clients hold it while enqueueing a command)
//
// Commands: single consumer (driver), multiple producers (clients, serialised by the mutex).
//   A client writes commands[writeIndex % kCommandSlots] and then increments writeIndex
//   (InterlockedIncrement). The driver consumes while readIndex != writeIndex.
// Status: seqlock. The driver increments statusSeq (odd = write in progress), writes, increments
//   again. Readers copy and retry until they see the same even value before and after.
#pragma once
#include <cstdint>

namespace ovrmc {

constexpr wchar_t kControlMappingName[] = L"Local\\OVRMC_Control_v1";
constexpr wchar_t kControlMutexName[] = L"Local\\OVRMC_Control_Mutex";
constexpr uint32_t kProtocolMagic = 0x434D564F; // 'OVMC'
constexpr uint32_t kProtocolVersion = 1;
constexpr uint32_t kCommandSlots = 64;
constexpr uint32_t kMaxDevices = 64;

enum class TrackerType : uint32_t { Physical = 0, Yaw = 1, Srs = 2, FlyPt = 3, RotoVr = 4 };

// User actions. Triggered by keyboard shortcut or by a client command.
enum class Action : uint32_t {
	None = 0,
	ToggleActive,          // activate / deactivate compensation (calibrates first if needed)
	Calibrate,             // (re)set the reference pose
	LockReferencePose,     // save current reference pose and reuse it on later calibrations
	ReleaseReferencePose,
	TranslationFilterInc, TranslationFilterDec,
	RotationFilterInc, RotationFilterDec,
	ToggleStabilizer, StabilizerInc, StabilizerDec,
	OffsetForward, OffsetBack, OffsetUp, OffsetDown, OffsetRight, OffsetLeft,
	RotateRight, RotateLeft,
	TogglePoseModifier,
	ToggleControllers,     // toggle compensation of controllers/other devices
	SaveConfig, ReloadConfig,
	ToggleVerboseLogging,
	ToggleRecording,
	LogTrackerPose,
	Count
};

enum class CommandType : uint32_t {
	None = 0,
	Action = 1,     // action = Action id, flags bit0 = fast modifier
	SetValue = 2,   // text = "section.key=value" using the ini key names, e.g. "translation_filter.strength=0.7"
	SetActive = 3,  // value != 0 -> activate, 0 -> deactivate (explicit, unlike the toggle)
};

struct Command {
	uint32_t type;      // CommandType
	uint32_t action;    // Action
	uint32_t flags;
	uint32_t reserved;
	double value;
	char text[104];     // NUL-terminated
};

enum StatusFlags : uint32_t {
	kStatusEnabled = 1u << 0,           // master switch on
	kStatusHooked = 1u << 1,            // pose hook installed
	kStatusActive = 1u << 2,            // compensation currently applied
	kStatusCalibrated = 1u << 3,
	kStatusReferenceLocked = 1u << 4,
	kStatusTrackerConnected = 1u << 5,  // reference data arriving
	kStatusHmdSeen = 1u << 6,
	kStatusStabilizer = 1u << 7,
	kStatusModifier = 1u << 8,
	kStatusRecording = 1u << 9,
	kStatusControllers = 1u << 10,
	kStatusAutoActivatePending = 1u << 11,
};

enum class DeviceRole : uint8_t { None = 0, Reference = 1, Compensated = 2 };

struct DeviceStatus {
	uint8_t present;    // 1 if this OpenVR id has been seen
	uint8_t deviceClass;// vr::ETrackedDeviceClass
	uint8_t role;       // DeviceRole
	uint8_t reserved;
	char serial[60];    // NUL-terminated
};

struct PoseStatus { // position in metres, quaternion w,x,y,z
	double p[3];
	double q[4];
};

struct Status {
	uint32_t flags;             // StatusFlags
	uint32_t trackerType;       // TrackerType
	double translationStrength;
	double rotationStrength;
	double stabilizerStrength;
	double offsetForward, offsetDown, offsetRight, offsetYaw; // cm / degrees
	PoseStatus reference;       // reference (COR) pose, tracking-universe space
	PoseStatus tracker;         // current filtered reference tracker pose
	PoseStatus delta;           // correction applied to compensated devices
	double poseRateHz;          // compensated pose updates per second
	double hookMicrosAvg;       // average time spent in the pose hook per call
	double hookMicrosMax;       // worst case over the last status interval
	uint64_t uptimeMs;
	uint64_t statusCounter;     // increments on every publish; lets clients detect a dead driver
	char message[128];          // last user-visible event text
	DeviceStatus devices[kMaxDevices];
};

struct ControlBlock {
	uint32_t magic;
	uint32_t version;
	uint32_t size;                // sizeof(ControlBlock)
	uint32_t driverPid;
	volatile long writeIndex;     // clients
	volatile long readIndex;      // driver
	volatile long statusSeq;      // seqlock
	uint32_t reserved;
	Command commands[kCommandSlots];
	Status status;
};

const char* actionName(Action a);            // ini key name, e.g. "activate"; nullptr for None/Count
Action actionFromName(const char* name);     // Action::None if unknown

} // namespace ovrmc
