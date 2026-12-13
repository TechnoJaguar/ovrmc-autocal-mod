// Small display helpers shared by ovrmc-ctl and the control panel. Header-only.
#pragma once
#include "../shared/protocol.h"

namespace ovrmc {

// Ini value names of tracker.type, indexed by TrackerType.
inline const char* trackerTypeName(uint32_t type) {
	switch (static_cast<TrackerType>(type)) {
	case TrackerType::Physical: return "physical";
	case TrackerType::Yaw: return "yaw";
	case TrackerType::Srs: return "srs";
	case TrackerType::FlyPt: return "flypt";
	case TrackerType::RotoVr: return "rotovr";
	}
	return "unknown";
}

// vr::ETrackedDeviceClass
inline const char* deviceClassName(uint8_t deviceClass) {
	switch (deviceClass) {
	case 0: return "invalid";
	case 1: return "hmd";
	case 2: return "controller";
	case 3: return "tracker";
	case 4: return "base station";
	case 5: return "display redirect";
	}
	return "unknown";
}

inline const char* deviceRoleName(uint8_t role) {
	switch (static_cast<DeviceRole>(role)) {
	case DeviceRole::None: return "-";
	case DeviceRole::Reference: return "reference";
	case DeviceRole::Compensated: return "compensated";
	}
	return "?";
}

struct StatusFlagName { uint32_t bit; const char* name; };
inline constexpr StatusFlagName kStatusFlagNames[] = {
	{kStatusEnabled, "enabled"},
	{kStatusHooked, "hooked"},
	{kStatusActive, "active"},
	{kStatusCalibrated, "calibrated"},
	{kStatusReferenceLocked, "reference_locked"},
	{kStatusTrackerConnected, "tracker_connected"},
	{kStatusHmdSeen, "hmd_seen"},
	{kStatusStabilizer, "stabilizer"},
	{kStatusModifier, "pose_modifier"},
	{kStatusRecording, "recording"},
	{kStatusControllers, "compensate_controllers"},
	{kStatusAutoActivatePending, "auto_activate_pending"},
	{kStatusWizardCompleted, "wizard_completed"},
	{kStatusMarkerDevice, "marker_device"},
	{kStatusMarkerShown, "marker_shown"},
};

} // namespace ovrmc
