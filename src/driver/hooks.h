// Interception of IVRServerDriverHost::TrackedDevicePoseUpdated for every driver in vrserver.
#pragma once
#include <openvr_driver.h>

namespace ovrmc {

// Called for every pose any driver submits. Return true to forward `out` instead of `in`.
// Runs on arbitrary driver threads at several kHz: must be fast and must not block.
using PoseHandler = bool (*)(uint32_t deviceId, const vr::DriverPose_t& in, vr::DriverPose_t& out);

// Installs the hooks. `context` is this driver's IVRDriverContext. Returns false if nothing
// could be hooked (the driver then stays passive). Safe to call once.
bool installHooks(vr::IVRDriverContext* context, PoseHandler handler);
// Disables all hooks and waits (bounded) for in-flight detour calls to leave.
// Returns false if a detour call was still in flight (the caller must then keep its handler state alive).
bool removeHooks();
// Number of distinct TrackedDevicePoseUpdated implementations currently hooked.
int hookedHostCount();

} // namespace ovrmc
