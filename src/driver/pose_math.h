// Conversions between vr::DriverPose_t and the engine's world-frame types, and the
// application of a correction to a driver pose. Pure functions, unit tested.
//
// DriverPose_t conventions relied upon (verified against the stock lighthouse driver by the
// openhouse project): vecPosition/vecVelocity are in the driver frame; qRotation maps device ->
// driver; vecAngularVelocity is expressed in the DEVICE frame; poseTimeOffset is
// (sample time - now).
#pragma once
#include <openvr_driver.h>
#include "../core/compensator.h"

namespace ovrmc {

inline Vec3 toVec3(const double v[3]) { return {v[0], v[1], v[2]}; }
inline Quat toQuat(const vr::HmdQuaternion_t& q) { return {q.w, q.x, q.y, q.z}; }
inline void fromVec3(const Vec3& v, double out[3]) { out[0] = v.x; out[1] = v.y; out[2] = v.z; }
inline vr::HmdQuaternion_t fromQuat(const Quat& q) { return {q.w, q.x, q.y, q.z}; }

// World-frame state of the tracked point described by `pose`. `now` in seconds.
inline Kinematics toKinematics(const vr::DriverPose_t& pose, double now) {
	const Quat wfd = normalize(toQuat(pose.qWorldFromDriverRotation));
	Kinematics k;
	k.pose.p = toVec3(pose.vecWorldFromDriverTranslation) + rotate(wfd, toVec3(pose.vecPosition));
	k.pose.q = normalize(wfd * toQuat(pose.qRotation));
	k.vel = rotate(wfd, toVec3(pose.vecVelocity));
	k.angVel = rotate(k.pose.q, toVec3(pose.vecAngularVelocity));
	double offset = pose.poseTimeOffset;
	if (!(offset > -0.1)) offset = -0.1; // also catches NaN
	if (offset > 0.1) offset = 0.1;
	k.time = now + offset;
	return k;
}

// True if every field the compensation reads is finite and the rotations are real rotations.
inline bool isUsable(const vr::DriverPose_t& pose) {
	const Quat q = toQuat(pose.qRotation), w = toQuat(pose.qWorldFromDriverRotation);
	if (!(dot(q, q) > 0.25) || !(dot(w, w) > 0.25)) return false; // degenerate (e.g. all-zero) rotation
	return isFinite(toVec3(pose.vecPosition)) && isFinite(toQuat(pose.qRotation)) &&
	       isFinite(toVec3(pose.vecWorldFromDriverTranslation)) && isFinite(toQuat(pose.qWorldFromDriverRotation)) &&
	       isFinite(toVec3(pose.vecVelocity)) && isFinite(toVec3(pose.vecAngularVelocity));
}

// Left-multiplies the correction onto the device's world pose by rewriting the world-from-driver
// transform (the device's own driver-frame pose stays untouched), and removes the rig's motion
// from the reported velocities so that SteamVR's pose prediction does not re-introduce it:
//   v'  = v - v_rig(at device) ,  v_rig(at p) = curVel + curAngVel x (p - curPos)
//   w'  = w - curAngVel
// `world` must be toKinematics(pose, ...) of the unmodified pose.
inline void applyCorrection(vr::DriverPose_t& pose, const Kinematics& world, const Correction& c, bool zeroVelocities) {
	const Quat wfd = normalize(toQuat(pose.qWorldFromDriverRotation));
	const Vec3 wfdT = toVec3(pose.vecWorldFromDriverTranslation);

	pose.qWorldFromDriverRotation = fromQuat(normalize(c.delta.q * wfd));
	fromVec3(c.delta.p + rotate(c.delta.q, wfdT), pose.vecWorldFromDriverTranslation);

	if (zeroVelocities) {
		for (int i = 0; i < 3; ++i) {
			pose.vecVelocity[i] = pose.vecAcceleration[i] = 0;
			pose.vecAngularVelocity[i] = pose.vecAngularAcceleration[i] = 0;
		}
		return;
	}
	// A driver that reports no velocities gets no prediction from vrserver; leave it that way.
	const Vec3 v = toVec3(pose.vecVelocity), w = toVec3(pose.vecAngularVelocity);
	if (dot(v, v) == 0 && dot(w, w) == 0) return;
	const Vec3 rigVelWorld = c.curVel + cross(c.curAngVel, world.pose.p - c.curPos);
	fromVec3(toVec3(pose.vecVelocity) - rotate(conj(wfd), rigVelWorld), pose.vecVelocity);
	fromVec3(toVec3(pose.vecAngularVelocity) - rotate(conj(world.pose.q), c.curAngVel), pose.vecAngularVelocity);
}

} // namespace ovrmc
