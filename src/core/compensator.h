// Motion-compensation engine. Pure math: no OpenVR, no I/O. Fully thread-safe.
//
// All poses are in one common tracking-universe frame ("world": +Y up, gravity aligned).
// The engine keeps
//   Ref : reference pose, fixed at calibration (physical: the tracker pose; virtual: the COR pose)
//   Cur : current reference-tracker pose after stabilizer, filters and tracker-stage modifier
// and hands out the correction  Delta = Ref * Cur^-1  which the driver left-multiplies onto the
// world pose of every compensated device.
#pragma once
#include <memory>
#include "../shared/math.h"
#include "../shared/settings.h"

namespace ovrmc {

// Rigid-body state in the world frame. angVel is the world-frame angular velocity vector (rad/s).
struct Kinematics {
	Pose pose;
	Vec3 vel;
	Vec3 angVel;
	double time = 0;   // seconds (monotonic clock) at which `pose` is valid
};

// Everything needed to compensate one device pose valid at a given time.
struct Correction {
	Pose delta;        // Ref * Cur^-1
	Vec3 curPos;       // position of Cur (rotation centre of the rig motion), world
	Vec3 curVel;       // linear velocity of Cur, world (already filtered)
	Vec3 curAngVel;    // angular velocity of Cur, world (already filtered)
};

enum class CalibrationResult { Ok, NoHmdPose, NoTrackerPose, NoSavedPose };

class Compensator {
public:
	Compensator();
	~Compensator();
	Compensator(const Compensator&) = delete;
	Compensator& operator=(const Compensator&) = delete;

	// Apply new settings. Filter state is kept where possible (strength changes must not jump).
	// Changing tracker.type invalidates the calibration and deactivates.
	void configure(const Settings& settings);

	// --- inputs (any thread) ---
	// Raw, uncompensated HMD pose. Needed for calibration (COR placement, forward direction).
	void noteHmd(const Kinematics& hmdWorld);
	// Physical reference tracker sample (driver-supplied velocities are used, not finite differences).
	void updatePhysical(const Kinematics& trackerWorld);
	// Virtual tracker sample: raw rig telemetry. Velocities are derived internally.
	void updateVirtual(const Dof& rig, double time);

	// --- control (service thread) ---
	// Physical: Ref = current tracker pose. Virtual: Ref = COR from HMD pose + offsets (or the saved
	// pose when settings.tracker.loadRefPoseFromFile). Resets all filter state to the new reference.
	CalibrationResult calibrate();
	void invalidateCalibration();
	bool calibrated() const;
	void setActive(bool active);      // activating while uncalibrated is ignored
	bool active() const;

	// Nudge the reference pose: translation in the reference pose's local frame (metres),
	// then a rotation about its local +Y (radians, counter-clockwise from above).
	void adjustReference(const Vec3& localTranslation, double yaw);

	Pose referencePose() const;       // identity if uncalibrated
	Pose trackerPose() const;         // latest Cur
	bool hmdPose(Pose& out) const;    // latest raw HMD pose, false if none yet
	double lastReferenceTime() const; // time of the latest accepted reference sample, 0 if none

	// --- output (pose hook thread; must be cheap: one short lock, no allocation) ---
	// Correction valid at `time`. Returns false when inactive/uncalibrated/no reference data.
	// With settings.general.alignTimestamps, Cur is extrapolated from its sample time to `time`
	// using its velocities (clamped to +-50 ms). During reference dropouts the last value is held.
	bool correction(double time, Correction& out) const;
	// HMD-stage pose modifier: rescales the correction for the HMD. No-op unless the modifier
	// is enabled. `hmdWorld` is the uncompensated HMD pose.
	void modifyForHmd(Correction& correction, const Pose& hmdWorld) const;

private:
	struct Impl;
	std::unique_ptr<Impl> impl_;
};

} // namespace ovrmc
