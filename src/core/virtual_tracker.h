// Reads motion-rig telemetry published by motion software through Windows memory-mapped files.
#pragma once
#include <memory>
#include "../shared/math.h"
#include "../shared/settings.h"

namespace ovrmc {

class VirtualTracker {
public:
	// type must not be TrackerType::Physical. connectionCheck: seconds between close/reopen
	// cycles used to detect a sender that has gone away (0 disables).
	VirtualTracker(TrackerType type, double connectionCheck);
	~VirtualTracker();

	// Reads the current telemetry. Returns false when the mapping is not available.
	// `now` is a monotonic time in seconds, used for the reopen cadence. Cheap enough for 1 kHz.
	bool read(Dof& out, double now);
	bool connected() const;
	TrackerType type() const;

	// Converts telemetry to the rig pose in the COR's local frame (+X right, +Y up, -Z forward),
	// honouring each software's sign conventions. constantPitchDeg is subtracted from the pitch.
	static Pose rigPose(TrackerType type, const Dof& dof, double constantPitchDeg);
	// Name of the memory-mapped file for a tracker type (for diagnostics / tests).
	static const wchar_t* mappingName(TrackerType type);

private:
	struct Impl;
	std::unique_ptr<Impl> impl_;
};

} // namespace ovrmc
