// Tracking-glitch absorber for physical reference trackers. Internal to ovrmc_core.
// A raw sample that is implausibly far from the pose predicted from the previous sample and its
// velocities is treated as a tracking jump; the jump is absorbed into an offset that is removed
// from subsequent samples and decays exponentially, turning a step into a short glide.
#pragma once
#include "compensator.h"

namespace ovrmc {

class GlitchAbsorber {
public:
	static constexpr double kMaxInterval = 0.020;            // s; only judge closely spaced samples
	static constexpr double kTranslationThreshold = 0.02;    // m
	static constexpr double kRotationThreshold = 3.0 * kDegToRad;
	static constexpr double kDecayTime = 0.060;              // s

	void reset() { *this = GlitchAbsorber(); }
	// Returns the sample with the current offset removed. Real motion passes through untouched.
	Kinematics process(const Kinematics& raw);
	bool absorbing() const { return active_; }
	unsigned jumps() const { return jumps_; }

private:
	bool have_ = false;
	bool active_ = false;
	Kinematics prev_;
	Vec3 offP_;   // corrected.p = raw.p - offP
	Quat offQ_;   // corrected.q = conj(offQ) * raw.q
	unsigned jumps_ = 0;
};

} // namespace ovrmc
