#include "glitch.h"

namespace ovrmc {

Kinematics GlitchAbsorber::process(const Kinematics& raw) {
	if (have_) {
		const double dt = raw.time - prev_.time;
		if (dt > 0) {
			if (active_) {
				const double keep = std::exp(-dt / kDecayTime);
				offP_ = offP_ * keep;
				offQ_ = slerp(Quat{}, offQ_, keep);
				if (dot(offP_, offP_) < 1e-16 && length(logRot(offQ_)) < 1e-8) {
					offP_ = {};
					offQ_ = {};
					active_ = false;
				}
			}
			// A device that reports no velocities gives nothing to predict with: do not judge it.
			const bool haveVelocity = dot(prev_.vel, prev_.vel) + dot(prev_.angVel, prev_.angVel) +
			                          dot(raw.vel, raw.vel) + dot(raw.angVel, raw.angVel) > 0;
			if (dt < kMaxInterval && haveVelocity) {
				// Trapezoidal prediction: one noisy velocity sample must not make a good pose look like a jump.
				const Vec3 predP = prev_.pose.p + (prev_.vel + raw.vel) * (0.5 * dt);
				const Quat predQ = expRot((prev_.angVel + raw.angVel) * (0.5 * dt)) * prev_.pose.q;
				const Vec3 resP = raw.pose.p - predP;
				const Quat resQ = normalize(raw.pose.q * conj(predQ));
				bool jumped = false;
				if (length(resP) > kTranslationThreshold) {
					offP_ += resP;
					jumped = true;
				}
				if (length(logRot(resQ)) > kRotationThreshold) {
					offQ_ = normalize(resQ * offQ_);
					jumped = true;
				}
				if (jumped) {
					active_ = true;
					++jumps_;
				}
			}
		} else if (dt < -1.0) { // clock restarted
			offP_ = {};
			offQ_ = {};
			active_ = false;
		}
	}
	prev_ = raw;
	have_ = true;

	if (!active_) return raw;
	Kinematics out = raw;
	const Quat inv = conj(offQ_);
	out.pose.p = raw.pose.p - offP_;
	out.pose.q = normalize(inv * raw.pose.q);
	// the decaying offset is itself a (small) motion of the corrected pose
	out.vel = raw.vel + offP_ * (1.0 / kDecayTime);
	out.angVel = rotate(inv, raw.angVel) + logRot(offQ_) * (1.0 / kDecayTime);
	return out;
}

} // namespace ovrmc
