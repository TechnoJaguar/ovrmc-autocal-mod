#include "model.h"

#include <algorithm>
#include <cmath>

#include "../core/virtual_tracker.h"

namespace ovrmc::screen {

Vec3 leverArm(const GeometrySettings& g) {
	return {(g.eyeRight + g.trimRight) / 100.0, (g.eyeUp + g.trimUp) / 100.0, -(g.eyeForward + g.trimForward) / 100.0};
}

Vec3 leverArmFromTracker(const TrackerSettings& ts) {
	const Vec3 c{ts.offsetRight / 100.0, -ts.offsetDown / 100.0, -ts.offsetForward / 100.0};
	return rotate(fromAxisAngle({0, 1, 0}, -ts.offsetYaw * kDegToRad), -c);
}

void setLeverArm(GeometrySettings& g, const Vec3& lever, bool fromVr) {
	g.eyeRight = lever.x * 100.0;
	g.eyeUp = lever.y * 100.0;
	g.eyeForward = -lever.z * 100.0;
	g.trimForward = g.trimUp = g.trimRight = 0;
	g.fromVr = fromVr;
}

double gameScreenDistance(double screenWidth, double gameFovDeg) {
	if (!(screenWidth > 0) || !(gameFovDeg > 0) || !(gameFovDeg < 180)) return 0;
	return screenWidth / (2.0 * std::tan(gameFovDeg * kDegToRad / 2.0));
}

double physicalFov(double screenWidth, double eyeDistance) {
	if (!(screenWidth > 0) || !(eyeDistance > 0)) return 0;
	return 2.0 * std::atan(screenWidth / (2.0 * eyeDistance)) * kRadToDeg;
}

double curvedArcWidth(double chord, double radius) {
	if (!(chord > 0)) return 0;
	if (!(radius > 0) || chord > 2.0 * radius) return chord;
	return 2.0 * radius * std::asin(chord / (2.0 * radius));
}

namespace {

// Horizontal angle (degrees) from the eye to the far edge of the screens, eye on the centre line
// at distance D from the centre of the (centre) screen.
double halfCoverage(const GeometrySettings& g) {
	const double w = g.screenWidth, d = g.eyeDistance;
	if (!(w > 0) || !(d > 0)) return 0;
	double x = w / 2.0, z = d; // far edge: x sideways, z = distance in front of the eye
	switch (g.layout) {
	case ScreenLayout::Triple: {
		// Side screen hinged at the centre screen's edge, turned towards the driver.
		const double len = std::max(0.0, g.bezel) + w;
		const double a = std::clamp(g.sideAngle, 0.0, 89.0) * kDegToRad;
		x += len * std::cos(a);
		z -= len * std::sin(a);
		break;
	}
	case ScreenLayout::Curved: {
		const double r = g.curveRadius;
		if (r > 0 && w <= 2.0 * r) {
			const double phi = std::asin(w / (2.0 * r));
			x = r * std::sin(phi);
			z = d - r * (1.0 - std::cos(phi));
		}
		break;
	}
	default: break;
	}
	return std::atan2(x, z) * kRadToDeg;
}

} // namespace

ScreenView screenView(const GeometrySettings& g) {
	ScreenView v;
	const double w = g.screenWidth;
	switch (g.fovType) {
	case FovType::Vertical: v.fovExtent = g.screenHeight; break;
	case FovType::HorizontalTotal:
		if (g.layout == ScreenLayout::Triple) {
			v.fovExtent = w > 0 ? 3.0 * w + 2.0 * std::max(0.0, g.bezel) : 0;
			break;
		}
		[[fallthrough]];
	case FovType::Horizontal:
	default:
		v.fovExtent = g.layout == ScreenLayout::Curved ? curvedArcWidth(w, g.curveRadius) : w;
		break;
	}
	v.gameDistance = gameScreenDistance(v.fovExtent, g.gameFov);
	v.correctFov = physicalFov(v.fovExtent, g.eyeDistance);
	v.coverage = 2.0 * halfCoverage(g);
	if (v.gameDistance > 0 && g.eyeDistance > 0) v.scale = g.eyeDistance / v.gameDistance;
	return v;
}

Axes toOpentrackAxes(const Quat& q, const Vec3& h) {
	const double m00 = 1 - 2 * (q.y * q.y + q.z * q.z);
	const double m10 = 2 * (q.x * q.y + q.w * q.z);
	const double m20 = 2 * (q.x * q.z - q.w * q.y);
	const double m11 = 1 - 2 * (q.x * q.x + q.z * q.z);
	const double m12 = 2 * (q.y * q.z - q.w * q.x);
	Axes a{};
	a[kTX] = -h.x * 100.0;
	a[kTY] = h.y * 100.0;
	a[kTZ] = h.z * 100.0;
	a[kYawAxis] = std::atan2(m20, m00) * kRadToDeg;
	a[kPitchAxis] = std::atan2(-m12, m11) * kRadToDeg;
	a[kRollAxis] = std::asin(std::clamp(m10, -1.0, 1.0)) * kRadToDeg;
	return a;
}

HeadPose headPoseFor(const Pose& rig, const Vec3& lever) {
	HeadPose h;
	const Quat r = normalize(rig.q);
	h.eyeDisplacement = rig.p + rotate(r, lever) - lever;
	h.rotation = conj(r);
	h.translation = rotate(h.rotation, -h.eyeDisplacement);
	h.axes = toOpentrackAxes(h.rotation, h.translation);
	return h;
}

// ---------- telemetry conditioning ----------

void TelemetryConditioner::configure(const Dof& gain, double latency) {
	gain_ = gain;
	if (latency != latency_) line_.clear();
	latency_ = latency;
}

void TelemetryConditioner::reset() {
	line_.clear();
	haveHeld_ = false;
}

bool TelemetryConditioner::push(const Dof& raw, double now, Dof& out) {
	Dof dof = raw;
	for (size_t i = 0; i < dof.size(); ++i) dof[i] *= gain_[i];
	if (latency_ > 0) {
		// The rig lags the telemetry: hold each sample back until the rig has caught up.
		if (!line_.empty() && now < line_.back().first) line_.clear(); // clock went backwards
		line_.emplace_back(now, dof);
		while (!line_.empty() && line_.front().first <= now - latency_) {
			held_ = line_.front().second;
			haveHeld_ = true;
			line_.pop_front();
		}
		if (!haveHeld_) return false;
		out = held_;
		return true;
	}
	// Telemetry lagging the rig (negative latency) cannot be undone here: pass through.
	line_.clear();
	held_ = dof;
	haveHeld_ = true;
	out = dof;
	return true;
}

// ---------- test signal ----------

double TestSignal::value(double t, double* remaining, bool* finished) const {
	if (remaining) *remaining = std::max(0.0, countdown - t);
	if (finished) *finished = false;
	if (t < countdown) return 0;
	const double u = t - countdown;
	if (duration > 0 && u >= duration) {
		if (finished) *finished = true;
		return 0;
	}
	const double per = period > 0.05 ? period : 0.05;
	const double phase = std::fmod(u, per) / per;
	if (shape == Shape::Sine) return amplitude * std::sin(2.0 * kPi * phase);
	// Pulse: +A, 0, -A, 0 - a quarter period each.
	if (phase < 0.25) return amplitude;
	if (phase < 0.5) return 0;
	if (phase < 0.75) return -amplitude;
	return 0;
}

// ---------- model ----------

Model::Model() { configure(Profile{}); }

void Model::configure(const Profile& profile) {
	p_ = profile;
	lever_ = leverArm(p_.geometry);
	for (size_t i = 0; i < 6; ++i) {
		const AxisSettings& a = p_.axes[i];
		main_[i].set(a.points, a.maxInput, a.maxOutput);
		alt_[i].set(a.pointsAlt, a.maxInput, a.maxOutput);
	}
	filter_.configure(p_.filter);
}

void Model::centre() { centrePending_ = true; }

void Model::clearCentre() {
	centre_.fill(0);
	centrePending_ = false;
	filter_.reset();
}

ModelOutput Model::step(TrackerType type, const Dof& dof, double dt) {
	ModelOutput o;
	o.rig = VirtualTracker::rigPose(type, dof, p_.source.constantPitch);
	const HeadPose head = headPoseFor(o.rig, lever_);
	o.eyeDisplacement = head.eyeDisplacement;
	o.physical = head.axes;

	// master gain and compensation factors, then translation -> rotation mixing (also scaled)
	const double master = p_.masterGain;
	Axes v{};
	for (size_t i = 0; i < 6; ++i) v[i] = o.physical[i] * p_.axes[i].factor * master;
	const GeometrySettings& g = p_.geometry;
	if (g.mixEnabled) {
		const double dg = screenView(g).gameDistance / 100.0; // metres
		if (dg > 0) {
			v[kYawAxis] += -std::atan(head.eyeDisplacement.x / dg) * kRadToDeg * g.mixYaw * master;
			v[kPitchAxis] += -std::atan(head.eyeDisplacement.y / dg) * kRadToDeg * g.mixPitch * master;
		}
	}
	o.mixed = v;

	// opentrack's order: source remap, centre, invert-pre, filter, curves, zero, invert-post
	Axes sel{};
	for (size_t i = 0; i < 6; ++i) {
		const int k = p_.axes[i].source;
		sel[i] = (k >= 0 && k < 6) ? v[static_cast<size_t>(k)] : 0.0;
	}
	if (centrePending_) {
		centre_ = sel;
		centrePending_ = false;
		filter_.reset();
	}
	for (size_t i = 0; i < 6; ++i) {
		sel[i] -= centre_[i];
		if (p_.axes[i].invertPre) sel[i] = -sel[i];
	}
	const Axes filtered = filter_.apply(sel, dt);
	o.curveInput = filtered;

	for (size_t i = 0; i < 6; ++i) {
		const AxisSettings& a = p_.axes[i];
		const bool altp = filtered[i] < 0 && a.asymmetric;
		double y = (altp ? alt_[i] : main_[i]).value(filtered[i]);
		y += a.zero * (a.invertPre ? -1 : 1);
		if (a.invertPost) y = -y;
		if (a.limit > 0) y = std::clamp(y, -a.limit, a.limit);
		if (!a.enabled || a.source == kSourceDisabled || !std::isfinite(y)) y = 0;
		o.output[i] = y;
	}
	return o;
}

} // namespace ovrmc::screen
