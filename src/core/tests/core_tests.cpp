// Assert-based tests for ovrmc_core (no external framework).
#include <windows.h>
#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <thread>
#include <vector>
#include "../compensator.h"
#include "../filters.h"
#include "../glitch.h"
#include "../modifier.h"
#include "../stabilizer.h"
#include "../virtual_tracker.h"

using namespace ovrmc;

namespace {

int g_checks = 0, g_failures = 0;
const char* g_test = "";

void fail(const char* file, int line, const char* expr) {
	++g_failures;
	std::printf("  FAIL [%s] %s:%d: %s\n", g_test, file, line, expr);
}
#define CHECK(cond) do { ++g_checks; if (!(cond)) fail(__FILE__, __LINE__, #cond); } while (0)
#define CHECK_NEAR(a, b, tol) do { ++g_checks; const double a_ = (a), b_ = (b), t_ = (tol); \
	if (!(std::fabs(a_ - b_) <= t_)) { fail(__FILE__, __LINE__, #a " ~= " #b); \
		std::printf("       got %.12g, expected %.12g (tol %g)\n", a_, b_, t_); } } while (0)
#define CHECK_LT(a, b) do { ++g_checks; const double a_ = (a), b_ = (b); \
	if (!(a_ < b_)) { fail(__FILE__, __LINE__, #a " < " #b); \
		std::printf("       got %.12g, limit %.12g\n", a_, b_); } } while (0)

struct TestScope {
	explicit TestScope(const char* name) { g_test = name; std::printf("[test] %s\n", name); }
};
#define TEST(name) TestScope scope_(name)

double angleBetween(const Quat& a, const Quat& b) { return length(logRot(a * conj(b))); }
double posErr(const Pose& a, const Pose& b) { return length(a.p - b.p); }
double poseErr(const Pose& a, const Pose& b) { return std::max(posErr(a, b), angleBetween(a.q, b.q)); }
Quat rotX(double a) { return fromAxisAngle({1, 0, 0}, a); }
Quat rotY(double a) { return fromAxisAngle({0, 1, 0}, a); }
Quat rotZ(double a) { return fromAxisAngle({0, 0, 1}, a); }
Vec3 unit(const Vec3& v) { return v * (1.0 / length(v)); }

Settings plainSettings(TrackerType type = TrackerType::Physical) {
	Settings s;
	s.tracker.type = type;
	s.filter.translationStrength = 0;
	s.filter.rotationStrength = 0;
	s.stabilizer.enabled = false;
	s.modifier.enabled = false;
	s.tracker.offsetForward = s.tracker.offsetDown = s.tracker.offsetRight = s.tracker.offsetYaw = 0;
	return s;
}

// Smooth 6-DOF rig trajectory with analytic velocities.
struct RigTrajectory {
	Vec3 p0{0.4, 0.9, -0.3};
	Quat q0 = normalize(Quat{0.9, 0.1, 0.35, -0.05});
	Vec3 a = unit({0.3, 1.0, 0.2}), b = unit({1.0, -0.2, 0.5});
	double scale = 1.0;

	Pose at(double t) const {
		const double w1 = 2 * kPi * 0.7, w2 = 2 * kPi * 1.1, w3 = 2 * kPi * 0.5;
		Pose r;
		r.p = p0 + Vec3{0.10 * std::sin(w1 * t), 0.05 * std::sin(w2 * t + 0.3), 0.08 * std::sin(w3 * t + 1.0)} * scale;
		r.q = expRot(a * th1(t)) * expRot(b * th2(t)) * q0;
		return r;
	}
	Vec3 vel(double t) const {
		const double w1 = 2 * kPi * 0.7, w2 = 2 * kPi * 1.1, w3 = 2 * kPi * 0.5;
		return Vec3{0.10 * w1 * std::cos(w1 * t), 0.05 * w2 * std::cos(w2 * t + 0.3), 0.08 * w3 * std::cos(w3 * t + 1.0)} * scale;
	}
	Vec3 angVel(double t) const { return a * dth1(t) + rotate(expRot(a * th1(t)), b) * dth2(t); }
	double th1(double t) const { return scale * 0.20 * std::sin(2 * kPi * 0.6 * t); }
	double dth1(double t) const { return scale * 0.20 * 2 * kPi * 0.6 * std::cos(2 * kPi * 0.6 * t); }
	double th2(double t) const { return scale * 0.15 * std::sin(2 * kPi * 0.9 * t + 0.5); }
	double dth2(double t) const { return scale * 0.15 * 2 * kPi * 0.9 * std::cos(2 * kPi * 0.9 * t + 0.5); }

	// World kinematics of a body rigidly attached to the rig at local pose `mount`.
	Kinematics attached(const Pose& mount, double t) const {
		const Pose r = at(t);
		Kinematics k;
		k.pose = compose(r, mount);
		k.angVel = angVel(t);
		k.vel = vel(t) + cross(k.angVel, rotate(r.q, mount.p));
		k.time = t;
		return k;
	}
};

const Pose kTrackerMount{{0.25, -0.40, 0.60}, normalize(Quat{0.7, -0.5, 0.2, 0.4})};
const Pose kHmdMount{{-0.05, 0.75, -0.10}, normalize(Quat{0.95, 0.05, -0.25, 0.1})};

Kinematics still(const Pose& p, double t) {
	Kinematics k;
	k.pose = p;
	k.time = t;
	return k;
}

// ---------------------------------------------------------------- math
void testMath() {
	TEST("math");
	const Pose a{{1, 2, 3}, normalize(Quat{0.8, 0.1, -0.5, 0.3})};
	const Pose b{{-0.5, 0.2, 4}, normalize(Quat{0.3, 0.7, 0.2, -0.6})};
	const Pose c{{0.1, -3, 0.7}, normalize(Quat{-0.4, 0.2, 0.2, 0.8})};
	CHECK_LT(poseErr(compose(a, inverse(a)), Pose{}), 1e-12);
	CHECK_LT(poseErr(compose(inverse(a), a), Pose{}), 1e-12);
	CHECK_LT(poseErr(compose(compose(a, b), c), compose(a, compose(b, c))), 1e-12);
	CHECK_LT(poseErr(inverse(compose(a, b)), compose(inverse(b), inverse(a))), 1e-12);
	const Vec3 v{0.3, -0.2, 0.9};
	CHECK_LT(length(transform(compose(a, b), v) - transform(a, transform(b, v))), 1e-12);

	// Euler convention: q = Ry(yaw) * Rx(pitch) * Rz(roll)
	for (double yaw : {-2.5, -0.4, 0.0, 1.3, 3.0})
		for (double pitch : {-1.2, -0.3, 0.0, 0.8, 1.4})
			for (double roll : {-3.0, -0.7, 0.0, 0.5, 2.2}) {
				const Quat q = fromEuler({pitch, yaw, roll});
				CHECK_LT(angleBetween(q, rotY(yaw) * rotX(pitch) * rotZ(roll)), 1e-12);
				const Euler e = toEuler(q);
				CHECK_NEAR(e.pitch, pitch, 1e-9);
				CHECK_NEAR(e.yaw, yaw, 1e-9);
				CHECK_NEAR(e.roll, roll, 1e-9);
			}
	// positive yaw turns the forward vector (-Z) towards -X (counter-clockwise from above)
	CHECK_LT(length(rotate(rotY(kPi / 2), {0, 0, -1}) - Vec3{-1, 0, 0}), 1e-12);
	// positive pitch raises the forward vector
	CHECK(rotate(rotX(0.3), {0, 0, -1}).y > 0);

	// slerp takes the shortest path, also for antipodal representations
	const Quat q0 = rotY(0.2), q1 = rotY(1.0);
	const Quat q1n{-q1.w, -q1.x, -q1.y, -q1.z};
	CHECK_LT(angleBetween(slerp(q0, q1, 0.5), rotY(0.6)), 1e-12);
	CHECK_LT(angleBetween(slerp(q0, q1n, 0.5), rotY(0.6)), 1e-12);
	CHECK_LT(angleBetween(slerp(q0, q1, 0.0), q0), 1e-12);
	CHECK_LT(angleBetween(slerp(q0, q1, 1.0), q1), 1e-12);
	const Quat qFar = rotY(3.0), qFarOther = rotY(-3.0); // shortest way is through pi
	CHECK_LT(angleBetween(slerp(qFar, qFarOther, 0.5), rotY(kPi)), 1e-9);

	// yawOnly
	CHECK_LT(angleBetween(yawOnly(rotY(0.7) * rotX(0.4) * rotZ(-0.3)), rotY(0.7)), 1e-12);
	CHECK_LT(angleBetween(yawOnly(rotY(-2.9)), rotY(-2.9)), 1e-12);
	const Quat tilted = normalize(Quat{0.6, 0.3, -0.5, 0.2});
	const Vec3 f = rotate(tilted, {0, 0, -1}), fy = rotate(yawOnly(tilted), {0, 0, -1});
	CHECK_NEAR(fy.y, 0.0, 1e-12);
	CHECK_NEAR(std::atan2(f.x, f.z), std::atan2(fy.x, fy.z), 1e-12);

	// exp/log
	const Vec3 rv{0.3, -1.1, 0.4};
	CHECK_LT(length(logRot(expRot(rv)) - rv), 1e-12);
}

// ---------------------------------------------------------------- key property, physical
void testPhysicalKeyProperty() {
	TEST("physical: compensated HMD stays fixed");
	RigTrajectory rig;
	for (bool align : {true, false}) {
		Compensator comp;
		Settings s = plainSettings();
		s.general.alignTimestamps = align;
		comp.configure(s);
		const double t0 = 0.3;
		CHECK(comp.calibrate() == CalibrationResult::NoTrackerPose);
		comp.noteHmd(rig.attached(kHmdMount, t0));
		comp.updatePhysical(rig.attached(kTrackerMount, t0));
		Correction c;
		CHECK(!comp.correction(t0, c)); // inactive
		comp.setActive(true);
		CHECK(!comp.active());          // uncalibrated: ignored
		CHECK(comp.calibrate() == CalibrationResult::Ok);
		comp.setActive(true);
		CHECK(comp.active() && comp.calibrated());
		CHECK(comp.correction(t0, c));
		CHECK_LT(poseErr(c.delta, Pose{}), 1e-12);
		CHECK_LT(poseErr(comp.referencePose(), rig.attached(kTrackerMount, t0).pose), 1e-12);

		const Pose hmd0 = rig.attached(kHmdMount, t0).pose;
		double worst = 0, worstKin = 0;
		for (int i = 1; i <= 3000; ++i) {
			const double t = t0 + i * 0.001;
			const Kinematics tr = rig.attached(kTrackerMount, t);
			comp.updatePhysical(tr);
			CHECK(comp.correction(t, c));
			worst = std::max(worst, poseErr(compose(c.delta, rig.attached(kHmdMount, t).pose), hmd0));
			worstKin = std::max({worstKin, length(c.curPos - tr.pose.p), length(c.curVel - tr.vel), length(c.curAngVel - tr.angVel)});
		}
		std::printf("  alignTimestamps=%d: worst compensated HMD error %.3g, worst Cur kinematics error %.3g\n", align, worst, worstKin);
		CHECK_LT(worst, 1e-6);
		CHECK_LT(worstKin, 1e-9);
		CHECK_NEAR(comp.lastReferenceTime(), t0 + 3.0, 1e-9);
	}
}

void testTimestampSkew() {
	TEST("physical: 5 ms sample/query skew");
	RigTrajectory rig;
	double worst[2] = {0, 0};
	for (int align = 0; align < 2; ++align) {
		Compensator comp;
		Settings s = plainSettings();
		s.general.alignTimestamps = align != 0;
		comp.configure(s);
		const double t0 = 0.3;
		comp.updatePhysical(rig.attached(kTrackerMount, t0));
		CHECK(comp.calibrate() == CalibrationResult::Ok);
		comp.setActive(true);
		const Pose hmd0 = rig.attached(kHmdMount, t0).pose;
		Correction c;
		for (int i = 1; i <= 3000; ++i) {
			const double t = t0 + i * 0.001;
			comp.updatePhysical(rig.attached(kTrackerMount, t));
			const double tq = t + 0.005;
			CHECK(comp.correction(tq, c));
			worst[align] = std::max(worst[align], poseErr(compose(c.delta, rig.attached(kHmdMount, tq).pose), hmd0));
		}
	}
	std::printf("  worst error without alignment %.3g, with alignment %.3g (ratio %.1f)\n", worst[0], worst[1], worst[0] / worst[1]);
	CHECK_LT(worst[1] * 10, worst[0]);
	CHECK_LT(worst[1], 2e-4);
}

// ---------------------------------------------------------------- virtual trackers
Dof telemetry(TrackerType type, double t, double amp = 1.0) {
	Dof d{};
	if (type == TrackerType::Srs || type == TrackerType::FlyPt) {
		d[kSway] = amp * 30 * std::sin(2 * kPi * 0.8 * t + 0.2);
		d[kSurge] = amp * 45 * std::sin(2 * kPi * 0.5 * t + 1.0);
		d[kHeave] = amp * 25 * std::sin(2 * kPi * 1.3 * t + 2.0);
	}
	d[kYaw] = amp * 8 * std::sin(2 * kPi * 0.4 * t + 0.7);
	if (type != TrackerType::RotoVr) {
		d[kRoll] = amp * 5 * std::sin(2 * kPi * 0.9 * t + 1.5);
		d[kPitch] = amp * 6 * std::sin(2 * kPi * 0.6 * t + 0.1);
	}
	return d;
}

const TrackerType kVirtualTypes[] = {TrackerType::Yaw, TrackerType::Srs, TrackerType::FlyPt, TrackerType::RotoVr};
const char* typeName(TrackerType t) {
	switch (t) {
	case TrackerType::Yaw: return "Yaw";
	case TrackerType::Srs: return "Srs";
	case TrackerType::FlyPt: return "FlyPt";
	case TrackerType::RotoVr: return "RotoVr";
	default: return "Physical";
	}
}

struct VirtualRig {
	Pose cor{{0.3, 0.2, -0.5}, rotY(0.4)};  // true centre of rotation (level)
	Pose hmdMount;                           // HMD pose in the rig frame
	explicit VirtualRig(const TrackerSettings& ts) {
		const Pose corFromHmd{{ts.offsetRight / 100, -ts.offsetDown / 100, -ts.offsetForward / 100}, rotY(ts.offsetYaw * kDegToRad)};
		hmdMount = inverse(corFromHmd);
	}
	Pose hmd(TrackerType type, const Dof& d) const {
		return compose(cor, compose(VirtualTracker::rigPose(type, d, 0.0), hmdMount));
	}
};

// Runs a trajectory after calibrating with telemetry `calDof`; returns worst compensated-HMD error.
double runVirtual(TrackerType type, bool nonNeutral, double offsetYaw, const Dof& calDof, double* refErr) {
	Settings s = plainSettings(type);
	s.tracker.offsetForward = 20;
	s.tracker.offsetDown = 60;
	s.tracker.offsetRight = 5;
	s.tracker.offsetYaw = offsetYaw;
	s.tracker.nonNeutralCalibration = nonNeutral;
	VirtualRig rig(s.tracker);
	Compensator comp;
	comp.configure(s);
	CHECK(comp.calibrate() == CalibrationResult::NoHmdPose);
	comp.updateVirtual(calDof, 0.0);
	comp.noteHmd(still(rig.hmd(type, calDof), 0.0));
	CHECK(comp.calibrate() == CalibrationResult::Ok);
	comp.setActive(true);
	*refErr = poseErr(comp.referencePose(), rig.cor);
	const Pose expected = rig.hmd(type, Dof{}); // HMD pose with the rig in neutral
	double worst = 0;
	Correction c;
	for (int i = 0; i <= 3000; ++i) {
		const double t = 0.001 * i;
		const Dof d = telemetry(type, t, std::min(1.0, t * 4));
		comp.updateVirtual(d, t);
		if (!comp.correction(t, c)) { CHECK(false); break; }
		worst = std::max(worst, poseErr(compose(c.delta, rig.hmd(type, d)), expected));
	}
	return worst;
}

void testVirtualKeyProperty() {
	TEST("virtual: compensated HMD stays fixed");
	for (TrackerType type : kVirtualTypes) {
		double refErr = 0;
		// neutral calibration, both calibration modes, with a yaw offset
		for (bool nn : {false, true}) {
			const double worst = runVirtual(type, nn, 15.0, Dof{}, &refErr);
			std::printf("  %-6s neutral, nonNeutralCalibration=%d: COR error %.3g, worst HMD error %.3g\n", typeName(type), nn, refErr, worst);
			CHECK_LT(refErr, 1e-9);
			CHECK_LT(worst, 1e-6);
		}
		// non-neutral calibration, single axes
		const double base[kDofCount] = {40, -60, 30, 12, -7, 9};
		for (int axis = 0; axis < kDofCount; ++axis) {
			Dof d{};
			d[axis] = base[axis];
			if (type == TrackerType::RotoVr && axis != kYaw) continue;
			if (type == TrackerType::Yaw && axis < kYaw) continue;
			const double worst = runVirtual(type, true, 0.0, d, &refErr);
			CHECK_LT(refErr, 1e-9);
			CHECK_LT(worst, 1e-6);
		}
		// non-neutral calibration, everything at once
		Dof d{};
		for (int axis = 0; axis < kDofCount; ++axis) {
			if (type == TrackerType::RotoVr && axis != kYaw) continue;
			if (type == TrackerType::Yaw && axis < kYaw) continue;
			d[axis] = base[axis];
		}
		const double worst = runVirtual(type, true, 0.0, d, &refErr);
		std::printf("  %-6s non-neutral combined: COR error %.3g, worst HMD error %.3g\n", typeName(type), refErr, worst);
		CHECK_LT(refErr, 1e-9);
		CHECK_LT(worst, 1e-6);
		// informational: OXRMC's scheme is not exact for a tilted rig combined with a yaw offset
		const double worstYawOffset = runVirtual(type, true, 15.0, d, &refErr);
		std::printf("  %-6s non-neutral combined + 15 deg offsetYaw (informational): COR error %.3g, worst HMD error %.3g\n",
		            typeName(type), refErr, worstYawOffset);
	}
}

void testRigPoseConventions() {
	TEST("virtual: rigPose conventions (ported from OXRMC)");
	auto q = [](TrackerType t, double yaw, double roll, double pitch) {
		return VirtualTracker::rigPose(t, {0, 0, 0, yaw, roll, pitch}, 0.0).q;
	};
	const double a = 10 * kDegToRad;
	CHECK_LT(angleBetween(q(TrackerType::RotoVr, 10, 0, 0), rotY(a)), 1e-12);
	CHECK_LT(angleBetween(q(TrackerType::Yaw, 10, 0, 0), rotY(-a)), 1e-12);
	CHECK_LT(angleBetween(q(TrackerType::Yaw, 0, 10, 0), rotZ(a)), 1e-12);
	CHECK_LT(angleBetween(q(TrackerType::Yaw, 0, 0, 10), rotX(-a)), 1e-12);
	CHECK_LT(angleBetween(q(TrackerType::Srs, 10, 0, 0), rotY(a)), 1e-12);
	CHECK_LT(angleBetween(q(TrackerType::Srs, 0, 10, 0), rotZ(a)), 1e-12);
	CHECK_LT(angleBetween(q(TrackerType::Srs, 0, 0, 10), rotX(-a)), 1e-12);
	CHECK_LT(angleBetween(q(TrackerType::FlyPt, 10, 0, 0), rotY(a)), 1e-12);
	CHECK_LT(angleBetween(q(TrackerType::FlyPt, 0, 10, 0), rotZ(-a)), 1e-12);
	CHECK_LT(angleBetween(q(TrackerType::FlyPt, 0, 0, 10), rotX(a)), 1e-12);
	// combined: Ry * Rx * Rz like XMQuaternionRotationRollPitchYaw
	CHECK_LT(angleBetween(q(TrackerType::Srs, 20, 10, 5), rotY(20 * kDegToRad) * rotX(-5 * kDegToRad) * rotZ(a)), 1e-12);
	// translation: sway = right, heave = up, surge = forward (-Z), rotated by the rig orientation
	const Pose t = VirtualTracker::rigPose(TrackerType::Srs, {100, 200, 300, 0, 0, 0}, 0.0);
	CHECK_LT(length(t.p - Vec3{0.1, 0.3, -0.2}), 1e-12);
	const Pose tr = VirtualTracker::rigPose(TrackerType::FlyPt, {100, 200, 300, 90, 0, 0}, 0.0);
	CHECK_LT(length(tr.p - rotate(rotY(kPi / 2), {0.1, 0.3, -0.2})), 1e-12);
	// yaw-only devices carry no translation
	CHECK_LT(length(VirtualTracker::rigPose(TrackerType::Yaw, {100, 200, 300, 0, 0, 0}, 0.0).p), 1e-15);
	// constant pitch: rig * Rx(c), position untouched
	const Pose cp = VirtualTracker::rigPose(TrackerType::Srs, {100, 200, 300, 20, 0, 0}, 5.0);
	CHECK_LT(angleBetween(cp.q, rotY(20 * kDegToRad) * rotX(5 * kDegToRad)), 1e-12);
	CHECK_LT(length(cp.p - rotate(rotY(20 * kDegToRad), {0.1, 0.3, -0.2})), 1e-12);
	CHECK(VirtualTracker::mappingName(TrackerType::Physical) == nullptr);
}

// ---------------------------------------------------------------- filters
void testFilterUnits() {
	TEST("filters: units");
	// OXRMC semantics at 90 Hz
	CHECK_NEAR(filterAlpha(0.8, 1.0 / 90), 0.2, 1e-12);
	CHECK_NEAR(filterAlpha(0.0, 1.0 / 90), 1.0, 0);
	CHECK_NEAR(filterAlpha(0.0, 0.0), 1.0, 0);
	CHECK_NEAR(filterAlpha(1.0, 1.0 / 90), 0.0, 0);
	CHECK_NEAR(filterAlpha(0.5, 5.0), filterAlpha(0.5, 0.1), 0); // dt clamp
	const Vec3 va = translationAlpha(0.4, 2.0, 1.0 / 90);
	CHECK_NEAR(va.x, 0.6, 1e-12);
	CHECK_NEAR(va.y, 0.2, 1e-12);
	CHECK_NEAR(va.z, 0.6, 1e-12);
	CHECK_NEAR(translationAlpha(0.6, 2.0, 1.0 / 90).y, 0.0, 0); // min(1, vf * s) = 1 -> frozen

	// EMA / DEMA / TEMA step response against the OXRMC recurrences
	for (int order = 1; order <= 3; ++order) {
		TranslationFilter f;
		f.setOrder(order);
		f.reset({});
		double e1 = 0, e2 = 0, e3 = 0;
		const double alpha = 0.2;
		for (int n = 0; n < 40; ++n) {
			e1 = alpha * 1.0 + (1 - alpha) * e1;
			e2 = alpha * e1 + (1 - alpha) * e2;
			e3 = alpha * e2 + (1 - alpha) * e3;
			const double expected = order == 1 ? e1 : order == 2 ? 2 * e1 - e2 : 3 * e1 - 3 * e2 + e3;
			const Vec3 out = f.apply({1, 1, 1}, {alpha, alpha, alpha});
			CHECK_NEAR(out.x, expected, 1e-12);
		}
		CHECK_NEAR(f.output().x, 1.0, order == 1 ? 2e-4 : 0.02);
		// order change keeps the output
		const Vec3 before = f.output();
		f.setOrder(order % 3 + 1);
		CHECK_LT(length(f.output() - before), 1e-15);
	}
	// rotation: cascaded slerp stages
	for (int order = 1; order <= 3; ++order) {
		RotationFilter f;
		f.setOrder(order);
		f.reset(Quat{});
		const Quat target = rotY(1.0);
		double s1 = 0, s2 = 0, s3 = 0;
		for (int n = 0; n < 30; ++n) {
			s1 += 0.2 * (1.0 - s1);
			s2 += 0.2 * (s1 - s2);
			s3 += 0.2 * (s2 - s3);
			const Quat out = f.apply(target, 0.2);
			// (math.h slerp falls back to nlerp for small arcs, hence the tolerance)
			CHECK_LT(angleBetween(out, rotY(order == 1 ? s1 : order == 2 ? s2 : s3)), 1e-5);
		}
	}
}

// Feeds a physical tracker following motion(t) at `rate` Hz and records Cur at each 1/90 s.
template <typename Fn>
std::vector<Pose> runFiltered(const Settings& s, int rate, double duration, Fn&& motion) {
	Compensator comp;
	comp.configure(s);
	comp.updatePhysical(motion(0.0));
	CHECK(comp.calibrate() == CalibrationResult::Ok);
	comp.setActive(true);
	std::vector<Pose> out;
	const int steps = static_cast<int>(duration * rate + 0.5), every = rate / 90;
	for (int i = 1; i <= steps; ++i) {
		comp.updatePhysical(motion(static_cast<double>(i) / rate));
		if (i % every == 0) out.push_back(comp.trackerPose());
	}
	return out;
}

void testFiltersThroughCompensator() {
	TEST("filters: through the compensator");
	// 1 cm / 2 degree step (below the glitch thresholds) at t > 0
	auto step = [](double t) {
		Kinematics k;
		k.pose = t > 0 ? Pose{{0.01, 0.01, 0.01}, rotY(2 * kDegToRad)} : Pose{};
		k.time = t;
		return k;
	};
	{ // strength 0 = pass-through
		const auto out = runFiltered(plainSettings(), 90, 0.2, step);
		for (const Pose& p : out) CHECK_LT(poseErr(p, step(1).pose), 1e-15);
	}
	{ // EMA step response, OXRMC values at 90 Hz
		Settings s = plainSettings();
		s.filter.translationStrength = 0.8;
		s.filter.rotationStrength = 0.7;
		s.filter.translationOrder = s.filter.rotationOrder = 1;
		s.filter.verticalFactor = 1.1;
		const auto out90 = runFiltered(s, 90, 1.0, step);
		const auto out900 = runFiltered(s, 900, 1.0, step);
		CHECK(out90.size() == 90 && out900.size() == 90);
		double worst = 0;
		for (size_t n = 0; n < out90.size() && n < out900.size(); ++n) {
			const double k = static_cast<double>(n + 1);
			CHECK_NEAR(out90[n].p.x, 0.01 * (1 - std::pow(0.8, k)), 1e-12);
			CHECK_NEAR(out90[n].p.y, 0.01 * (1 - std::pow(0.88, k)), 1e-12);
			CHECK_NEAR(toEuler(out90[n].q).yaw, 2 * kDegToRad * (1 - std::pow(0.7, k)), 1e-6);
			CHECK_LT(posErr(out90[n], out900[n]), 1e-12); // a first-order EMA is exactly rate independent for a step
			worst = std::max(worst, poseErr(out90[n], out900[n]));
		}
		std::printf("  EMA step, 90 Hz vs 900 Hz: worst difference %.3g\n", worst);
		CHECK_LT(worst, 1e-6); // rotation: limited by the nlerp approximation in slerp
		CHECK_LT(poseErr(out90.back(), step(1).pose), 1e-4);
	}
	// smooth motion: all orders give about the same output at 90 Hz and 900 Hz
	auto wave = [](double t) {
		const double w = 2 * kPi * 0.5;
		Kinematics k;
		k.pose = {{0.05 * std::sin(w * t), 0.03 * std::sin(w * t + 1), 0.04 * std::sin(w * t + 2)}, rotY(0.2 * std::sin(w * t))};
		k.vel = {0.05 * w * std::cos(w * t), 0.03 * w * std::cos(w * t + 1), 0.04 * w * std::cos(w * t + 2)};
		k.angVel = {0, 0.2 * w * std::cos(w * t), 0};
		k.time = t;
		return k;
	};
	for (int order = 1; order <= 3; ++order) {
		Settings s = plainSettings();
		s.filter.translationStrength = 0.8;
		s.filter.rotationStrength = 0.8;
		s.filter.translationOrder = s.filter.rotationOrder = order;
		const auto out90 = runFiltered(s, 90, 4.0, wave);
		const auto out900 = runFiltered(s, 900, 4.0, wave);
		double worstP = 0, worstQ = 0, lag = 0;
		for (size_t n = 0; n < out90.size() && n < out900.size(); ++n) {
			worstP = std::max(worstP, posErr(out90[n], out900[n]));
			worstQ = std::max(worstQ, angleBetween(out90[n].q, out900[n].q));
			lag = std::max(lag, posErr(out90[n], wave((n + 1) / 90.0).pose));
		}
		std::printf("  order %d smooth motion, 90 Hz vs 900 Hz: worst difference %.3g m / %.3g rad (filter lag error %.3g m)\n",
		            order, worstP, worstQ, lag);
		CHECK_LT(worstP, 0.0015); // < 3 % of the 5 cm amplitude
		CHECK_LT(worstQ, 0.01);   // < 5 % of the 0.2 rad amplitude (cascaded stages: half a sample of hold per stage at 90 Hz)
	}
}

void testNoTransientAfterCalibrate() {
	TEST("filters: no transient after calibrate / configure");
	Settings s = plainSettings();
	s.filter.translationStrength = 0.9;
	s.filter.rotationStrength = 0.9;
	s.filter.translationOrder = s.filter.rotationOrder = 3;
	s.stabilizer.enabled = true;
	Compensator comp;
	comp.configure(s);
	RigTrajectory rig;
	double t = 0;
	for (int i = 0; i < 500; ++i, t += 0.002) comp.updatePhysical(rig.attached(kTrackerMount, t));
	// the tracker stops; filters are still far behind
	const Pose rest = rig.attached(kTrackerMount, t).pose;
	comp.updatePhysical(still(rest, t));
	CHECK(posErr(comp.trackerPose(), rest) > 1e-3);
	CHECK(comp.calibrate() == CalibrationResult::Ok);
	comp.setActive(true);
	Correction c;
	CHECK(comp.correction(t, c));
	CHECK_LT(poseErr(c.delta, Pose{}), 1e-9);
	CHECK_LT(length(c.curVel) + length(c.curAngVel), 1e-12);
	for (int i = 0; i < 200; ++i) {
		t += 0.002;
		comp.updatePhysical(still(rest, t));
		CHECK(comp.correction(t, c));
		CHECK_LT(poseErr(c.delta, Pose{}), 1e-9);
	}
	// changing strength / order mid-motion must not make Cur jump
	for (int i = 0; i < 300; ++i, t += 0.002) comp.updatePhysical(rig.attached(kTrackerMount, t));
	const Pose before = comp.trackerPose();
	s.filter.translationStrength = 0.5;
	s.filter.rotationStrength = 0.6;
	s.filter.translationOrder = 1;
	s.filter.rotationOrder = 2;
	comp.configure(s);
	CHECK_LT(poseErr(comp.trackerPose(), before), 1e-12);
	CHECK(comp.calibrated() && comp.active());
	comp.updatePhysical(rig.attached(kTrackerMount, t));
	CHECK_LT(poseErr(comp.trackerPose(), before), 5e-3); // one 2 ms sample later: still close
}

// ---------------------------------------------------------------- stabilizer
double stabilizerGain(double strength, double freq, double rate, int dof) {
	Stabilizer st;
	Dof factor{1, 1, 1, 1, 1, 1};
	st.configure(strength, factor);
	double peak = 0;
	const int n = static_cast<int>(4.0 * rate);
	for (int i = 0; i < n; ++i) {
		const double t = i / rate;
		Dof d{};
		d[dof] = 10.0 * std::sin(2 * kPi * freq * t);
		const Dof o = st.process(d, t);
		if (t > 2.0) peak = std::max(peak, std::fabs(o[dof]));
	}
	return peak / 10.0;
}

void testStabilizer() {
	TEST("stabilizer");
	const Dof ones{1, 1, 1, 1, 1, 1};
	CHECK_NEAR(Stabilizer::cutoffFor(0.5, 1.0), 12.5 / 1.1 - 12.5 / 2.1, 1e-12);
	CHECK(Stabilizer::cutoffFor(0.0005, 1.0) < 0); // pass-through
	CHECK(Stabilizer::cutoffFor(0.5, 0.001) < 0);
	CHECK_NEAR(Stabilizer::cutoffFor(0.5, 2.0), 0.0, 1e-12); // k = 1 -> blocking

	{ // DC gain 1, seeded without attack time, then settles on a new level
		Stabilizer st;
		st.configure(0.5, ones);
		const Dof d{100, -50, 25, 30, -20, 10};
		Dof o = st.process(d, 0.0);
		for (int i = 0; i < kDofCount; ++i) CHECK_NEAR(o[i], d[i], 1e-9);
		for (int n = 1; n < 500; ++n) o = st.process(d, n * 0.001);
		for (int i = 0; i < kDofCount; ++i) CHECK_NEAR(o[i], d[i], 1e-6);
		CHECK_NEAR(st.sampleRate(), 1000.0, 1.0);
		const Dof d2{-40, 80, 5, -100, 45, -60};
		for (int n = 500; n < 3000; ++n) o = st.process(d2, n * 0.001);
		for (int i = 0; i < kDofCount; ++i) CHECK_NEAR(o[i], d2[i], 1e-6);
	}
	// frequency response at the real sample rate (not the 600 Hz OXRMC assumes)
	for (double rate : {250.0, 600.0, 1000.0}) {
		const double g20 = stabilizerGain(0.5, 20.0, rate, kSway);
		const double g05 = stabilizerGain(0.5, 0.5, rate, kSway);
		const double gc = stabilizerGain(0.5, Stabilizer::cutoffFor(0.5, 1.0), rate, kHeave);
		const double g20yaw = stabilizerGain(0.5, 20.0, rate, kYaw);
		std::printf("  %4.0f Hz: gain at 0.5 Hz %.4f, at cutoff %.4f, at 20 Hz %.4f (yaw %.4f)\n", rate, g05, gc, g20, g20yaw);
		CHECK_LT(g20, 0.1);
		CHECK_LT(g20yaw, 0.1);
		CHECK(g05 > 0.98 && g05 < 1.01);
		CHECK_NEAR(gc, std::sqrt(0.5), 0.02); // Butterworth: -3 dB at the cutoff
	}
	{ // strength 0 -> pass-through, strength 1 -> blocking (OXRMC behaviour)
		Stabilizer st;
		st.configure(0.0, ones);
		Dof o{};
		for (int n = 0; n < 50; ++n) o = st.process({1.0 * n, 0, 0, 2.0 * n, 0, 0}, n * 0.001);
		CHECK_NEAR(o[kSway], 49.0, 1e-12);
		CHECK_NEAR(o[kYaw], 98.0, 1e-12);
		st.configure(1.0, ones);
		o = st.process({5, 5, 5, 5, 5, 5}, 0.05);
		for (double v : o) CHECK_NEAR(v, 0.0, 0);
	}
	{ // angle wrap: sweeping through +-180 must not swing through 0
		Stabilizer st;
		st.configure(0.5, ones);
		double worst = 0;
		for (int n = 0; n < 4000; ++n) {
			const double t = n * 0.001;
			double yaw = 170.0 + 10.0 * t; // 170 -> 210 degrees, reported wrapped
			if (yaw > 180.0) yaw -= 360.0;
			const Dof o = st.process({0, 0, 0, yaw, 0, 0}, t);
			const double diff = std::fmod(o[kYaw] - yaw + 540.0, 360.0) - 180.0;
			worst = std::max(worst, std::fabs(diff));
			CHECK(std::fabs(o[kYaw]) > 150.0);
		}
		std::printf("  wrap sweep: worst lag %.3f deg\n", worst);
		CHECK_LT(worst, 2.0);
		// a jump from +179.9 to -179.9 is a 0.2 degree move, not 359.8
		Stabilizer st2;
		st2.configure(0.5, ones);
		for (int n = 0; n < 100; ++n) st2.process({0, 0, 0, 179.9, 0, 0}, n * 0.001);
		for (int n = 100; n < 200; ++n) {
			const Dof o = st2.process({0, 0, 0, -179.9, 0, 0}, n * 0.001);
			CHECK(std::fabs(o[kYaw]) > 179.8);
		}
	}
	{ // rate change: coefficients follow, output stays continuous
		Stabilizer st;
		st.configure(0.5, ones);
		double t = 0, prev = 0, worstSlope = 0;
		for (int n = 0; n < 3000; ++n) {
			const double dt = n < 1500 ? 0.001 : 0.004;
			t += dt;
			const Dof o = st.process({10 * std::sin(2 * kPi * 0.5 * t), 0, 0, 0, 0, 0}, t);
			if (n > 0) worstSlope = std::max(worstSlope, std::fabs(o[kSway] - prev) / dt);
			prev = o[kSway];
		}
		CHECK_NEAR(st.sampleRate(), 250.0, 2.0);
		CHECK_LT(worstSlope, 10 * 2 * kPi * 0.5 * 1.3); // slope never exceeds the signal's own by much
	}
}

void testStabilizerThroughCompensator() {
	TEST("stabilizer: through the compensator");
	const Pose base{{0.2, 1.0, -0.4}, normalize(Quat{0.6, 0.3, -0.7, 0.2})};
	for (bool withHmd : {false, true}) { // physical: pose -> Dof -> pose round trip is exact
		Settings s = plainSettings();
		s.stabilizer.enabled = true;
		Compensator comp;
		comp.configure(s);
		if (withHmd) comp.noteHmd(still({{0, 1.2, 0}, rotY(1.1) * rotX(0.2)}, 0));
		comp.updatePhysical(still(base, 0));
		CHECK(comp.calibrate() == CalibrationResult::Ok);
		comp.setActive(true);
		Correction c;
		double t = 0;
		for (int i = 0; i < 200; ++i) {
			t += 0.001;
			comp.updatePhysical(still(base, t));
			CHECK(comp.correction(t, c));
			CHECK_LT(poseErr(c.delta, Pose{}), 1e-9);
		}
		// 20 Hz vibration (2 mm, 0.5 deg) is attenuated, a slow 0.3 Hz sway passes
		double worstVib = 0, worstSlow = 0;
		for (int i = 0; i < 4000; ++i) {
			t += 0.001;
			const double vib = std::sin(2 * kPi * 20 * t), slow = std::sin(2 * kPi * 0.3 * t);
			const Pose slowPose{base.p + Vec3{0.05 * slow, 0, 0}, rotY(0.1 * slow) * base.q};
			const Pose p{slowPose.p + Vec3{0, 0.002 * vib, 0}, rotX(0.5 * kDegToRad * vib) * slowPose.q};
			comp.updatePhysical(still(p, t));
			if (i > 1000) {
				const Pose cur = comp.trackerPose();
				worstVib = std::max(worstVib, std::fabs(cur.p.y - base.p.y));
				worstSlow = std::max(worstSlow, poseErr(cur, slowPose));
			}
		}
		std::printf("  hmd=%d: residual 20 Hz vibration %.3g m (input 0.002), deviation from slow motion %.3g\n", withHmd, worstVib, worstSlow);
		CHECK_LT(worstVib, 0.0004);
		CHECK_LT(worstSlow, 0.012);
	}
	{ // virtual: acts on the raw telemetry
		Settings s = plainSettings(TrackerType::Srs);
		s.stabilizer.enabled = true;
		Compensator comp;
		comp.configure(s);
		comp.noteHmd(still({{0, 1.2, 0}, Quat{}}, 0));
		comp.updateVirtual(Dof{}, 0);
		CHECK(comp.calibrate() == CalibrationResult::Ok);
		comp.setActive(true);
		double worst = 0;
		for (int i = 1; i < 3000; ++i) {
			const double t = i * 0.001;
			comp.updateVirtual({0, 0, 5.0 * std::sin(2 * kPi * 20 * t), 0, 0, 0}, t);
			if (i > 1000) worst = std::max(worst, std::fabs(comp.trackerPose().p.y - comp.referencePose().p.y));
		}
		CHECK_LT(worst, 0.0005); // 5 mm at 20 Hz -> < 0.5 mm
	}
}

// ---------------------------------------------------------------- glitch absorber
void testGlitchAbsorber() {
	TEST("glitch absorber");
	{ // 5 cm tracking jump while the rig moves slowly
		Compensator comp;
		Settings s = plainSettings();
		s.general.alignTimestamps = false;
		comp.configure(s);
		auto motion = [](double t, bool jumped) {
			Kinematics k;
			k.pose = {{0.02 * std::sin(2 * kPi * 0.5 * t), 1.0, 0}, rotY(0.3)};
			k.vel = {0.02 * 2 * kPi * 0.5 * std::cos(2 * kPi * 0.5 * t), 0, 0};
			if (jumped) {
				k.pose.p += Vec3{0.03, 0.04, 0};                  // 5 cm
				k.pose.q = rotX(8 * kDegToRad) * k.pose.q;        // plus 8 degrees
			}
			k.time = t;
			return k;
		};
		comp.updatePhysical(motion(0, false));
		CHECK(comp.calibrate() == CalibrationResult::Ok);
		comp.setActive(true);
		Pose prev = comp.trackerPose();
		double worstStep = 0, worstRot = 0, errAtJump = 0, errLate = 0;
		for (int i = 1; i <= 1000; ++i) {
			const double t = i * 0.001;
			const bool jumped = i >= 300;
			const Kinematics k = motion(t, jumped);
			comp.updatePhysical(k);
			const Pose cur = comp.trackerPose();
			worstStep = std::max(worstStep, posErr(cur, prev));
			worstRot = std::max(worstRot, angleBetween(cur.q, prev.q));
			if (i == 299) CHECK_LT(poseErr(cur, k.pose), 1e-12); // untouched before the jump
			if (i == 300) errAtJump = posErr(cur, k.pose);
			if (i == 1000) errLate = poseErr(cur, k.pose);
			prev = cur;
		}
		std::printf("  5 cm / 8 deg jump: worst output step %.3g m / %.3g deg per sample, offset at jump %.3g m, after 0.7 s %.3g\n",
		            worstStep, worstRot * kRadToDeg, errAtJump, errLate);
		CHECK_LT(worstStep, 0.005);
		CHECK_LT(worstRot, 0.5 * kDegToRad);
		CHECK(errAtJump > 0.045);  // the jump was absorbed, not passed on
		CHECK_LT(errLate, 1e-5);   // and has decayed
	}
	{ // decay time constant
		GlitchAbsorber g;
		Kinematics k = still(Pose{}, 0);
		k.angVel = {1e-9, 0, 0}; // the absorber only judges devices that report velocities
		g.process(k);
		k.pose.p.x = 0.05;
		k.time = 0.001;
		CHECK_LT(std::fabs(g.process(k).pose.p.x), 1e-12);
		CHECK(g.absorbing());
		k.time = 0.061;
		CHECK_NEAR(g.process(k).pose.p.x, 0.05 * (1 - std::exp(-1.0)), 1e-9);
		// a single-sample spike (out and back) cancels itself
		GlitchAbsorber g2;
		Kinematics a = still(Pose{}, 0);
		a.angVel = {1e-9, 0, 0};
		g2.process(a);
		a.pose.p.z = 0.05;
		a.time = 0.002;
		g2.process(a);
		a.pose.p.z = 0;
		a.time = 0.004;
		const Kinematics out = g2.process(a);
		CHECK_LT(std::fabs(out.pose.p.z), 2e-3);
		CHECK(g2.jumps() == 2);
		// a device that reports no velocities at all is never judged: its motion passes through
		GlitchAbsorber g3;
		Kinematics z = still(Pose{}, 0);
		g3.process(z);
		z.pose.p.x = 0.05;
		z.time = 0.011;
		CHECK_NEAR(g3.process(z).pose.p.x, 0.05, 0);
		CHECK(!g3.absorbing());
	}
	{ // fast but physical motion (2 m/s, 300 deg/s, plus hard accelerations) is not altered
		for (double rate : {250.0, 1000.0}) {
			GlitchAbsorber g;
			double worst = 0;
			const Vec3 axis = unit({0.2, 1, 0.1});
			const double w = 300 * kDegToRad;
			for (int i = 0; i < 2000; ++i) {
				const double t = i / rate;
				Kinematics k;
				k.pose = {{2.0 * t, 0.3 * std::sin(2 * kPi * 3 * t), 1}, expRot(axis * (w * t))};
				k.vel = {2.0, 0.3 * 2 * kPi * 3 * std::cos(2 * kPi * 3 * t), 0};
				k.angVel = axis * w;
				k.time = t;
				const Kinematics o = g.process(k);
				worst = std::max({worst, poseErr(o.pose, k.pose), length(o.vel - k.vel), length(o.angVel - k.angVel)});
			}
			CHECK(g.jumps() == 0);
			CHECK_LT(worst, 1e-12);
		}
		// and the same through the compensator
		Compensator comp;
		comp.configure(plainSettings());
		RigTrajectory rig;
		rig.scale = 5.0;
		comp.updatePhysical(rig.attached(kTrackerMount, 0));
		CHECK(comp.calibrate() == CalibrationResult::Ok);
		double worst = 0, vmax = 0, wmax = 0;
		for (int i = 1; i < 3000; ++i) {
			const Kinematics k = rig.attached(kTrackerMount, i * 0.002);
			comp.updatePhysical(k);
			worst = std::max(worst, poseErr(comp.trackerPose(), k.pose));
			vmax = std::max(vmax, length(k.vel));
			wmax = std::max(wmax, length(k.angVel));
		}
		std::printf("  fast motion (peak %.2f m/s, %.0f deg/s): worst alteration %.3g\n", vmax, wmax * kRadToDeg, worst);
		CHECK(vmax > 2.0 && wmax > 300 * kDegToRad);
		CHECK_LT(worst, 1e-12);
	}
}

// ---------------------------------------------------------------- misc behaviour
void testCompensateRotationOff() {
	TEST("compensateRotation = false");
	RigTrajectory rig;
	Compensator comp;
	Settings s = plainSettings();
	s.general.compensateRotation = false;
	comp.configure(s);
	comp.updatePhysical(rig.attached(kTrackerMount, 0));
	CHECK(comp.calibrate() == CalibrationResult::Ok);
	comp.setActive(true);
	const Pose ref = comp.referencePose();
	Correction c;
	for (int i = 1; i < 500; ++i) {
		const double t = i * 0.002;
		const Kinematics k = rig.attached(kTrackerMount, t);
		comp.updatePhysical(k);
		CHECK(comp.correction(t, c));
		CHECK_NEAR(angleBetween(c.delta.q, Quat{}), 0.0, 0);
		CHECK_LT(length(c.delta.p - (ref.p - k.pose.p)), 1e-12);
		CHECK_NEAR(length(c.curAngVel), 0.0, 0);
		CHECK_LT(length(c.curVel - k.vel), 1e-12);
	}
}

void testDropout() {
	TEST("reference dropout");
	RigTrajectory rig;
	Compensator comp;
	comp.configure(plainSettings());
	comp.updatePhysical(rig.attached(kTrackerMount, 0));
	CHECK(comp.calibrate() == CalibrationResult::Ok);
	comp.setActive(true);
	const Kinematics last = rig.attached(kTrackerMount, 0.5);
	comp.updatePhysical(last);
	const Pose ref = comp.referencePose();
	Correction c;
	CHECK(comp.correction(0.52, c)); // 20 ms later: extrapolated
	CHECK(length(c.curPos - last.pose.p) > 1e-4);
	CHECK_LT(length(c.curPos - (last.pose.p + last.vel * 0.02)), 1e-12);
	CHECK(comp.correction(0.58, c)); // 80 ms: extrapolation clamped to 50 ms
	CHECK_LT(length(c.curPos - (last.pose.p + last.vel * 0.05)), 1e-12);
	CHECK(comp.correction(0.4, c));  // query older than the sample: clamped to -50 ms
	CHECK_LT(length(c.curPos - (last.pose.p - last.vel * 0.05)), 1e-12);
	CHECK(comp.correction(0.75, c)); // stale: hold the last (clamped-extrapolated) pose without snapping back, zero velocities
	const Pose held{last.pose.p + last.vel * 0.05, normalize(expRot(last.angVel * 0.05) * last.pose.q)};
	CHECK_LT(poseErr(c.delta, compose(ref, inverse(held))), 1e-12);
	CHECK_NEAR(length(c.curVel) + length(c.curAngVel), 0.0, 0);
	CHECK_NEAR(comp.lastReferenceTime(), 0.5, 0);
	// garbage is rejected
	Kinematics bad = last;
	bad.time = 0.6;
	bad.pose.p.x = std::nan("");
	comp.updatePhysical(bad);
	bad = last;
	bad.time = 0.6;
	bad.pose.q = {0, 0, 0, 0};
	comp.updatePhysical(bad);
	CHECK_NEAR(comp.lastReferenceTime(), 0.5, 0);
	// non-unit quaternions are normalised
	Kinematics scaled = last;
	scaled.time = 0.6;
	scaled.pose.q = {last.pose.q.w * 3, last.pose.q.x * 3, last.pose.q.y * 3, last.pose.q.z * 3};
	comp.updatePhysical(scaled);
	CHECK_NEAR(comp.lastReferenceTime(), 0.6, 0);
	CHECK_LT(poseErr(comp.trackerPose(), last.pose), 1e-12);
}

void testAdjustReference() {
	TEST("adjustReference");
	{ // physical
		Compensator comp;
		comp.configure(plainSettings());
		const Pose tracker{{0.3, 0.8, -0.2}, rotY(0.5)};
		comp.updatePhysical(still(tracker, 0));
		comp.adjustReference({1, 0, 0}, 0.1); // uncalibrated: ignored
		CHECK(comp.calibrate() == CalibrationResult::Ok);
		comp.setActive(true);
		comp.adjustReference({0.1, 0.02, -0.3}, 0.2);
		const Pose expected = compose(tracker, Pose{{0.1, 0.02, -0.3}, rotY(0.2)});
		CHECK_LT(poseErr(comp.referencePose(), expected), 1e-12);
		Correction c;
		CHECK(comp.correction(0, c));
		CHECK_LT(poseErr(c.delta, compose(expected, inverse(tracker))), 1e-12);
	}
	{ // virtual: Cur follows, filters stay consistent
		Settings s = plainSettings(TrackerType::FlyPt);
		s.filter.translationStrength = 0.9;
		s.filter.rotationStrength = 0.9;
		s.filter.translationOrder = s.filter.rotationOrder = 3;
		Compensator comp;
		comp.configure(s);
		comp.noteHmd(still({{0.1, 1.2, 0.3}, rotY(-0.6) * rotX(0.1)}, 0));
		const Dof d{20, -30, 10, 5, 3, -4};
		comp.updateVirtual(d, 0);
		CHECK(comp.calibrate() == CalibrationResult::Ok);
		comp.setActive(true);
		double t = 0;
		for (int i = 0; i < 100; ++i) comp.updateVirtual(d, t += 0.001);
		const Pose ref0 = comp.referencePose();
		const Pose rigPose = VirtualTracker::rigPose(TrackerType::FlyPt, d, 0);
		CHECK_LT(poseErr(comp.trackerPose(), compose(ref0, rigPose)), 1e-9);
		Correction c1;
		comp.adjustReference({0.05, -0.02, 0.1}, 0.15);
		const Pose ref1 = comp.referencePose();
		CHECK_LT(poseErr(ref1, compose(ref0, Pose{{0.05, -0.02, 0.1}, rotY(0.15)})), 1e-12);
		CHECK_LT(poseErr(comp.trackerPose(), compose(ref1, rigPose)), 1e-9); // immediately, despite heavy filtering
		for (int i = 0; i < 50; ++i) {
			comp.updateVirtual(d, t += 0.001);
			CHECK_LT(poseErr(comp.trackerPose(), compose(ref1, rigPose)), 1e-9);
			CHECK(comp.correction(t, c1));
			// delta = Ref * rig^-1 * Ref^-1 with the new Ref
			CHECK_LT(poseErr(c1.delta, compose(ref1, compose(inverse(rigPose), inverse(ref1)))), 1e-9);
			CHECK_LT(length(c1.curVel) + length(c1.curAngVel), 1e-9);
		}
	}
}

void testSavedReference() {
	TEST("loadRefPoseFromFile");
	for (TrackerType type : {TrackerType::Physical, TrackerType::Srs}) {
		Settings s = plainSettings(type);
		s.tracker.loadRefPoseFromFile = true;
		s.tracker.savedRef = {{1, 2, 3}, Quat{0, 0, 0, 0}};
		Compensator comp;
		comp.configure(s);
		comp.noteHmd(still({{0, 1.2, 0}, Quat{}}, 0));
		comp.updatePhysical(still({{0.3, 0.8, -0.2}, rotY(0.5)}, 0));
		comp.updateVirtual(Dof{}, 0);
		CHECK(comp.calibrate() == CalibrationResult::NoSavedPose);
		CHECK(!comp.calibrated());
		s.tracker.savedRef.q = {0.5, 0.5, 0.5, 0.6};
		comp.configure(s);
		CHECK(comp.calibrate() == CalibrationResult::NoSavedPose);
		s.tracker.savedRef = {{1, 2, 3}, rotY(0.8)};
		comp.configure(s);
		CHECK(comp.calibrate() == CalibrationResult::Ok);
		CHECK_LT(poseErr(comp.referencePose(), s.tracker.savedRef), 1e-12);
		comp.setActive(true);
		Correction c;
		CHECK(comp.correction(0, c));
		const Pose cur = type == TrackerType::Physical ? Pose{{0.3, 0.8, -0.2}, rotY(0.5)} : s.tracker.savedRef;
		CHECK_LT(poseErr(c.delta, compose(s.tracker.savedRef, inverse(cur))), 1e-12);
	}
}

void testStateMachine() {
	TEST("state machine / type change");
	Compensator comp;
	Settings s = plainSettings();
	comp.configure(s);
	Pose p;
	CHECK(!comp.hmdPose(p));
	CHECK(!comp.calibrated() && !comp.active());
	CHECK_NEAR(comp.lastReferenceTime(), 0.0, 0);
	CHECK_LT(poseErr(comp.referencePose(), Pose{}), 1e-15);
	comp.noteHmd(still({{0, 1.2, 0}, rotY(0.3)}, 1.0));
	CHECK(comp.hmdPose(p) && posErr(p, {{0, 1.2, 0}, Quat{}}) < 1e-15);
	comp.updateVirtual(Dof{}, 1.0);          // wrong kind of sample for a physical tracker: ignored
	CHECK_NEAR(comp.lastReferenceTime(), 0.0, 0);
	comp.updatePhysical(still({{1, 1, 1}, Quat{}}, 1.0));
	CHECK(comp.calibrate() == CalibrationResult::Ok);
	comp.setActive(true);
	Correction c;
	CHECK(comp.correction(1.0, c));
	comp.setActive(false);
	CHECK(!comp.correction(1.0, c));
	comp.setActive(true);
	comp.invalidateCalibration();
	CHECK(!comp.calibrated() && !comp.active() && !comp.correction(1.0, c));
	CHECK(comp.calibrate() == CalibrationResult::Ok);
	comp.setActive(true);

	// unrelated settings changes keep the calibration
	s.filter.translationStrength = 0.3;
	s.general.compensateControllers = true;
	comp.configure(s);
	CHECK(comp.calibrated() && comp.active());

	// tracker type change invalidates and deactivates
	s.tracker.type = TrackerType::Yaw;
	comp.configure(s);
	CHECK(!comp.calibrated() && !comp.active());
	CHECK(!comp.correction(1.0, c));
	comp.setActive(true);
	CHECK(!comp.active());
	comp.updatePhysical(still({{1, 1, 1}, Quat{}}, 2.0)); // ignored now
	CHECK_NEAR(comp.lastReferenceTime(), 0.0, 0);
	CHECK(comp.calibrate() == CalibrationResult::Ok);      // HMD pose known, no telemetry yet: rig assumed neutral
	comp.setActive(true);
	CHECK(comp.active());
	CHECK(!comp.correction(2.0, c));                       // no reference sample yet
	comp.updateVirtual(Dof{}, 2.0);
	CHECK(comp.correction(2.0, c));
	CHECK_LT(poseErr(c.delta, Pose{}), 1e-12);
	// virtual yaw of 10 degrees -> delta undoes it about the COR
	comp.updateVirtual({0, 0, 0, 10, 0, 0}, 2.001);
	CHECK(comp.correction(2.001, c));
	const Pose ref = comp.referencePose();
	const Pose rig = VirtualTracker::rigPose(TrackerType::Yaw, {0, 0, 0, 10, 0, 0}, 0);
	CHECK_LT(poseErr(c.delta, compose(ref, compose(inverse(rig), inverse(ref)))), 1e-12);
}

void testVirtualVelocities() {
	TEST("virtual: derived velocities");
	Settings s = plainSettings(TrackerType::Srs);
	Compensator comp;
	comp.configure(s);
	comp.noteHmd(still({{0, 1.2, 0}, Quat{}}, 0));
	comp.updateVirtual(Dof{}, 0);
	CHECK(comp.calibrate() == CalibrationResult::Ok);
	comp.setActive(true);
	// 100 mm/s heave and 20 deg/s yaw, telemetry only updating at 100 Hz while sampled at 1 kHz
	Correction c;
	for (int i = 1; i <= 500; ++i) {
		const double t = i * 0.001, tt = std::floor(t * 100 + 1e-9) / 100;
		comp.updateVirtual({0, 0, 100 * tt, 20 * tt, 0, 0}, t);
		if (i > 20) {
			CHECK(comp.correction(t, c));
			CHECK_LT(length(c.curVel - Vec3{0, 0.1, 0}), 1e-6);
			CHECK_LT(length(c.curAngVel - Vec3{0, 20 * kDegToRad, 0}), 1e-6);
		}
	}
	// telemetry stops changing: velocity drops to zero after 0.1 s
	for (int i = 501; i <= 700; ++i) comp.updateVirtual({0, 0, 500, 100, 0, 0}, i * 0.001);
	CHECK(comp.correction(0.7, c));
	CHECK_NEAR(length(c.curVel) + length(c.curAngVel), 0.0, 0);
}

void testModifier() {
	TEST("pose modifier");
	const Pose base{{0.2, 1.0, -0.4}, rotY(0.7)};
	Settings s = plainSettings();
	s.modifier.enabled = true;
	s.modifier.tracker = {0.5, 0.25, 2.0, 0.5, 1, 1}; // sway, surge, heave, yaw
	Compensator comp;
	comp.configure(s);
	const Quat hmdYaw = rotY(-0.9);
	comp.noteHmd(still({{0, 1.2, 0}, hmdYaw * rotX(0.2)}, 0));
	comp.updatePhysical(still(base, 0));
	CHECK(comp.calibrate() == CalibrationResult::Ok);
	comp.setActive(true);
	CHECK_LT(poseErr(comp.trackerPose(), base), 1e-12);
	// move 4 cm right, 8 cm forward, 1 cm up in the forward (HMD yaw) frame and yaw by 0.2 rad
	const Vec3 moveFwd{0.04, 0.01, -0.08};
	const Pose moved{base.p + rotate(hmdYaw, moveFwd), rotY(0.2) * base.q};
	double t = 0;
	for (int i = 1; i <= 200; ++i) { // glide there (a sudden move would be taken for a tracking glitch)
		const double k = i / 200.0;
		comp.updatePhysical(still({base.p + rotate(hmdYaw, moveFwd) * k, rotY(0.2 * k) * base.q}, t += 0.001));
	}
	const Pose cur = comp.trackerPose();
	const Vec3 gotFwd = rotate(conj(hmdYaw), cur.p - base.p);
	CHECK_LT(length(gotFwd - Vec3{0.02, 0.02, -0.02}), 1e-12);
	CHECK_LT(angleBetween(cur.q, rotY(0.1) * base.q), 1e-12);
	// disabling the modifier restores the plain pose
	s.modifier.enabled = false;
	comp.configure(s);
	comp.updatePhysical(still(moved, t += 0.001));
	CHECK_LT(poseErr(comp.trackerPose(), moved), 1e-12);

	// HMD stage
	const Pose hmd{{0.1, 1.3, 0.2}, normalize(Quat{0.8, 0.1, 0.5, -0.1})};
	Correction c;
	CHECK(comp.correction(t, c));
	const Pose plainDelta = c.delta;
	comp.modifyForHmd(c, hmd); // modifier disabled: no-op
	CHECK_LT(poseErr(c.delta, plainDelta), 1e-15);
	s.modifier.enabled = true;
	s.modifier.tracker = {1, 1, 1, 1, 1, 1};
	s.modifier.hmd = {0, 0, 0, 0, 0, 0}; // no compensation at all at the HMD
	comp.configure(s);
	comp.updatePhysical(still(moved, t += 0.001));
	CHECK(comp.correction(t, c));
	CHECK_LT(poseErr(c.delta, plainDelta), 1e-12);
	comp.modifyForHmd(c, hmd);
	CHECK_LT(poseErr(compose(c.delta, hmd), hmd), 1e-12);
	s.modifier.hmd = {0.5, 0.5, 0.5, 1, 1, 1}; // half the translation, full rotation
	comp.configure(s);
	CHECK(comp.correction(t, c));
	comp.modifyForHmd(c, hmd);
	const Pose full = compose(plainDelta, hmd), half = compose(c.delta, hmd);
	CHECK_LT(length(half.p - (hmd.p + (full.p - hmd.p) * 0.5)), 1e-12);
	CHECK_LT(angleBetween(half.q, full.q), 1e-12);
	// factors of exactly 1 leave the delta alone
	CHECK_LT(poseErr(modifyHmdDelta(plainDelta, hmd, hmdYaw, {1, 1, 1, 1, 1, 1}), plainDelta), 1e-15);
	// rotation scaling by (1 + eps) is continuous with the unmodified result
	CHECK_LT(poseErr(modifyHmdDelta(plainDelta, hmd, hmdYaw, {1, 1, 1, 1 + 1e-9, 1 + 1e-9, 1 + 1e-9}), plainDelta), 1e-8);
	CHECK_LT(poseErr(modifyTrackerPose(moved, base, hmdYaw, {1, 1, 1, 1 + 1e-9, 1 + 1e-9, 1 + 1e-9}), moved), 1e-8);
}

// ---------------------------------------------------------------- memory-mapped files
void testMmf() {
	TEST("VirtualTracker memory-mapped files");
	struct YawData { float yaw, pitch, roll; };
	struct SixDof { double sway, surge, heave, yaw, roll, pitch; };
	for (TrackerType type : kVirtualTypes) {
		const wchar_t* name = VirtualTracker::mappingName(type);
		CHECK(name != nullptr);
		if (!name) continue;
		VirtualTracker vt(type, 0.5);
		CHECK(vt.type() == type);
		Dof d{};
		double now = 100.0;
		HANDLE h = CreateFileMappingW(INVALID_HANDLE_VALUE, nullptr, PAGE_READWRITE, 0, 256, name);
		if (h && GetLastError() == ERROR_ALREADY_EXISTS) {
			CloseHandle(h);
			const bool ok = vt.read(d, now); // somebody else owns it: just show that we can read it
			std::printf("  %s: mapping already exists on this machine (motion software running?), write test skipped; "
			            "read-only open %s (yaw %.3f roll %.3f pitch %.3f)\n", typeName(type), ok ? "works" : "failed", d[kYaw], d[kRoll], d[kPitch]);
			continue;
		}
		CHECK(h != nullptr);
		if (!h) continue;
		void* view = MapViewOfFile(h, FILE_MAP_WRITE, 0, 0, 0);
		CHECK(view != nullptr);
		if (!view) { CloseHandle(h); continue; }
		Dof expected{};
		auto write = [&](double k) {
			if (type == TrackerType::Yaw) {
				const YawData v{static_cast<float>(10 * k), static_cast<float>(-4 * k), static_cast<float>(2.5 * k)};
				std::memcpy(view, &v, sizeof(v));
				expected = {0, 0, 0, v.yaw, v.roll, v.pitch};
			} else if (type == TrackerType::RotoVr) {
				const float yaw = static_cast<float>(33 * k);
				std::memcpy(view, &yaw, sizeof(yaw));
				expected = {0, 0, 0, yaw, 0, 0};
			} else {
				const SixDof v{1.5 * k, -2.5 * k, 3.5 * k, 4.5 * k, -5.5 * k, 6.5 * k};
				std::memcpy(view, &v, sizeof(v));
				expected = {v.sway, v.surge, v.heave, v.yaw, v.roll, v.pitch};
			}
		};
		write(1);
		CHECK(vt.read(d, now));
		CHECK(vt.connected());
		for (int i = 0; i < kDofCount; ++i) CHECK_NEAR(d[i], expected[i], 0);
		// live updates, across several reopen cycles
		for (int n = 2; n < 40; ++n) {
			now += 0.1;
			write(n);
			CHECK(vt.read(d, now));
			for (int i = 0; i < kDofCount; ++i) CHECK_NEAR(d[i], expected[i], 0);
		}
		// non-finite data is refused
		const float nanF = std::nanf("");
		const double nanD = std::nan("");
		if (type == TrackerType::Srs || type == TrackerType::FlyPt) std::memcpy(view, &nanD, sizeof(nanD));
		else std::memcpy(view, &nanF, sizeof(nanF));
		CHECK(!vt.read(d, now));
		write(1);
		CHECK(vt.read(d, now));
		// sender goes away: still readable until the next connection check, then disconnected
		UnmapViewOfFile(view);
		CloseHandle(h);
		now += 0.2;
		CHECK(vt.read(d, now));
		now += 0.5;
		CHECK(!vt.read(d, now));
		CHECK(!vt.connected());
		CHECK(!vt.read(d, now + 0.01));
		// sender comes back
		h = CreateFileMappingW(INVALID_HANDLE_VALUE, nullptr, PAGE_READWRITE, 0, 256, name);
		view = h ? MapViewOfFile(h, FILE_MAP_WRITE, 0, 0, 0) : nullptr;
		CHECK(view != nullptr);
		if (view) {
			write(7);
			now += 1.0;
			CHECK(vt.read(d, now));
			CHECK(vt.connected());
			for (int i = 0; i < kDofCount; ++i) CHECK_NEAR(d[i], expected[i], 0);
			UnmapViewOfFile(view);
		}
		if (h) CloseHandle(h);
	}
	{ // never connected / connection check disabled
		VirtualTracker vt(TrackerType::RotoVr, 0.0);
		Dof d{};
		CHECK(!vt.read(d, 1.0));
		CHECK(!vt.connected());
		VirtualTracker phys(TrackerType::Physical, 1.0);
		CHECK(!phys.read(d, 1.0));
	}
	{ // read cost
		HANDLE h = CreateFileMappingW(INVALID_HANDLE_VALUE, nullptr, PAGE_READWRITE, 0, 256, VirtualTracker::mappingName(TrackerType::Srs));
		if (h && GetLastError() != ERROR_ALREADY_EXISTS) {
			VirtualTracker vt(TrackerType::Srs, 1.0);
			Dof d{};
			const int n = 200000;
			const auto t0 = std::chrono::steady_clock::now();
			int ok = 0;
			for (int i = 0; i < n; ++i) ok += vt.read(d, i * 0.001) ? 1 : 0; // includes a reopen every 1000 reads
			const double ns = std::chrono::duration<double, std::nano>(std::chrono::steady_clock::now() - t0).count() / n;
			CHECK(ok == n);
			std::printf("  [bench] VirtualTracker::read(): %.1f ns per call (incl. periodic reopen)\n", ns);
		}
		if (h) CloseHandle(h);
	}
}

// ---------------------------------------------------------------- threads + benchmark
void testThreads() {
	TEST("thread safety smoke test");
	Compensator comp;
	Settings s = plainSettings();
	s.filter.translationStrength = 0.5;
	s.filter.rotationStrength = 0.5;
	s.stabilizer.enabled = true;
	comp.configure(s);
	RigTrajectory rig;
	comp.updatePhysical(rig.attached(kTrackerMount, 0));
	comp.noteHmd(rig.attached(kHmdMount, 0));
	CHECK(comp.calibrate() == CalibrationResult::Ok);
	comp.setActive(true);
	std::atomic<bool> stop{false};
	std::atomic<long> bad{0}, calls{0};
	std::thread feeder([&] {
		double t = 0;
		while (!stop) {
			t += 0.001;
			comp.updatePhysical(rig.attached(kTrackerMount, t));
			comp.noteHmd(rig.attached(kHmdMount, t));
		}
	});
	std::thread control([&] {
		Settings local = s;
		int n = 0;
		while (!stop) {
			local.filter.translationOrder = 1 + (n++ % 3);
			local.modifier.enabled = n % 2 == 0;
			local.modifier.hmd[kYaw] = 0.9;
			comp.configure(local);
			comp.adjustReference({0.0001, 0, 0}, 0.0001);
			if (n % 50 == 0) {
				comp.calibrate();
				comp.setActive(true);
			}
			std::this_thread::yield();
		}
	});
	std::vector<std::thread> readers;
	for (int r = 0; r < 3; ++r)
		readers.emplace_back([&] {
			Correction c;
			double t = 0;
			while (!stop) {
				t += 0.0005;
				if (comp.correction(t, c)) {
					comp.modifyForHmd(c, kHmdMount);
					const double n = dot(c.delta.q, c.delta.q);
					if (!isFinite(c.delta.p) || std::fabs(n - 1) > 1e-6 || !isFinite(c.curVel)) ++bad;
				}
				++calls;
			}
		});
	std::this_thread::sleep_for(std::chrono::milliseconds(300));
	stop = true;
	feeder.join();
	control.join();
	for (auto& r : readers) r.join();
	CHECK(bad == 0);
	CHECK(calls > 1000);
}

void benchmark() {
	TEST("micro-benchmark");
	RigTrajectory rig;
	Compensator comp;
	Settings s;
	s.tracker.type = TrackerType::Physical; // default filters, alignTimestamps on
	comp.configure(s);
	comp.updatePhysical(rig.attached(kTrackerMount, 0));
	CHECK(comp.calibrate() == CalibrationResult::Ok);
	comp.setActive(true);
	comp.updatePhysical(rig.attached(kTrackerMount, 0.01));
	Correction c;
	double sink = 0;
	const int n = 5000000;
	auto run = [&] {
		const auto t0 = std::chrono::steady_clock::now();
		for (int i = 0; i < n; ++i) {
			comp.correction(0.01 + (i & 1023) * 1e-5, c);
			sink += c.delta.p.x + c.delta.q.w;
		}
		return std::chrono::duration<double, std::nano>(std::chrono::steady_clock::now() - t0).count() / n;
	};
	run();
	const double ns = run();
	std::printf("  [bench] Compensator::correction(): %.1f ns per call (%d calls, checksum %.3f)\n", ns, n, sink);
	CHECK_LT(ns, 1000.0);

	const int m = 1000000;
	const auto t0 = std::chrono::steady_clock::now();
	for (int i = 0; i < m; ++i) comp.updatePhysical(rig.attached(kTrackerMount, 0.02 + i * 0.001));
	const double nsUpd = std::chrono::duration<double, std::nano>(std::chrono::steady_clock::now() - t0).count() / m;
	std::printf("  [bench] Compensator::updatePhysical() incl. trajectory generation: %.1f ns per call\n", nsUpd);
}

} // namespace

int main() {
	testMath();
	testRigPoseConventions();
	testPhysicalKeyProperty();
	testTimestampSkew();
	testVirtualKeyProperty();
	testVirtualVelocities();
	testFilterUnits();
	testFiltersThroughCompensator();
	testNoTransientAfterCalibrate();
	testStabilizer();
	testStabilizerThroughCompensator();
	testGlitchAbsorber();
	testCompensateRotationOff();
	testDropout();
	testAdjustReference();
	testSavedReference();
	testStateMachine();
	testModifier();
	testMmf();
	testThreads();
	benchmark();
	std::printf("\n%d checks, %d failures\n", g_checks, g_failures);
	return g_failures == 0 ? 0 : 1;
}
