// End-to-end check of the driver's pose path without SteamVR: DriverPose_t in -> engine ->
// DriverPose_t out. A headset and a tracker ride a moving rig; after compensation the headset
// must be stationary in the world, including the velocities SteamVR uses for prediction.
#include <cstdio>
#include <cstdlib>

#include "../pose_math.h"

using namespace ovrmc;

static int g_failures = 0;
#define CHECK(cond, ...) \
	do { \
		if (!(cond)) { \
			++g_failures; \
			std::printf("FAIL %s:%d: %s -- ", __FILE__, __LINE__, #cond); \
			std::printf(__VA_ARGS__); \
			std::printf("\n"); \
		} \
	} while (0)

static Pose rigPose(double t) {
	Pose p;
	p.p = {0.10 * std::sin(2.0 * t), 0.05 * std::sin(3.0 * t), 0.08 * std::cos(1.5 * t)};
	p.q = fromEuler({0.10 * std::sin(2.5 * t), 0.20 * std::sin(1.0 * t), 0.15 * std::cos(2.0 * t)});
	return p;
}

// World state of a point rigidly mounted on the rig at `mount`, by central differences.
static Kinematics mounted(const Pose& mount, double t) {
	const double h = 1e-5;
	const Pose a = compose(rigPose(t - h), mount), b = compose(rigPose(t + h), mount);
	Kinematics k;
	k.pose = compose(rigPose(t), mount);
	k.vel = (b.p - a.p) * (1.0 / (2 * h));
	k.angVel = logRot(b.q * conj(a.q)) * (1.0 / (2 * h));
	k.time = t;
	return k;
}

// Expresses a world state as the DriverPose_t a driver with the given world-from-driver would submit.
static vr::DriverPose_t toDriverPose(const Kinematics& k, const Pose& worldFromDriver) {
	vr::DriverPose_t pose{};
	const Quat inv = conj(worldFromDriver.q);
	pose.qWorldFromDriverRotation = fromQuat(worldFromDriver.q);
	fromVec3(worldFromDriver.p, pose.vecWorldFromDriverTranslation);
	pose.qDriverFromHeadRotation = {1, 0, 0, 0};
	fromVec3(rotate(inv, k.pose.p - worldFromDriver.p), pose.vecPosition);
	pose.qRotation = fromQuat(inv * k.pose.q);
	fromVec3(rotate(inv, k.vel), pose.vecVelocity);
	fromVec3(rotate(conj(k.pose.q), k.angVel), pose.vecAngularVelocity);
	pose.result = vr::TrackingResult_Running_OK;
	pose.poseIsValid = true;
	pose.deviceIsConnected = true;
	return pose;
}

static void runScenario(bool compensateRotation, bool zeroVelocities) {
	Settings settings;
	settings.filter.translationStrength = 0;
	settings.filter.rotationStrength = 0;
	settings.general.compensateRotation = compensateRotation;
	Compensator engine;
	engine.configure(settings);

	const Pose trackerMount{{0.3, -0.4, 0.2}, fromEuler({0.3, 1.0, -0.2})};
	const Pose hmdMount{{-0.1, 0.6, -0.3}, fromEuler({-0.1, 0.2, 0.05})};
	const Pose trackerWfd{{1.0, 0.2, -2.0}, fromEuler({0.0, 0.7, 0.0})};
	const Pose hmdWfd{{-0.5, 0.1, 0.4}, fromEuler({0.02, -1.1, 0.01})};

	const double t0 = 0.25;
	const Kinematics hmd0 = mounted(hmdMount, t0);
	engine.noteHmd(toKinematics(toDriverPose(hmd0, hmdWfd), t0));
	engine.updatePhysical(toKinematics(toDriverPose(mounted(trackerMount, t0), trackerWfd), t0));
	CHECK(engine.calibrate() == CalibrationResult::Ok, "calibration");
	engine.setActive(true);
	CHECK(engine.active(), "active");

	double maxPos = 0, maxRot = 0, maxVel = 0, maxAngVel = 0;
	for (int i = 1; i <= 2000; ++i) {
		const double t = t0 + i * 0.001;
		engine.updatePhysical(toKinematics(toDriverPose(mounted(trackerMount, t), trackerWfd), t));

		const vr::DriverPose_t in = toDriverPose(mounted(hmdMount, t), hmdWfd);
		const Kinematics world = toKinematics(in, t);
		Correction c;
		CHECK(engine.correction(world.time, c), "correction available");
		vr::DriverPose_t out = in;
		applyCorrection(out, world, c, zeroVelocities);

		// The device's own driver-frame pose must be untouched; only world-from-driver changes.
		CHECK(out.vecPosition[0] == in.vecPosition[0] && out.qRotation.w == in.qRotation.w, "driver pose untouched");

		const Kinematics result = toKinematics(out, t);
		if (compensateRotation) {
			maxPos = std::fmax(maxPos, length(result.pose.p - hmd0.pose.p));
			maxRot = std::fmax(maxRot, length(logRot(result.pose.q * conj(hmd0.pose.q))));
			maxVel = std::fmax(maxVel, length(result.vel));
			maxAngVel = std::fmax(maxAngVel, length(result.angVel));
		} else {
			// Translation-only mode: the tracker's translation is removed, rotation passes through.
			const Vec3 trackerShift = mounted(trackerMount, t).pose.p - mounted(trackerMount, t0).pose.p;
			maxPos = std::fmax(maxPos, length(result.pose.p - (world.pose.p - trackerShift)));
			maxRot = std::fmax(maxRot, length(logRot(result.pose.q * conj(world.pose.q))));
			if (!zeroVelocities) {
				maxVel = std::fmax(maxVel, length(result.vel - (world.vel - mounted(trackerMount, t).vel)));
				maxAngVel = std::fmax(maxAngVel, length(result.angVel - world.angVel));
			}
		}
		if (zeroVelocities) {
			maxVel = std::fmax(maxVel, length(toVec3(out.vecVelocity)));
			maxAngVel = std::fmax(maxAngVel, length(toVec3(out.vecAngularVelocity)));
		}
	}
	std::printf("rotation=%d zeroVel=%d: max residual pos %.3g m, rot %.3g rad, vel %.3g m/s, angVel %.3g rad/s\n",
	            compensateRotation, zeroVelocities, maxPos, maxRot, maxVel, maxAngVel);
	CHECK(maxPos < 1e-6, "position residual %.3g", maxPos);
	CHECK(maxRot < 1e-6, "rotation residual %.3g", maxRot);
	CHECK(maxVel < 1e-4, "velocity residual %.3g", maxVel);
	CHECK(maxAngVel < 1e-4, "angular velocity residual %.3g", maxAngVel);
}

int main() {
	// Conversion sanity: clamping of absurd time offsets and NaN rejection.
	vr::DriverPose_t p{};
	p.qRotation = {1, 0, 0, 0};
	p.qWorldFromDriverRotation = {1, 0, 0, 0};
	p.poseTimeOffset = -5.0;
	CHECK(std::fabs(toKinematics(p, 10.0).time - 9.9) < 1e-12, "time offset clamp");
	CHECK(isUsable(p), "finite pose usable");
	p.vecPosition[1] = std::nan("");
	CHECK(!isUsable(p), "NaN pose rejected");

	runScenario(true, false);
	runScenario(true, true);
	runScenario(false, false);

	if (g_failures) {
		std::printf("%d check(s) failed\n", g_failures);
		return 1;
	}
	std::printf("all driver pose tests passed\n");
	return 0;
}
