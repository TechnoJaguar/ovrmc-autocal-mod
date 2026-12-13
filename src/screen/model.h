// Screen-correction model. Pure math: no I/O, no threads, no Qt.
//
// Frames. "COR frame": origin at the rig's centre of rotation, +X right, +Y up, -Z forward, fixed
// in the room (= VirtualTracker::rigPose's frame). The rig pose in it is (R, t).
//   L : eye point relative to the COR, in the rig (metres); at neutral also in the room
//   d : eye displacement relative to the fixed screens,  d = t + (R - I) L
// Head pose relative to the car, as head-tracking APIs expect it:
//   rotation    R^-1
//   translation R^-1 (-d)
// Composed with the car pose (R, t) this leaves the virtual camera at the neutral eye point with
// the room's orientation, i.e. the virtual cockpit moves on screen exactly like the physical one.
//
// Output convention = opentrack's (identical to what opentrack's SteamVR tracker would report for
// a headset moving like this head pose):
//   TX = -x * 100, TY = y * 100, TZ = z * 100                       [cm]
//   yaw = atan2(M20, M00), pitch = atan2(-M12, M11), roll = asin(M10) [deg]
// i.e. TX + = left, TY + = up, TZ + = back; yaw + = right, pitch + = up, roll + = tilt left.
#pragma once
#include <array>
#include <deque>
#include <utility>
#include "../shared/math.h"
#include "../shared/settings.h"
#include "filters.h"
#include "profile.h"
#include "spline.h"

namespace ovrmc::screen {

// Eye point relative to the COR in the COR frame (metres), from the profile (base + trim).
Vec3 leverArm(const GeometrySettings& g);
// Inverse of Compensator's neutral COR placement: with the headset standing in for the eye point,
// COR = hmd.p + Ry(hmdYaw) * c and COR.q = Ry(hmdYaw + offsetYaw), c = (right, -down, -forward)/100,
// hence L = Ry(-offsetYaw) * (-c).
Vec3 leverArmFromTracker(const TrackerSettings& ts);
// Stores a COR-frame lever arm (metres) as the profile's forward/up/right centimetres; clears the trim.
void setLeverArm(GeometrySettings& g, const Vec3& leverMetres, bool fromVr);
// Distance (same unit as width) at which a screen of that width subtends the game's horizontal
// FOV: D_g = width / (2 tan(fov / 2)). 0 when unknown.
double gameScreenDistance(double screenWidth, double gameFovDeg);
// Physically correct horizontal FOV for a screen of that width seen from that distance (degrees).
double physicalFov(double screenWidth, double eyeDistance);
// Arc length of a curved screen from its straight edge-to-edge width and radius (same unit).
// Falls back to the chord when the radius is unknown or too small for that chord.
double curvedArcWidth(double chord, double radius);

// What the screen layout means for the game camera. All lengths in cm, angles in degrees, 0 = unknown.
// Pixels are spread evenly over the screen surface, so near the centre of the view the game image is
// life size when the physical size its FOV value spans (`fovExtent`), seen from the eye distance,
// subtends exactly that FOV.
struct ScreenView {
	double fovExtent = 0;    // physical size the game's FOV value spans (width, arc, total width or height)
	double gameDistance = 0; // D_g: eye distance at which the game image is life size at the centre
	double correctFov = 0;   // the game FOV value (of the profile's FovType) that is life size here
	double coverage = 0;     // horizontal angle all screens together cover from the eye
	double scale = 0;        // eyeDistance / gameDistance: on-screen motion relative to life size
};
ScreenView screenView(const GeometrySettings& g);

// The physically correct head pose for a rig pose (before any user factor), plus the eye
// displacement it was derived from.
struct HeadPose {
	Vec3 eyeDisplacement; // d, metres, COR frame
	Quat rotation;        // R^-1
	Vec3 translation;     // R^-1 (-d), metres, car frame
	Axes axes{};          // opentrack convention (cm / degrees)
};
HeadPose headPoseFor(const Pose& rig, const Vec3& lever);
// opentrack-convention axes for an arbitrary head pose (rotation + translation in metres).
Axes toOpentrackAxes(const Quat& rotation, const Vec3& translation);

// Telemetry conditioning as in the driver: multiply by gain, positive latency = delay line.
class TelemetryConditioner {
public:
	void configure(const Dof& gain, double latency);
	void reset();
	// Returns true when `out` holds a (new or held) conditioned sample.
	bool push(const Dof& raw, double now, Dof& out);

private:
	Dof gain_{1, 1, 1, 1, 1, 1};
	double latency_ = 0;
	std::deque<std::pair<double, Dof>> line_;
	Dof held_{};
	bool haveHeld_ = false;
};

// Synthetic input ("Overwrite"): one axis, after a countdown.
struct TestSignal {
	enum class Target { Rig, Output };
	enum class Shape { Pulse, Sine };
	Target target = Target::Rig;
	Shape shape = Shape::Pulse;
	int axis = kPitch;        // Rig: DofIndex; Output: AxisIndex
	double amplitude = 5.0;   // Rig: mm / degrees; Output: cm / degrees
	double period = 4.0;      // seconds per cycle
	double countdown = 3.0;   // seconds before the signal starts
	double duration = 20.0;   // seconds of signal; <= 0 = until stopped
	// Value at `t` seconds after start. *remaining = countdown left (0 once running);
	// *finished = the duration has elapsed.
	double value(double t, double* remaining = nullptr, bool* finished = nullptr) const;
};

struct ModelOutput {
	Pose rig;             // rig pose in the COR frame
	Vec3 eyeDisplacement; // d (metres)
	Axes physical{};      // physically correct head pose (opentrack convention)
	Axes mixed{};         // after factors and translation->rotation mixing
	Axes curveInput{};    // per output axis: after source remap, centre, invert-pre and filter
	Axes output{};        // final
};

class Model {
public:
	Model();
	void configure(const Profile& profile);
	// The next step() captures its (pre-filter) pose as neutral.
	void centre();
	void clearCentre();
	Axes centreOffset() const { return centre_; }
	// dof: conditioned telemetry. dt: seconds since the previous step.
	ModelOutput step(TrackerType type, const Dof& dof, double dt);

	const Profile& profile() const { return p_; }

private:
	Profile p_;
	Vec3 lever_;
	std::array<Spline, 6> main_, alt_;
	Filter filter_;
	Axes centre_{};
	bool centrePending_ = false;
};

} // namespace ovrmc::screen
