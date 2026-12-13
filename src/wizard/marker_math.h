// Transform math for the in-VR pivot marker: where each overlay quad of an axis triad goes.
// Header-only, no OpenVR dependency (unit tested). Conventions as everywhere in this project and
// in OpenVR: right-handed, +X right, +Y up, -Z forward.
//
// An OpenVR overlay is a quad in its own XY plane, centred on its origin, `width` metres along its
// +X axis, visible from its +Z side. The returned 3x4 matrix is row-major like vr::HmdMatrix34_t:
// columns are the quad's X, Y, Z axes and its centre, expressed in the tracking universe.
#pragma once
#include <array>

#include "../shared/math.h"

namespace ovrmc::wizard {

using Mat34 = std::array<std::array<float, 4>, 3>;

inline Mat34 makeMat34(const Vec3& x, const Vec3& y, const Vec3& z, const Vec3& t) {
	Mat34 m;
	m[0] = {static_cast<float>(x.x), static_cast<float>(y.x), static_cast<float>(z.x), static_cast<float>(t.x)};
	m[1] = {static_cast<float>(x.y), static_cast<float>(y.y), static_cast<float>(z.y), static_cast<float>(t.y)};
	m[2] = {static_cast<float>(x.z), static_cast<float>(y.z), static_cast<float>(z.z), static_cast<float>(t.z)};
	return m;
}

// A thin quad lying along `localAxis` of `pose`, starting at the pose's origin and `length` long.
// `localUp` (perpendicular to localAxis) is the quad's narrow direction; its normal is axis x up.
inline Mat34 axisQuad(const Pose& pose, const Vec3& localAxis, const Vec3& localUp, double length) {
	const Vec3 a = rotate(pose.q, localAxis), u = rotate(pose.q, localUp);
	return makeMat34(a, u, cross(a, u), pose.p + a * (length * 0.5));
}

struct AxisQuad {
	int axis;      // 0 = right (+X, red), 1 = up (+Y, green), 2 = forward (-Z, blue)
	Vec3 direction, up;
};
// Two perpendicular quads per axis so the triad can be seen from any side.
inline constexpr AxisQuad kTriadQuads[6] = {
	{0, {1, 0, 0}, {0, 1, 0}},  {0, {1, 0, 0}, {0, 0, 1}},
	{1, {0, 1, 0}, {0, 0, 1}},  {1, {0, 1, 0}, {1, 0, 0}},
	{2, {0, 0, -1}, {0, 1, 0}}, {2, {0, 0, -1}, {1, 0, 0}},
};

// An upright quad at `position` turned (about the vertical only) to face `eye`.
inline Mat34 billboard(const Vec3& position, const Vec3& eye) {
	Vec3 z{eye.x - position.x, 0, eye.z - position.z};
	const double n = length(z);
	z = n > 1e-6 ? z * (1.0 / n) : Vec3{0, 0, 1};
	const Vec3 y{0, 1, 0};
	return makeMat34(cross(y, z), y, z, position);
}

} // namespace ovrmc::wizard
