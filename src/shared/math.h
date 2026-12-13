// Minimal double-precision rigid-body math. Header-only, no dependencies.
// Conventions: right-handed, +X right, +Y up, -Z forward (same as OpenVR).
// compose(a, b) applies b first, then a (i.e. matrix product A*B).
#pragma once
#include <cmath>

namespace ovrmc {

constexpr double kPi = 3.14159265358979323846;
constexpr double kDegToRad = kPi / 180.0;
constexpr double kRadToDeg = 180.0 / kPi;

struct Vec3 {
	double x = 0, y = 0, z = 0;
	constexpr Vec3() = default;
	constexpr Vec3(double x_, double y_, double z_) : x(x_), y(y_), z(z_) {}
	constexpr Vec3 operator+(const Vec3& o) const { return {x + o.x, y + o.y, z + o.z}; }
	constexpr Vec3 operator-(const Vec3& o) const { return {x - o.x, y - o.y, z - o.z}; }
	constexpr Vec3 operator-() const { return {-x, -y, -z}; }
	constexpr Vec3 operator*(double s) const { return {x * s, y * s, z * s}; }
	Vec3& operator+=(const Vec3& o) { x += o.x; y += o.y; z += o.z; return *this; }
	Vec3& operator-=(const Vec3& o) { x -= o.x; y -= o.y; z -= o.z; return *this; }
};

constexpr double dot(const Vec3& a, const Vec3& b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
constexpr Vec3 cross(const Vec3& a, const Vec3& b) {
	return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
inline double length(const Vec3& a) { return std::sqrt(dot(a, a)); }
constexpr Vec3 lerp(const Vec3& a, const Vec3& b, double t) { return a + (b - a) * t; }
inline bool isFinite(const Vec3& a) { return std::isfinite(a.x) && std::isfinite(a.y) && std::isfinite(a.z); }

struct Quat {
	double w = 1, x = 0, y = 0, z = 0;
	constexpr Quat() = default;
	constexpr Quat(double w_, double x_, double y_, double z_) : w(w_), x(x_), y(y_), z(z_) {}
	// Hamilton product: (a*b) rotates by b first, then a.
	constexpr Quat operator*(const Quat& o) const {
		return {w * o.w - x * o.x - y * o.y - z * o.z,
		        w * o.x + x * o.w + y * o.z - z * o.y,
		        w * o.y - x * o.z + y * o.w + z * o.x,
		        w * o.z + x * o.y - y * o.x + z * o.w};
	}
};

constexpr Quat conj(const Quat& q) { return {q.w, -q.x, -q.y, -q.z}; }
constexpr double dot(const Quat& a, const Quat& b) { return a.w * b.w + a.x * b.x + a.y * b.y + a.z * b.z; }
inline bool isFinite(const Quat& q) {
	return std::isfinite(q.w) && std::isfinite(q.x) && std::isfinite(q.y) && std::isfinite(q.z);
}
inline Quat normalize(const Quat& q) {
	const double n = std::sqrt(dot(q, q));
	if (!(n > 1e-12) || !std::isfinite(n)) return {};
	const double s = 1.0 / n;
	return {q.w * s, q.x * s, q.y * s, q.z * s};
}

// Rotate vector by unit quaternion.
constexpr Vec3 rotate(const Quat& q, const Vec3& v) {
	const Vec3 u{q.x, q.y, q.z};
	const Vec3 t = cross(u, v) * 2.0;
	return v + t * q.w + cross(u, t);
}

// Rotation of `angle` radians about unit `axis`.
inline Quat fromAxisAngle(const Vec3& axis, double angle) {
	const double s = std::sin(angle * 0.5);
	return {std::cos(angle * 0.5), axis.x * s, axis.y * s, axis.z * s};
}

// Rotation vector (axis * angle) -> quaternion.
inline Quat expRot(const Vec3& rv) {
	const double a = length(rv);
	if (a < 1e-9) return normalize(Quat{1, rv.x * 0.5, rv.y * 0.5, rv.z * 0.5});
	return fromAxisAngle(rv * (1.0 / a), a);
}

// Quaternion -> rotation vector (shortest arc, angle in [0, pi]).
inline Vec3 logRot(const Quat& qIn) {
	Quat q = qIn;
	if (q.w < 0) q = {-q.w, -q.x, -q.y, -q.z};
	const double s = std::sqrt(q.x * q.x + q.y * q.y + q.z * q.z);
	if (s < 1e-9) return {q.x * 2, q.y * 2, q.z * 2};
	const double a = 2.0 * std::atan2(s, q.w);
	return Vec3{q.x, q.y, q.z} * (a / s);
}

// Shortest-path spherical interpolation, t=0 -> a, t=1 -> b.
inline Quat slerp(const Quat& a, const Quat& bIn, double t) {
	Quat b = bIn;
	double d = dot(a, b);
	if (d < 0) { b = {-b.w, -b.x, -b.y, -b.z}; d = -d; }
	if (d > 0.9995) {
		return normalize(Quat{a.w + (b.w - a.w) * t, a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t, a.z + (b.z - a.z) * t});
	}
	const double th = std::acos(d);
	const double s = std::sin(th);
	const double wa = std::sin((1 - t) * th) / s, wb = std::sin(t * th) / s;
	return {a.w * wa + b.w * wb, a.x * wa + b.x * wb, a.y * wa + b.y * wb, a.z * wa + b.z * wb};
}

// Euler angles in radians: yaw about +Y, pitch about +X, roll about +Z.
// q = Ry(yaw) * Rx(pitch) * Rz(roll)  (roll applied first).
struct Euler { double pitch = 0, yaw = 0, roll = 0; };

inline Quat fromEuler(const Euler& e) {
	return fromAxisAngle({0, 1, 0}, e.yaw) * fromAxisAngle({1, 0, 0}, e.pitch) * fromAxisAngle({0, 0, 1}, e.roll);
}

inline Euler toEuler(const Quat& q) {
	// Rotation matrix elements for R = Ry*Rx*Rz.
	const double m12 = 2 * (q.y * q.z - q.w * q.x);            // -sin(pitch)
	const double m02 = 2 * (q.x * q.z + q.w * q.y);            // sin(yaw)cos(pitch)
	const double m22 = 1 - 2 * (q.x * q.x + q.y * q.y);        // cos(yaw)cos(pitch)
	const double m10 = 2 * (q.x * q.y + q.w * q.z);            // cos(pitch)sin(roll)
	const double m11 = 1 - 2 * (q.x * q.x + q.z * q.z);        // cos(pitch)cos(roll)
	Euler e;
	const double sp = -m12;
	e.pitch = std::asin(sp > 1 ? 1 : (sp < -1 ? -1 : sp));
	if (std::fabs(sp) < 0.999999) {
		e.yaw = std::atan2(m02, m22);
		e.roll = std::atan2(m10, m11);
	} else { // gimbal lock: fold roll into yaw
		const double m00 = 1 - 2 * (q.y * q.y + q.z * q.z);
		const double m20 = 2 * (q.x * q.z - q.w * q.y);
		e.yaw = std::atan2(-m20, m00);
		e.roll = 0;
	}
	return e;
}

// Heading-only part of a rotation (rotation about +Y that keeps the forward direction's azimuth).
inline Quat yawOnly(const Quat& q) {
	const Vec3 f = rotate(q, {0, 0, -1});
	if (f.x * f.x + f.z * f.z < 1e-12) { // looking straight up/down: use the up vector instead
		const Vec3 u = rotate(q, {0, 1, 0});
		const Vec3 g = f.y > 0 ? -u : u;
		return fromAxisAngle({0, 1, 0}, std::atan2(-g.x, -g.z));
	}
	return fromAxisAngle({0, 1, 0}, std::atan2(-f.x, -f.z));
}

struct Pose {
	Vec3 p;
	Quat q;
};

// compose(a, b): apply b, then a.
constexpr Pose compose(const Pose& a, const Pose& b) { return {a.p + rotate(a.q, b.p), a.q * b.q}; }
constexpr Pose inverse(const Pose& a) {
	const Quat qi = conj(a.q);
	return {rotate(qi, -a.p), qi};
}
constexpr Vec3 transform(const Pose& a, const Vec3& v) { return a.p + rotate(a.q, v); }

} // namespace ovrmc
