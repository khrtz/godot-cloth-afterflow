// Small vector / quaternion / rigid transform types for the solver core.
// The core does not use any engine type: the Godot layer copies poses into these once per frame.
#pragma once

#include <cmath>
#include <cstdint>

namespace sm {

struct Vec3 {
	float x = 0.0f, y = 0.0f, z = 0.0f;

	constexpr Vec3() = default;
	constexpr Vec3(float px, float py, float pz) : x(px), y(py), z(pz) {}

	constexpr Vec3 operator+(const Vec3 &o) const { return { x + o.x, y + o.y, z + o.z }; }
	constexpr Vec3 operator-(const Vec3 &o) const { return { x - o.x, y - o.y, z - o.z }; }
	constexpr Vec3 operator-() const { return { -x, -y, -z }; }
	constexpr Vec3 operator*(float s) const { return { x * s, y * s, z * s }; }
	constexpr Vec3 operator/(float s) const { return { x / s, y / s, z / s }; }
	Vec3 &operator+=(const Vec3 &o) { x += o.x; y += o.y; z += o.z; return *this; }
	Vec3 &operator-=(const Vec3 &o) { x -= o.x; y -= o.y; z -= o.z; return *this; }
	Vec3 &operator*=(float s) { x *= s; y *= s; z *= s; return *this; }
};

inline constexpr Vec3 operator*(float s, const Vec3 &v) { return v * s; }
inline constexpr float dot(const Vec3 &a, const Vec3 &b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline constexpr Vec3 cross(const Vec3 &a, const Vec3 &b) {
	return { a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x };
}
inline float length_sq(const Vec3 &v) { return dot(v, v); }
inline float length(const Vec3 &v) { return std::sqrt(dot(v, v)); }
inline Vec3 normalized(const Vec3 &v, const Vec3 &fallback = Vec3(0, 1, 0)) {
	const float l = length(v);
	return l > 1e-12f ? v / l : fallback;
}
inline Vec3 lerp(const Vec3 &a, const Vec3 &b, float t) { return a + (b - a) * t; }

// Any unit vector perpendicular to n.
inline Vec3 any_perpendicular(const Vec3 &n) {
	const Vec3 a = std::fabs(n.x) < 0.9f ? Vec3(1, 0, 0) : Vec3(0, 1, 0);
	return normalized(cross(n, a));
}

struct Quat {
	float x = 0.0f, y = 0.0f, z = 0.0f, w = 1.0f;

	constexpr Quat() = default;
	constexpr Quat(float px, float py, float pz, float pw) : x(px), y(py), z(pz), w(pw) {}

	static Quat from_axis_angle(const Vec3 &axis, float angle) {
		const Vec3 a = normalized(axis);
		const float s = std::sin(angle * 0.5f);
		return { a.x * s, a.y * s, a.z * s, std::cos(angle * 0.5f) };
	}

	Quat operator*(const Quat &q) const {
		return { w * q.x + x * q.w + y * q.z - z * q.y,
			w * q.y - x * q.z + y * q.w + z * q.x,
			w * q.z + x * q.y - y * q.x + z * q.w,
			w * q.w - x * q.x - y * q.y - z * q.z };
	}
	Vec3 rotate(const Vec3 &v) const {
		const Vec3 u(x, y, z);
		const Vec3 t = cross(u, v) * 2.0f;
		return v + t * w + cross(u, t);
	}
	Quat inverse() const { return { -x, -y, -z, w }; } // unit quaternions only
	float angle() const {
		const float c = std::fabs(w) > 1.0f ? 1.0f : std::fabs(w);
		return 2.0f * std::acos(c);
	}
	// Rotation axis (unit) of the shortest-way rotation; any unit axis for identity.
	Vec3 axis() const {
		const Vec3 v = w < 0.0f ? Vec3(-x, -y, -z) : Vec3(x, y, z);
		return normalized(v, Vec3(0, 1, 0));
	}
};

inline Quat normalized(const Quat &q) {
	const float l = std::sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
	if (l < 1e-12f) {
		return Quat();
	}
	return { q.x / l, q.y / l, q.z / l, q.w / l };
}

// Smallest rotation that turns unit vector a into unit vector b.
inline Quat rotation_between(const Vec3 &a, const Vec3 &b) {
	const float d = dot(a, b);
	if (d < -0.999999f) {
		return Quat::from_axis_angle(any_perpendicular(a), 3.14159265358979f);
	}
	const Vec3 c = cross(a, b);
	return normalized(Quat(c.x, c.y, c.z, 1.0f + d));
}

inline Quat slerp(const Quat &a, Quat b, float t) {
	float c = a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w;
	if (c < 0.0f) {
		b = { -b.x, -b.y, -b.z, -b.w };
		c = -c;
	}
	if (c > 0.9995f) {
		return normalized(Quat(a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t, a.z + (b.z - a.z) * t, a.w + (b.w - a.w) * t));
	}
	const float th = std::acos(c);
	const float s = std::sin(th);
	const float wa = std::sin((1.0f - t) * th) / s;
	const float wb = std::sin(t * th) / s;
	return { a.x * wa + b.x * wb, a.y * wa + b.y * wb, a.z * wa + b.z * wb, a.w * wa + b.w * wb };
}

// Rigid transform: p' = rot * p + pos.
struct Xform {
	Quat rot;
	Vec3 pos;

	Vec3 operator*(const Vec3 &p) const { return rot.rotate(p) + pos; }
	Xform operator*(const Xform &o) const { return { rot * o.rot, rot.rotate(o.pos) + pos }; }
	Xform inverse() const {
		const Quat ir = rot.inverse();
		return { ir, ir.rotate(-pos) };
	}
};

inline Xform interpolate(const Xform &a, const Xform &b, float t) {
	return { slerp(a.rot, b.rot, t), lerp(a.pos, b.pos, t) };
}

inline float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

// Closest point on segment [a, b] to p, returned as the parameter t in [0, 1].
inline float closest_t_on_segment(const Vec3 &a, const Vec3 &b, const Vec3 &p) {
	const Vec3 ab = b - a;
	const float l2 = length_sq(ab);
	if (l2 < 1e-12f) {
		return 0.0f;
	}
	return clampf(dot(p - a, ab) / l2, 0.0f, 1.0f);
}

// Closest points between segments [p0, p1] and [q0, q1]; returns parameters s (on p) and t (on q).
void closest_segment_segment(const Vec3 &p0, const Vec3 &p1, const Vec3 &q0, const Vec3 &q1, float &s, float &t);

} // namespace sm
