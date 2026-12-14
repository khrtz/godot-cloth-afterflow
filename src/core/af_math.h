// Small vector / quaternion / rigid transform types for the solver core.
// The core does not use any engine type: the Godot layer copies poses into these once per frame.
#pragma once

#include <cmath>
#include <cstdint>

namespace af {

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

// Rotation whose basis columns are the orthonormal right-handed x, y, z.
inline Quat quat_from_basis(const Vec3 &x, const Vec3 &y, const Vec3 &z) {
	const float tr = x.x + y.y + z.z;
	Quat q;
	if (tr > 0.0f) {
		const float s = std::sqrt(tr + 1.0f) * 2.0f;
		q = Quat((y.z - z.y) / s, (z.x - x.z) / s, (x.y - y.x) / s, 0.25f * s);
	} else if (x.x > y.y && x.x > z.z) {
		const float s = std::sqrt(1.0f + x.x - y.y - z.z) * 2.0f;
		q = Quat(0.25f * s, (y.x + x.y) / s, (z.x + x.z) / s, (y.z - z.y) / s);
	} else if (y.y > z.z) {
		const float s = std::sqrt(1.0f + y.y - x.x - z.z) * 2.0f;
		q = Quat((y.x + x.y) / s, 0.25f * s, (z.y + y.z) / s, (z.x - x.z) / s);
	} else {
		const float s = std::sqrt(1.0f + z.z - x.x - y.y) * 2.0f;
		q = Quat((z.x + x.z) / s, (z.y + y.z) / s, 0.25f * s, (x.y - y.x) / s);
	}
	return normalized(q);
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

// Signed dihedral angle of two triangles hinged on the edge x3 -> x4, with wings x1 (triangle x1 x3 x4)
// and x2 (triangle x2 x4 x3): 0 when flat, the sign says which way the hinge folds. g1..g4 get the
// gradient of the angle with respect to each point (Bridson et al. 2003, "Simulation of clothing with
// folds and wrinkles"). Returns false for a degenerate hinge (a triangle with no area).
inline bool dihedral_angle(const Vec3 &x1, const Vec3 &x2, const Vec3 &x3, const Vec3 &x4, float &theta, Vec3 &g1,
		Vec3 &g2, Vec3 &g3, Vec3 &g4) {
	const Vec3 e = x4 - x3;
	const float el = length(e);
	const Vec3 n1 = cross(x1 - x3, x1 - x4);
	const Vec3 n2 = cross(x2 - x4, x2 - x3);
	const float n1l2 = length_sq(n1);
	const float n2l2 = length_sq(n2);
	if (el < 1e-7f || n1l2 < 1e-14f || n2l2 < 1e-14f) {
		return false;
	}
	const Vec3 en = e / el;
	const Vec3 m1 = n1 / std::sqrt(n1l2);
	const Vec3 m2 = n2 / std::sqrt(n2l2);
	theta = std::atan2(dot(cross(m1, m2), en), dot(m1, m2));
	const Vec3 a1 = n1 / n1l2;
	const Vec3 a2 = n2 / n2l2;
	g1 = a1 * -el;
	g2 = a2 * -el;
	g3 = a1 * (-dot(x1 - x4, e) / el) + a2 * (-dot(x2 - x4, e) / el);
	g4 = a1 * (dot(x1 - x3, e) / el) + a2 * (dot(x2 - x3, e) / el);
	return true;
}

} // namespace af
