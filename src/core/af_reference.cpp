#include "af_reference.h"

#include <algorithm>
#include <cmath>

namespace af {

namespace {

constexpr float kTwoPi = 6.28318530717959f;

Vec3 perpendicular_part(const Vec3 &v, const Vec3 &axis) {
	return v - axis * dot(v, axis);
}

} // namespace

void Reference::build(const std::vector<Vec3> &rest, int columns, int rows, bool closed, const Vec3 &rest_down) {
	build(rest, std::vector<int>(size_t(std::max(columns, 0)), rows), closed, rest_down);
}

void Reference::build(const std::vector<Vec3> &rest, const std::vector<int> &rows, bool closed, const Vec3 &rest_down) {
	const int columns = int(rows.size());
	rows_ = rows;
	closed_ = closed;
	first_.assign(size_t(columns), 0);
	max_rows_ = 0;
	int n = 0;
	for (int c = 0; c < columns; c++) {
		first_[size_t(c)] = n;
		n += rows[size_t(c)];
		max_rows_ = std::max(max_rows_, rows[size_t(c)]);
	}
	x_.assign(size_t(n), Vec3());
	n_.assign(size_t(n), Vec3());
	theta_.assign(size_t(n), 0.0f);
	len_.assign(size_t(n), 0.0f);
	theta_rest_.assign(size_t(n), 0.0f);
	down_rest_.assign(size_t(n), 0.0f);
	out_rest_d_.assign(size_t(n), 0.0f);
	hoop_rest_.assign(size_t(n), 0.0f);
	sag_c2_.assign(size_t(n), 0.0f);
	out_rest_.assign(size_t(columns), Vec3());
	out_w_.assign(size_t(columns), Vec3());
	axis_rest_ = normalized(rest_down, Vec3(0.0f, -1.0f, 0.0f));
	Vec3 centre;
	for (int c = 0; c < columns; c++) {
		centre += rest[size_t(index(c, 0))];
	}
	centre = centre / float(std::max(columns, 1));
	for (int c = 0; c < columns; c++) {
		// the column's radial plane: the axis and the column's own outward lean (its root's side when it
		// hangs straight down)
		const int last = rows_[size_t(c)] - 1;
		const Vec3 lean = perpendicular_part(rest[size_t(index(c, last))] - rest[size_t(index(c, 0))], axis_rest_);
		const Vec3 side = perpendicular_part(rest[size_t(index(c, 0))] - centre, axis_rest_);
		out_rest_[size_t(c)] = length_sq(lean) > 1e-8f ? normalized(lean) : normalized(side, any_perpendicular(axis_rest_));
		const Vec3 &o = out_rest_[size_t(c)];
		for (int r = 1; r <= last; r++) {
			const size_t i = size_t(index(c, r));
			const Vec3 d = rest[i] - rest[size_t(index(c, r - 1))];
			len_[i] = length(d);
			theta_rest_[i] = std::atan2(dot(d, o), dot(d, axis_rest_));
			const Vec3 from_root = rest[i] - rest[size_t(index(c, 0))];
			down_rest_[i] = dot(from_root, axis_rest_);
			out_rest_d_[i] = dot(from_root, o);
		}
	}
	for (int c = 0; c < columns; c++) {
		const int c2 = next_column(c);
		for (int r = 0; c2 >= 0 && r < std::min(rows_[size_t(c)], rows_[size_t(c2)]); r++) {
			hoop_rest_[size_t(index(c, r))] = length(rest[size_t(index(c, r))] - rest[size_t(index(c2, r))]);
		}
	}
	// the longest edge at each particle: down to either side, and across to the nearest particle of each
	// neighbouring column (columns of different rows meet where they are nearest): the sag of an edge
	// over a round shape
	for (int c = 0; c < columns; c++) {
		const int nb[2] = { closed ? (c + columns - 1) % columns : c - 1, next_column(c) };
		for (int r = 0; r < rows_[size_t(c)]; r++) {
			const Vec3 &p = rest[size_t(index(c, r))];
			float e = 0.0f;
			for (int k = 0; k < 2; k++) {
				if (nb[k] < 0 || nb[k] == c) {
					continue;
				}
				float best = 1e30f;
				for (int r2 = 0; r2 < rows_[size_t(nb[k])]; r2++) {
					best = std::min(best, length(p - rest[size_t(index(nb[k], r2))]));
				}
				e = std::max(e, best);
			}
			e = std::max(e, len_[size_t(index(c, r))]);
			if (r + 1 < rows_[size_t(c)]) {
				e = std::max(e, len_[size_t(index(c, r + 1))]);
			}
			sag_c2_[size_t(index(c, r))] = e * e;
		}
	}
	// normals point away from the body: the sign the rest lattice gives
	x_ = rest;
	float s = 0.0f;
	for (int c = 0; c < columns; c++) {
		for (int r = 0; r < rows_[size_t(c)]; r++) {
			Vec3 across, dn;
			const int cl = closed ? (c + columns - 1) % columns : std::max(c - 1, 0);
			const int cr = closed ? (c + 1) % columns : std::min(c + 1, columns - 1);
			if (r < rows_[size_t(cl)] && r < rows_[size_t(cr)]) {
				across = rest[size_t(index(cr, r))] - rest[size_t(index(cl, r))];
			}
			dn = rest[size_t(index(c, std::min(r + 1, rows_[size_t(c)] - 1)))] - rest[size_t(index(c, std::max(r - 1, 0)))];
			s += dot(cross(across, dn), out_rest_[size_t(c)]);
		}
	}
	normal_sign_ = s < 0.0f ? -1.0f : 1.0f;
}

float Reference::shape_distance(const RefShape &sh, const Vec3 &p, float &radius) {
	const float t = closest_t_on_segment(sh.a, sh.b, p);
	radius = sh.ra + (sh.rb - sh.ra) * t;
	return length(p - lerp(sh.a, sh.b, t)) - radius;
}

float Reference::margin(int c, int r, float radius, const ReferenceSettings &s) const {
	return s.particle_radius + sag_c2_[size_t(index(c, r))] / (8.0f * std::max(radius, 0.02f));
}

// least of (distance - margin) over the shapes: < 0 = too close
float Reference::clearance(const Vec3 &p, int i, const RefShape *shapes, int shape_count, const ReferenceSettings &s) {
	float best = 1e30f;
	for (int k = 0; k < shape_count; k++) {
		float rad;
		const float d = shape_distance(shapes[k], p, rad) - (s.particle_radius + sag_c2_[size_t(i)] / (8.0f * std::max(rad, 0.02f)));
		best = std::min(best, d);
	}
	stats_.steps++;
	return best;
}

// The end of a segment of length len from o, at angle theta from u toward v, walks out along its circle
// until it clears the shapes. The clearance changes by at most len per radian along the circle (a
// distance changes no faster than the point moves), so a step of -clearance / len never passes the edge
// of the region it is in: the walk stops at the first place outside, not beyond it.
float Reference::swing_out(const Vec3 &o, float len, const Vec3 &u, const Vec3 &v, float theta, int i, const RefShape *shapes, int shape_count, const ReferenceSettings &s) {
	if (len <= 1e-6f) {
		return theta;
	}
	float th = theta;
	for (int k = 0; k < s.max_steps; k++) {
		const Vec3 p = o + (u * std::cos(th) + v * std::sin(th)) * len;
		const float d = clearance(p, i, shapes, shape_count, s);
		if (d >= 0.0f) {
			return th;
		}
		if (th >= s.max_angle) {
			break;
		}
		th = std::min(s.max_angle, th + (-d + 2e-5f) / len);
	}
	stats_.unresolved++;
	return th;
}

Vec3 Reference::place(int c, int r, float th, const Vec3 &u) const {
	return x_[size_t(index(c, r - 1))] + (u * std::cos(th) + out_w_[size_t(c)] * std::sin(th)) * len_[size_t(index(c, r))];
}

void Reference::update(const Xform &frame, const Vec3 *roots, const RefShape *shapes, int shape_count, const ReferenceSettings &s) {
	stats_ = ReferenceStats();
	const int columns = this->columns();
	const Vec3 a0 = frame.rot.rotate(axis_rest_);
	const Quat q = slerp(Quat(), rotation_between(a0, normalized(s.gravity_dir, Vec3(0.0f, -1.0f, 0.0f))), clampf(s.hang, 0.0f, 1.0f));
	const Vec3 u = normalized(q.rotate(a0));
	for (int c = 0; c < columns; c++) {
		out_w_[size_t(c)] = normalized(perpendicular_part(q.rotate(frame.rot.rotate(out_rest_[size_t(c)])), u), any_perpendicular(u));
		x_[size_t(index(c, 0))] = roots[c];
		theta_[size_t(index(c, 0))] = 0.0f;
	}
	for (int r = 1; r < max_rows_; r++) {
		// 3. each column's segment, swung out of the shapes
		for (int c = 0; c < columns; c++) {
			if (r >= rows_[size_t(c)]) {
				continue;
			}
			const size_t i = size_t(index(c, r));
			const Vec3 &o = x_[size_t(index(c, r - 1))];
			const Vec3 &v = out_w_[size_t(c)];
			float start = theta_rest_[i];
			if (s.toward_rest_place) {
				const Vec3 to = x_[size_t(index(c, 0))] + u * down_rest_[i] + v * out_rest_d_[i] - o;
				start = std::atan2(dot(to, v), dot(to, u));
			}
			theta_[i] = swing_out(o, len_[i], u, v, start, int(i), shapes, shape_count, s);
			x_[i] = place(c, r, theta_[i], u);
		}
		// 4. the row's hoop: the column lifted less goes on out to its neighbour
		for (int pass = 0; pass < s.hoop_passes; pass++) {
			bool changed = false;
			for (int c = 0; c < columns; c++) {
				const int c2 = next_column(c);
				if (c2 < 0 || r >= rows_[size_t(c)] || r >= rows_[size_t(c2)]) {
					continue;
				}
				const float lim = hoop_rest_[size_t(index(c, r))] * (1.0f + s.hoop_slack);
				if (length_sq(position(c, r) - position(c2, r)) <= lim * lim) {
					continue;
				}
				const int lo = lift(c, r) <= lift(c2, r) ? c : c2;
				const int hi = lo == c ? c2 : c;
				const size_t i = size_t(index(lo, r));
				const Vec3 &o = x_[size_t(index(lo, r - 1))];
				const Vec3 &v = out_w_[size_t(lo)];
				const float len = len_[i];
				// |o + len (u cos t + v sin t) - q|^2 <= lim^2  <=>  A cos t + B sin t <= K
				const Vec3 w = o - position(hi, r);
				const float A = dot(w, u), B = dot(w, v);
				const float R = std::sqrt(A * A + B * B);
				const float target = lim * (1.0f - 1e-5f);
				const float K = (target * target - length_sq(w) - len * len) / (2.0f * len);
				if (R < 1e-9f || K < -R) {
					continue; // no turn of this column in its plane comes that close
				}
				const float phi = std::atan2(B, A);
				const float alpha = std::acos(clampf(K / R, -1.0f, 1.0f));
				float delta = std::fmod(theta_[i] - phi, kTwoPi);
				if (delta < 0.0f) {
					delta += kTwoPi;
				}
				if (delta >= alpha) {
					continue; // further round than the near side: only a turn back inward would help
				}
				const float th = swing_out(o, len, u, v, std::min(s.max_angle, theta_[i] + (alpha - delta)), int(i), shapes, shape_count, s);
				if (th > theta_[i]) {
					theta_[i] = th;
					x_[i] = place(lo, r, th, u);
					changed = true;
				}
			}
			if (!changed) {
				break;
			}
		}
		for (int c = 0; c < columns; c++) {
			const int c2 = next_column(c);
			if (c2 < 0 || r >= rows_[size_t(c)] || r >= rows_[size_t(c2)]) {
				continue;
			}
			const float lim = hoop_rest_[size_t(index(c, r))] * (1.0f + s.hoop_slack);
			if (length_sq(position(c, r) - position(c2, r)) > lim * lim) {
				stats_.hoop_over++;
			}
		}
	}
	// 6. normals: across from the neighbours that reach the row (the column itself at an open end or
	// past a shorter neighbour), down from the rows above and below
	for (int c = 0; c < columns; c++) {
		int cl = closed_ ? (c + columns - 1) % columns : std::max(c - 1, 0);
		int cr = closed_ ? (c + 1) % columns : std::min(c + 1, columns - 1);
		for (int r = 0; r < rows_[size_t(c)]; r++) {
			const int a = r < rows_[size_t(cl)] ? cl : c;
			const int b = r < rows_[size_t(cr)] ? cr : c;
			const Vec3 across = position(b, r) - position(a, r);
			const Vec3 dn = position(c, std::min(r + 1, rows_[size_t(c)] - 1)) - position(c, std::max(r - 1, 0));
			n_[size_t(index(c, r))] = normalized(cross(across, dn) * normal_sign_, out_w_[size_t(c)]);
		}
	}
}

} // namespace af
