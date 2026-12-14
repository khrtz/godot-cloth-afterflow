#include "af_reference.h"

#include <algorithm>
#include <cmath>

namespace af {

namespace {

Vec3 perpendicular_part(const Vec3 &v, const Vec3 &axis) {
	return v - axis * dot(v, axis);
}

// distance from p to the segment a-b, less the shape's largest radius (a bound below the true clearance)
float rough_distance(const RefShape &sh, const Vec3 &p) {
	const float t = closest_t_on_segment(sh.a, sh.b, p);
	return length(p - lerp(sh.a, sh.b, t)) - std::max(sh.ra, sh.rb);
}

} // namespace

void Reference::build(const std::vector<Vec3> &rest, int columns, int rows, bool closed, const Vec3 &rest_down, const std::vector<float> &hoop_open) {
	build(rest, std::vector<int>(size_t(std::max(columns, 0)), rows), closed, rest_down, hoop_open);
}

void Reference::build(const std::vector<Vec3> &rest, const std::vector<int> &rows, bool closed, const Vec3 &rest_down, const std::vector<float> &hoop_open) {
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
	hoop_open_.assign(size_t(n), 0.0f);
	diag_rest_.assign(size_t(n), 0.0f);
	sag_c2_.assign(size_t(n), 0.0f);
	cand_first_.assign(size_t(n), 0);
	cand_count_.assign(size_t(n), 0);
	out_rest_.assign(size_t(columns), Vec3());
	out_w_.assign(size_t(columns), Vec3());
	acc_.assign(size_t(columns), Vec3());
	acc_n_.assign(size_t(columns), 0);
	col_first_.assign(size_t(columns), 0);
	col_count_.assign(size_t(columns), 0);
	for (size_t i = 0; i < hoop_open.size() && i < size_t(n); i++) {
		hoop_open_[i] = hoop_open[i];
	}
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
			if (r >= 1) {
				diag_rest_[size_t(index(c, r))] = std::max(length(rest[size_t(index(c, r - 1))] - rest[size_t(index(c2, r))]),
						length(rest[size_t(index(c2, r - 1))] - rest[size_t(index(c, r))]));
			}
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

// The tapered capsule is the union of the spheres along a-b (radius ra at a to rb at b). Of those, p is
// nearest (least |p - c(t)| - r(t)) the one whose centre's direction to p makes the angle asin((ra - rb) / L)
// with the normal to the axis: at axial place y and distance x from the axis, t = (y - x s / sqrt(1 - s^2)) / L
// with s = (ra - rb) / L, clamped to [0, 1] (|p - c(t)| - r(t) is convex in t). One sphere holding the
// other (|ra - rb| >= L): the larger.
float Reference::round_cone_t(const RefShape &sh, const Vec3 &p) {
	const Vec3 ab = sh.b - sh.a;
	const float L = length(ab);
	const float s = L > 1e-9f ? (sh.ra - sh.rb) / L : 0.0f;
	if (L <= 1e-9f || std::fabs(s) >= 1.0f) {
		return sh.ra >= sh.rb ? 0.0f : 1.0f;
	}
	const Vec3 e = ab / L;
	const float y = dot(p - sh.a, e);
	const float x = length(perpendicular_part(p - sh.a, e));
	return std::clamp((y - x * s / std::sqrt(1.0f - s * s)) / L, 0.0f, 1.0f);
}

float Reference::shape_distance(const RefShape &sh, const Vec3 &p, float &radius) {
	const float t = round_cone_t(sh, p);
	radius = sh.ra + (sh.rb - sh.ra) * t;
	return length(p - lerp(sh.a, sh.b, t)) - radius;
}

// The X out from the root past which the column's segment at X (depth 0 to sqrt(s^2 - X^2)) misses the
// disk (centre ax out, yc down; radius r): the outermost X at which it meets it. Where the segment meets
// the disk changes only where its lower end, on the circle of radius s round the root, crosses the disk's
// upper edge (the side toward the root), where the segment leaves the disk's side (X = ax + r), or where
// the disk's top leaves the root's depth (a disk above the root). Out of the disk's centre line the
// meeting only shrinks as X grows (the segment shortens, the chord of the disk narrows), so: met at
// max(ax, 0) -> the first of those edges past it; else the outermost crossing inward of the centre line
// (inward of it the segment is longer and reaches the disk's top). -1e30: met nowhere. Past s: the
// column cannot get out of the disk.
float Reference::disk_reach(float ax, float yc, float r, float s) {
	if (ax + r <= 0.0f || yc + r <= 0.0f || yc - r >= s) {
		return -1e30f;
	}
	float xi[2];
	int ni = 0;
	const float D2 = ax * ax + yc * yc, D = std::sqrt(D2);
	if (D > 1e-9f && D <= s + r && D >= std::fabs(s - r)) {
		const float a = (s * s - r * r + D2) / (2.0f * D), h = std::sqrt(std::max(0.0f, s * s - a * a));
		const float px = a * ax / D, py = a * yc / D, qx = -yc / D, qy = ax / D;
		for (int k = -1; k <= 1; k += 2) {
			const float x = px + float(k) * h * qx, y = py + float(k) * h * qy;
			if (x >= 0.0f && y >= 0.0f && y <= yc) {
				xi[ni++] = x;
			}
		}
	}
	// (a disk centred past the column's reach is met there, at X = s, or inward of it)
	const float x0 = std::min(std::max(ax, 0.0f), s);
	const float dx = x0 - ax;
	bool met = false;
	if (dx * dx < r * r) {
		const float h = std::sqrt(r * r - dx * dx);
		met = yc + h >= 0.0f && yc - h <= std::sqrt(std::max(0.0f, s * s - x0 * x0));
	}
	if (met) {
		float x = ax + r;
		if (yc < 0.0f) {
			x = std::min(x, ax + std::sqrt(std::max(0.0f, r * r - yc * yc)));
		}
		for (int k = 0; k < ni; k++) {
			if (xi[k] >= x0) {
				x = std::min(x, xi[k]);
			}
		}
		return x;
	}
	float best = -1e30f;
	for (int k = 0; k < ni; k++) {
		if (xi[k] < x0) {
			best = std::max(best, xi[k]);
		}
	}
	return best;
}

float Reference::least_reach(const RefShape &sh, const Vec3 &o, const Vec3 &u, const Vec3 &v, float s, float a, float b) {
	const Vec3 w = normalized(cross(v, u), any_perpendicular(u));
	const float rmin = std::max(std::min(sh.ra, sh.rb), 1e-3f);
	const float len = length(sh.b - sh.a);
	const float step = 0.5f * rmin;
	const int n = len > 1e-6f ? int(std::ceil(len / step)) + 1 : 1;
	const float dent = rmin - std::sqrt(std::max(0.0f, rmin * rmin - 0.25f * step * step));
	float best = -1e30f;
	for (int k = 0; k < n; k++) {
		const float t = n > 1 ? float(k) / float(n - 1) : 0.0f;
		const Vec3 c = lerp(sh.a, sh.b, t) - o;
		const float r0 = sh.ra + (sh.rb - sh.ra) * t;
		const float R = r0 + a + b / std::max(r0, 0.02f) + dent;
		const float d = dot(c, w);
		if (std::fabs(d) < R) {
			best = std::max(best, disk_reach(dot(c, v), dot(c, u), std::sqrt(R * R - d * d), s));
		}
	}
	return best;
}

float Reference::margin(int c, int r, float radius, const ReferenceSettings &s) const {
	return s.particle_radius + sag_c2_[size_t(index(c, r))] / (8.0f * std::max(radius, 0.02f));
}

float Reference::hoop_limit(int c, int r, const ReferenceSettings &s) const {
	const size_t i = size_t(index(c, r));
	return hoop_rest_[i] * (hoop_open_[i] > 0.0f ? hoop_open_[i] : 1.0f + s.hoop_slack);
}

// Both rows' pleats open and the cell not sheared: an isosceles trapezoid of parallel sides a and b and
// legs L1, L2, whose diagonals are sqrt(L1 L2 + a b) (Ptolemy). Never less than the cell's own rest diagonal.
float Reference::diag_limit(int c, int r, const ReferenceSettings &s) const {
	const int c2 = next_column(c);
	const float a = hoop_limit(c, r - 1, s), b = hoop_limit(c, r, s);
	const float l1 = len_[size_t(index(c, r))], l2 = len_[size_t(index(c2, r))];
	return std::max(std::sqrt(l1 * l2 + a * b), diag_rest_[size_t(index(c, r))]);
}

float Reference::clearance(const Vec3 &p, int i, const RefShape *shapes, const ReferenceSettings &s, int *worst) {
	float best = 1e30f;
	const int *k = cand_.data() + cand_first_[size_t(i)];
	for (int j = 0; j < cand_count_[size_t(i)]; j++) {
		// (the distance first: it sets the radius the margin is taken at)
		float rad = 0.0f;
		const float dist = shape_distance(shapes[k[j]], p, rad);
		const float d = dist - (s.particle_radius + sag_c2_[size_t(i)] / (8.0f * std::max(rad, 0.02f)));
		if (d < best) {
			best = d;
			if (worst != nullptr) {
				*worst = k[j];
			}
		}
	}
	stats_.steps++;
	return best;
}

// The shapes the sphere of particle i (round the particle above, its rest length) comes within its margin
// of, out of those its column can reach at all. The margin is at most the particle's radius plus the sag
// over the thinnest shape the margin allows for (2 cm).
void Reference::gather_candidates(int c, int r, const RefShape *shapes, const ReferenceSettings &s) {
	const size_t i = size_t(index(c, r));
	const Vec3 &o = x_[size_t(index(c, r - 1))];
	const float reach = len_[i] + s.particle_radius + sag_c2_[i] / (8.0f * 0.02f);
	cand_first_[i] = int(cand_.size());
	for (int j = col_first_[size_t(c)]; j < col_first_[size_t(c)] + col_count_[size_t(c)]; j++) {
		if (rough_distance(shapes[column_cand_[size_t(j)]], o) <= reach) {
			cand_.push_back(column_cand_[size_t(j)]);
		}
	}
	cand_count_[i] = int(cand_.size()) - cand_first_[i];
}

// The end of a segment of length len from o, at angle theta from u toward v, walks out along its circle
// until it clears the shapes. The clearance changes by at most len per radian along the circle (a
// distance changes no faster than the point moves), so a step of -clearance / len never passes the edge
// of the region it is in: the walk stops at the first place outside, not beyond it.
float Reference::swing_out(const Vec3 &o, float len, const Vec3 &u, const Vec3 &v, float theta, int i, const RefShape *shapes, const ReferenceSettings &s) {
	if (len <= 1e-6f || cand_count_[size_t(i)] == 0) {
		return theta;
	}
	float th = theta;
	for (int k = 0; k < s.max_steps; k++) {
		const Vec3 p = o + (u * std::cos(th) + v * std::sin(th)) * len;
		const float d = clearance(p, i, shapes, s);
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

// The same walk over the sphere: toward the deepest shape's outward normal, as seen on the sphere.
bool Reference::walk_out(const Vec3 &o, float len, Vec3 &e, int i, const RefShape *shapes, const ReferenceSettings &s) {
	if (cand_count_[size_t(i)] == 0) {
		return true;
	}
	for (int k = 0; k < s.max_steps; k++) {
		const Vec3 p = o + e * len;
		int w = -1;
		const float d = clearance(p, i, shapes, s, &w);
		if (d >= 0.0f) {
			return true;
		}
		const RefShape &sh = shapes[w];
		const Vec3 n = p - lerp(sh.a, sh.b, round_cone_t(sh, p));
		const Vec3 t = n - e * dot(n, e);
		if (length_sq(t) < 1e-14f) {
			return false;
		}
		const float a = (-d + 2e-5f) / len;
		e = normalized(e * std::cos(a) + normalized(t) * std::sin(a), e);
	}
	return false;
}

Vec3 Reference::place(int c, int r, float th, const Vec3 &u) const {
	return x_[size_t(index(c, r - 1))] + (u * std::cos(th) + out_w_[size_t(c)] * std::sin(th)) * len_[size_t(index(c, r))];
}

// Step 4 on row r: Jacobi iterations over the hoops and the cells' diagonals (docs/DESIGN.md 3).
void Reference::smooth_row(int r, const Vec3 &u, const RefShape *shapes, const ReferenceSettings &s) {
	const int columns = this->columns();
	auto reaches = [&](int c) { return c >= 0 && r < rows_[size_t(c)]; };
	// a pair over its limit by more than this share counts
	constexpr float kTol = 1e-5f;
	for (int it = 0; it < s.hoop_iterations; it++) {
		bool over = false;
		for (int c = 0; c < columns; c++) {
			acc_[size_t(c)] = Vec3();
			acc_n_[size_t(c)] = 0;
		}
		for (int c = 0; c < columns; c++) {
			const int c2 = next_column(c);
			if (!reaches(c) || !reaches(c2)) {
				continue;
			}
			const Vec3 &p = position(c, r), &q = position(c2, r);
			// the hoop: both ends halfway
			const float lim = hoop_limit(c, r, s);
			const Vec3 d = q - p;
			const float dl = length(d);
			if (dl > lim * (1.0f + kTol)) {
				const Vec3 corr = d * (0.5f * (dl - lim) / dl);
				acc_[size_t(c)] += corr;
				acc_[size_t(c2)] -= corr;
				acc_n_[size_t(c)]++;
				acc_n_[size_t(c2)]++;
				over = true;
			}
			// the cell's diagonals: the end in the row above stays
			const float dlim = diag_limit(c, r, s);
			const int ends[2][2] = { { c, c2 }, { c2, c } };
			for (const auto &e : ends) {
				const Vec3 dd = position(e[0], r - 1) - position(e[1], r);
				const float l = length(dd);
				if (l > dlim * (1.0f + kTol)) {
					acc_[size_t(e[1])] += dd * ((l - dlim) / l);
					acc_n_[size_t(e[1])]++;
					over = true;
				}
			}
		}
		if (!over) {
			return;
		}
		stats_.iterations++;
		for (int c = 0; c < columns; c++) {
			if (acc_n_[size_t(c)] == 0) {
				continue;
			}
			const size_t i = size_t(index(c, r));
			const Vec3 &o = x_[size_t(index(c, r - 1))];
			const Vec3 &v = out_w_[size_t(c)];
			const float len = len_[i];
			// on the sphere round the particle above
			Vec3 e = normalized(x_[i] + acc_[size_t(c)] / float(acc_n_[size_t(c)]) - o, (x_[i] - o) / std::max(len, 1e-9f));
			// never inward of where it hangs: its angle in the radial plane at least the hung one
			const float eu = dot(e, u), ev = dot(e, v);
			if (std::atan2(ev, eu) < theta_rest_[i]) {
				const Vec3 side = e - u * eu - v * ev;
				const float k = std::sqrt(std::max(0.0f, 1.0f - length_sq(side)));
				e = normalized(side + (u * std::cos(theta_rest_[i]) + v * std::sin(theta_rest_[i])) * k, e);
			}
			if (!walk_out(o, len, e, int(i), shapes, s) || std::atan2(dot(e, v), dot(e, u)) < theta_rest_[i] - 1e-4f) {
				stats_.undone++;
				continue;
			}
			x_[i] = o + e * len;
			theta_[i] = std::atan2(dot(e, v), dot(e, u));
		}
	}
}

void Reference::update(const Xform &frame, const Vec3 *roots, const RefShape *shapes, int shape_count, const ReferenceSettings &s) {
	stats_ = ReferenceStats();
	const int columns = this->columns();
	const Vec3 a0 = frame.rot.rotate(axis_rest_);
	const Quat q = slerp(Quat(), rotation_between(a0, normalized(s.gravity_dir, Vec3(0.0f, -1.0f, 0.0f))), clampf(s.hang, 0.0f, 1.0f));
	const Vec3 u = normalized(q.rotate(a0));
	column_cand_.clear();
	cand_.clear();
	for (int c = 0; c < columns; c++) {
		out_w_[size_t(c)] = normalized(perpendicular_part(q.rotate(frame.rot.rotate(out_rest_[size_t(c)])), u), any_perpendicular(u));
		x_[size_t(index(c, 0))] = roots[c];
		theta_[size_t(index(c, 0))] = 0.0f;
		// the shapes the column can reach at all: within its length and the largest margin of the root
		float reach = 0.0f, sag = 0.0f;
		for (int r = 1; r < rows_[size_t(c)]; r++) {
			reach += len_[size_t(index(c, r))];
			sag = std::max(sag, sag_c2_[size_t(index(c, r))]);
		}
		reach += s.particle_radius + sag / (8.0f * 0.02f);
		col_first_[size_t(c)] = int(column_cand_.size());
		for (int k = 0; k < shape_count; k++) {
			if (rough_distance(shapes[k], roots[c]) <= reach) {
				column_cand_.push_back(k);
			}
		}
		col_count_[size_t(c)] = int(column_cand_.size()) - col_first_[size_t(c)];
	}
	for (int r = 1; r < max_rows_; r++) {
		// 3. each column's segment, swung out of the shapes
		for (int c = 0; c < columns; c++) {
			if (r >= rows_[size_t(c)]) {
				continue;
			}
			gather_candidates(c, r, shapes, s);
			const size_t i = size_t(index(c, r));
			const Vec3 &o = x_[size_t(index(c, r - 1))];
			const Vec3 &v = out_w_[size_t(c)];
			float start = theta_rest_[i];
			if (s.toward_rest_place) {
				const Vec3 to = x_[size_t(index(c, 0))] + u * down_rest_[i] + v * out_rest_d_[i] - o;
				start = std::atan2(dot(to, v), dot(to, u));
			}
			theta_[i] = swing_out(o, len_[i], u, v, start, int(i), shapes, s);
			x_[i] = place(c, r, theta_[i], u);
		}
		// 4. the row's hoops and diagonals
		smooth_row(r, u, shapes, s);
		for (int c = 0; c < columns; c++) {
			const int c2 = next_column(c);
			if (c2 < 0 || r >= rows_[size_t(c)] || r >= rows_[size_t(c2)]) {
				continue;
			}
			const float lim = hoop_limit(c, r, s) * (1.0f + 1e-4f);
			if (length_sq(position(c, r) - position(c2, r)) > lim * lim) {
				stats_.hoop_over++;
			}
			const float dlim = diag_limit(c, r, s) * (1.0f + 1e-4f);
			if (length_sq(position(c, r - 1) - position(c2, r)) > dlim * dlim || length_sq(position(c2, r - 1) - position(c, r)) > dlim * dlim) {
				stats_.diag_over++;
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
