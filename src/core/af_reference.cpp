#include "af_reference.h"

#include <algorithm>
#include <cmath>

namespace af {

namespace {

Vec3 perpendicular_part(const Vec3 &v, const Vec3 &axis) {
	return v - axis * dot(v, axis);
}

// whether p is within `reach` of the shape: of the segment a-b grown by the shape's largest radius (a
// bound below the true clearance)
bool rough_within(const RefShape &sh, const Vec3 &p, float reach) {
	const float t = closest_t_on_segment(sh.a, sh.b, p);
	const float r = reach + std::max(sh.ra, sh.rb);
	return length_sq(p - lerp(sh.a, sh.b, t)) <= r * r;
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
	cos_rest_.assign(size_t(n), 1.0f);
	sin_rest_.assign(size_t(n), 0.0f);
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
	col_first_.assign(size_t(columns), 0);
	col_count_.assign(size_t(columns), 0);
	path_.assign(size_t(n), 0.0f);
	in_most_.assign(size_t(columns), 0.0f);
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
			cos_rest_[i] = std::cos(theta_rest_[i]);
			sin_rest_[i] = std::sin(theta_rest_[i]);
			path_[i] = path_[i - 1] + len_[i];
			// every segment turns out from where it hangs, never in: it is at most len sin(min(rest, 0)) in
			in_most_[size_t(c)] += len_[i] * std::max(0.0f, -std::sin(theta_rest_[i]));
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

// The least (distance - margin) over the particle's candidates. A shape whose axis is further from p
// than its largest radius and the largest margin (taken at the 2 cm floor of the radius) is clear of it
// and is not measured; the others by the exact distance of the round cone (round_cone_t), with the
// shape's constants worked out once a frame.
float Reference::clearance(const Vec3 &p, int i, const RefShape *shapes, const ReferenceSettings &s, int *worst) {
	(void)shapes;
	float best = 1e30f;
	const int *k = cand_.data() + cand_first_[size_t(i)];
	const float sag8 = sag_c2_[size_t(i)] * 0.125f;
	const float m_most = s.particle_radius + sag8 / 0.02f;
	for (int j = 0; j < cand_count_[size_t(i)]; j++) {
		const ShapeFrame &f = sf_[size_t(k[j])];
		const Vec3 pa = p - f.a;
		const float y = dot(pa, f.e);
		float t;
		if (f.t_fixed >= 0.0f) {
			t = f.t_fixed;
		} else {
			const Vec3 off = pa - f.e * (std::clamp(y, 0.0f, f.L));
			const float far = f.rmax + m_most;
			const float off2 = length_sq(off);
			if (off2 >= far * far) {
				// clear of this shape by at least this much
				const float bound = std::sqrt(off2) - far;
				if (bound < best) {
					best = bound;
					if (worst != nullptr) {
						*worst = k[j];
					}
				}
				continue;
			}
			const float x = std::sqrt(std::max(0.0f, length_sq(pa) - y * y));
			t = std::clamp((y - x * f.k) * f.inv_L, 0.0f, 1.0f);
		}
		const float rad = f.ra + f.dr * t;
		const float d = length(pa - f.e * (t * f.L)) - rad - (s.particle_radius + sag8 / std::max(rad, 0.02f));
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
	for (int j = col_first_[size_t(c)]; j < col_first_[size_t(c)] + col_count_[size_t(c)] && column_from_[size_t(j)] <= r; j++) {
		if (rough_within(shapes[column_cand_[size_t(j)]], o, reach)) {
			cand_.push_back(column_cand_[size_t(j)]);
		}
	}
	cand_count_[i] = int(cand_.size()) - cand_first_[i];
}

// The end of a segment of length len from o, at angle theta from u toward v, walks out along its circle
// until it clears the shapes. The clearance changes by at most len per radian along the circle (a
// distance changes no faster than the point moves), so a step of -clearance / len never passes the edge
// of the region it is in: the walk stops at the first place outside, not beyond it. Where the circle
// leaves the region at a grazing angle those steps shrink geometrically, so a step is never less than
// s.min_step (a clear gap narrower than that may be stepped over); the first clear place is then found
// by halving back toward the last place inside.
float Reference::swing_out(const Vec3 &o, float len, const Vec3 &u, const Vec3 &v, float theta, float cs, float sn, int i, const RefShape *shapes, const ReferenceSettings &s) {
	if (len <= 1e-6f || cand_count_[size_t(i)] == 0) {
		return theta;
	}
	auto at = [&](float th) { return o + (u * std::cos(th) + v * std::sin(th)) * len; };
	float th = theta, inside = theta;
	for (int k = 0; k < s.max_steps; k++) {
		const float d = clearance(k == 0 ? o + (u * cs + v * sn) * len : at(th), i, shapes, s);
		if (d >= 0.0f) {
			if (th > inside) {
				// the edge is between inside (in) and th (out)
				float lo = inside, hi = th;
				while (hi - lo > s.angle_tolerance) {
					const float mid = 0.5f * (lo + hi);
					(clearance(at(mid), i, shapes, s) >= 0.0f ? hi : lo) = mid;
				}
				return hi;
			}
			return th;
		}
		if (th >= s.max_angle) {
			break;
		}
		inside = th;
		th = std::min(s.max_angle, th + std::max((-d + 2e-5f) / len, s.min_step));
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
	column_cand_.clear();
	column_from_.clear();
	cand_.clear();
	sf_.resize(size_t(std::max(shape_count, 0)));
	for (int k = 0; k < shape_count; k++) {
		const RefShape &sh = shapes[k];
		ShapeFrame &f = sf_[size_t(k)];
		const Vec3 ab = sh.b - sh.a;
		const float L = length(ab);
		const float sl = L > 1e-9f ? (sh.ra - sh.rb) / L : 0.0f;
		f.ra = sh.ra;
		f.dr = sh.rb - sh.ra;
		f.rmax = std::max(sh.ra, sh.rb);
		if (L <= 1e-9f || std::fabs(sl) >= 1.0f) {
			// one sphere holds the other: the larger
			f.t_fixed = sh.ra >= sh.rb ? 0.0f : 1.0f;
			f.a = sh.a;
			f.e = L > 1e-9f ? ab / L : Vec3();
			f.L = L;
			f.inv_L = 0.0f;
			f.k = 0.0f;
		} else {
			f.t_fixed = -1.0f;
			f.a = sh.a;
			f.e = ab / L;
			f.L = L;
			f.inv_L = 1.0f / L;
			f.k = sl / std::sqrt(1.0f - sl * sl);
		}
	}
	for (int c = 0; c < columns; c++) {
		out_w_[size_t(c)] = normalized(perpendicular_part(q.rotate(frame.rot.rotate(out_rest_[size_t(c)])), u), any_perpendicular(u));
		x_[size_t(index(c, 0))] = roots[c];
		theta_[size_t(index(c, 0))] = 0.0f;
		// the broad phase: the shapes the column can reach at all. Its particles are all in its radial
		// plane (the root, u and out_w), within its length of the root: a shape further from that plane than
		// its largest radius and the largest margin, or further from the root than the length and the
		// margin, is never met
		float reach = 0.0f, sag = 0.0f;
		for (int r = 1; r < rows_[size_t(c)]; r++) {
			reach += len_[size_t(index(c, r))];
			sag = std::max(sag, sag_c2_[size_t(index(c, r))]);
		}
		const float m = s.particle_radius + sag / (8.0f * 0.02f);
		reach += m;
		// (and inward of the furthest in its particles can be, nor; each shape from the row that can first
		// reach it: the path length to the row and the margin at least its distance from the root)
		const Vec3 &v = out_w_[size_t(c)];
		const Vec3 w = normalized(cross(u, v), any_perpendicular(u));
		const int first = int(column_cand_.size());
		col_first_[size_t(c)] = first;
		for (int k = 0; k < shape_count; k++) {
			const RefShape &sh = shapes[k];
			const float rmax = std::max(sh.ra, sh.rb) + m;
			const float da = dot(sh.a - roots[c], w), db = dot(sh.b - roots[c], w);
			const float off = da * db <= 0.0f ? 0.0f : std::min(std::fabs(da), std::fabs(db));
			if (off > rmax || std::max(dot(sh.a - roots[c], v), dot(sh.b - roots[c], v)) + rmax < -in_most_[size_t(c)]) {
				continue;
			}
			const Vec3 near = lerp(sh.a, sh.b, closest_t_on_segment(sh.a, sh.b, roots[c]));
			const float dr = length(near - roots[c]) - rmax;
			if (dr > reach - m) {
				continue;
			}
			int from = 1;
			while (from < rows_[size_t(c)] - 1 && path_[size_t(index(c, from))] < dr) {
				from++;
			}
			// ascending by the first row (few shapes: an insertion)
			int j = int(column_cand_.size());
			column_cand_.push_back(k);
			column_from_.push_back(from);
			while (j > first && column_from_[size_t(j - 1)] > from) {
				column_cand_[size_t(j)] = column_cand_[size_t(j - 1)];
				column_from_[size_t(j)] = column_from_[size_t(j - 1)];
				j--;
			}
			column_cand_[size_t(j)] = k;
			column_from_[size_t(j)] = from;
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
			float start = theta_rest_[i], cs = cos_rest_[i], sn = sin_rest_[i];
			if (s.toward_rest_place) {
				const Vec3 to = x_[size_t(index(c, 0))] + u * down_rest_[i] + v * out_rest_d_[i] - o;
				start = std::atan2(dot(to, v), dot(to, u));
				cs = std::cos(start);
				sn = std::sin(start);
			}
			theta_[i] = swing_out(o, len_[i], u, v, start, cs, sn, int(i), shapes, s);
			if (s.closure_cap > 0.0f) {
				// exploring: the segment also goes over any shape it meets further out, up to closure_cap
				float th = theta_[i];
				const float L = std::max(len_[i], 1e-6f);
				for (int k = 0; k < s.max_steps && th < s.closure_cap; k++) {
					const Vec3 p = o + (u * std::cos(th) + v * std::sin(th)) * L;
					const float d = clearance(p, int(i), shapes, s);
					if (d < 0.0f) {
						th = swing_out(o, len_[i], u, v, th, std::cos(th), std::sin(th), int(i), shapes, s);
						theta_[i] = th;
						continue;
					}
					th += std::max(d / L, s.min_step);
				}
			}
			x_[i] = theta_[i] == start ? o + (u * cs + v * sn) * len_[i] : place(c, r, theta_[i], u);
		}
		// 4. the row's hoops and diagonals, measured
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
