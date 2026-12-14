// Unit tests of the reference of a surface group (src/core/af_reference.h): the measuring course on the
// measuring figure (tests/core/course.h), with the 32 perturbations, judged on docs/DESIGN.md 3 (a)-(d),
// and the time it takes. Engine independent (doctest).
#define DOCTEST_CONFIG_NO_EXCEPTIONS_BUT_WITH_ALL_ASSERTS
#include "doctest/doctest.h"

#include "core/af_reference.h"
#include "course.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <map>
#include <string>
#include <vector>

using namespace af;
using namespace af::coursefig;

namespace {

// The skirt of the measuring figure as a reference, posed by the course.
struct FigureReference {
	Reference ref;
	ReferenceSettings rs;
	int cols = figuredata::kSkirtColumns, rows = figuredata::kSkirtRows;
	std::vector<Vec3> rest; // skeleton space
	std::vector<Vec3> roots;
	std::vector<RefShape> shapes; // world
	std::vector<RefShape> shapes_fig; // figure frame
	float grow = 0.0f;
	static constexpr int kDrivers = int(sizeof(figuredata::kSkirtDrivers) / sizeof(figuredata::kSkirtDrivers[0]));

	FigureReference() {
		rs.toward_rest_place = std::getenv("AF_REF_TOWARD") != nullptr; // exploring
		rs.closure_cap = std::getenv("AF_REF_CLOSURE") ? float(std::atof(std::getenv("AF_REF_CLOSURE"))) * kPi / 180.0f : 0.0f; // exploring
		if (std::getenv("AF_REF_MINSTEP")) rs.min_step = float(std::atof(std::getenv("AF_REF_MINSTEP"))); // exploring
		std::vector<float> open;
		for (int i = 0; i < cols * rows; i++) {
			rest.push_back(v3(figuredata::kSkirtRest[i]));
			open.push_back(figuredata::kSkirtHoopOpen[i % rows]);
		}
		ref.build(rest, cols, rows, true, Vec3(0.0f, -1.0f, 0.0f), open);
		roots.resize(size_t(cols));
		shapes.resize(size_t(kDrivers));
		shapes_fig.resize(size_t(kDrivers));
	}
	Xform frame;
	// the figure at G posed by cp
	void pose(const Xform &G, const ClipPose &cp) {
		inputs(G, cp);
		update();
	}
	// (AF_REF_NOSHAPES, exploring: the hung rest lattice, for pictures of what the shapes have to push)
	void update() { ref.update(frame, roots.data(), shapes.data(), std::getenv("AF_REF_NOSHAPES") ? 0 : kDrivers, rs); }
	// the reference's inputs: the group's frame (the pelvis), the waistband, the driver shapes
	void inputs(const Xform &G, const ClipPose &cp) {
		const FigurePose fp(cp);
		frame = G * Xform{ fp.Rp, fp.P } * Xform{ Quat(), -fp.pel0 };
		for (int c = 0; c < cols; c++) {
			roots[size_t(c)] = frame * rest[size_t(c * rows)];
		}
		for (int k = 0; k < kDrivers; k++) {
			const figuredata::Volume &v = figuredata::kSkirtDrivers[k];
			RefShape &f = shapes_fig[size_t(k)];
			f.a = fp.on_bone(v.bone, v3(v.a));
			f.b = fp.on_bone(v.bone, v3(v.b));
			f.ra = v.ra + grow;
			f.rb = v.rb + grow;
			shapes[size_t(k)] = { G * f.a, G * f.b, f.ra, f.rb };
		}
	}
};

// The geometric lower bound of each row's hoop (docs/DESIGN.md 3, step 4): the shortest ring round what
// the row has to keep out of, seen down the group's axis (the perimeter of the convex hull), over the sum
// of the row's hoop limits: the hung ring, and round the waistband every 2 degrees the least distance out
// the row can be clear of the driver shapes (Reference::least_reach, the shapes grown by the particle's
// radius; the root and the path length taken between the two nearest columns). A row above 1 cannot be
// within its limits however the reference is made.
static float hull_perimeter(std::vector<std::pair<float, float>> p) {
	if (p.size() < 3) {
		return 0.0f;
	}
	std::sort(p.begin(), p.end());
	auto turn = [](const std::pair<float, float> &o, const std::pair<float, float> &a, const std::pair<float, float> &b) {
		return (a.first - o.first) * (b.second - o.second) - (a.second - o.second) * (b.first - o.first);
	};
	std::vector<std::pair<float, float>> h(2 * p.size());
	size_t k = 0;
	for (size_t i = 0; i < p.size(); i++) {
		while (k >= 2 && turn(h[k - 2], h[k - 1], p[i]) <= 0.0f) {
			k--;
		}
		h[k++] = p[i];
	}
	for (size_t i = p.size() - 1, t = k + 1; i > 0; i--) {
		while (k >= t && turn(h[k - 2], h[k - 1], p[i - 1]) <= 0.0f) {
			k--;
		}
		h[k++] = p[i - 1];
	}
	float per = 0.0f;
	for (size_t i = 0; i + 1 < k; i++) {
		per += std::hypot(h[i + 1].first - h[i].first, h[i + 1].second - h[i].second);
	}
	return per;
}

// per row (index = row): the bound, from the figure's current inputs (FigureReference::inputs)
static std::vector<float> hoop_bounds(const FigureReference &f) {
	const Vec3 u = normalized(f.rs.gravity_dir, Vec3(0, -1, 0)); // hang 1: the axis is the gravity
	const Vec3 e1 = any_perpendicular(u), e2 = cross(u, e1);
	const Quat q = rotation_between(f.frame.rot.rotate(Vec3(0, -1, 0)), u);
	Vec3 C;
	for (const Vec3 &r : f.roots) {
		C += r;
	}
	C = C / float(f.cols);
	std::vector<float> out(size_t(f.rows), 0.0f);
	std::vector<float> path(size_t(f.cols), 0.0f); // each column's path length from its root to the row
	for (int r = 1; r < f.rows; r++) {
		std::vector<std::pair<float, float>> pts;
		float limits = 0.0f;
		for (int c = 0; c < f.cols; c++) {
			path[size_t(c)] += length(f.rest[size_t(c * f.rows + r)] - f.rest[size_t(c * f.rows + r - 1)]);
			const Vec3 hung = f.roots[size_t(c)] + q.rotate(f.frame.rot.rotate(f.rest[size_t(c * f.rows + r)] - f.rest[size_t(c * f.rows)])) - C;
			pts.push_back({ dot(hung, e1), dot(hung, e2) });
			limits += f.ref.hoop_limit(c, r, f.rs);
		}
		for (int a = 0; a < 180; a++) {
			// between two columns' roots, by angle round the waistband's centre
			const float phi = 2.0f * kPi * float(a) / 180.0f;
			const Vec3 v = e1 * std::cos(phi) + e2 * std::sin(phi);
			int c0 = 0;
			float best = -2.0f;
			for (int c = 0; c < f.cols; c++) {
				const Vec3 d = normalized(f.roots[size_t(c)] - C - u * dot(f.roots[size_t(c)] - C, u));
				const Vec3 dn = normalized(f.roots[size_t((c + 1) % f.cols)] - C - u * dot(f.roots[size_t((c + 1) % f.cols)] - C, u));
				// v between d and dn (counter-clockwise either way round)
				const float s1 = dot(cross(d, v), u), s2 = dot(cross(v, dn), u), s3 = dot(cross(d, dn), u);
				const float score = (s1 * s3 >= 0.0f && s2 * s3 >= 0.0f) ? 1.0f : dot(d, v) - 1.0f;
				if (score > best) {
					best = score;
					c0 = c;
				}
			}
			const int c1 = (c0 + 1) % f.cols;
			const Vec3 p0 = f.roots[size_t(c0)] - C, p1 = f.roots[size_t(c1)] - C;
			const float a0 = std::atan2(dot(p0, e2), dot(p0, e1)), a1 = std::atan2(dot(p1, e2), dot(p1, e1));
			float span = a1 - a0, at = phi - a0;
			span -= 2.0f * kPi * std::floor(span / (2.0f * kPi));
			at -= 2.0f * kPi * std::floor(at / (2.0f * kPi));
			const float k = span > 1e-6f ? std::min(1.0f, at / span) : 0.0f;
			const Vec3 root = C + lerp(p0, p1, k);
			const float sk = (1.0f - k) * path[size_t(c0)] + k * path[size_t(c1)];
			const Vec3 o = root - u * dot(root - C, u);
			float x = -1e30f;
			for (const RefShape &sh : f.shapes) {
				x = std::max(x, Reference::least_reach(sh, root, u, v, sk, f.rs.particle_radius, 0.0f));
			}
			if (x > sk && std::getenv("AF_BOUND_REACH")) { // exploring
				std::printf("unreachable r%d phi %d x %.3f s %.3f\n", r, a * 2, x, sk);
			}
			if (x > -1e29f) {
				const Vec3 p = o - C + v * x;
				pts.push_back({ dot(p, e1), dot(p, e2) });
			}
		}
		out[size_t(r)] = hull_perimeter(pts) / limits;
	}
	return out;
}

// One frame's measures of the reference (figure frame where it matters).
struct RefFrame {
	float clear = 1e9f; // least of distance - margin over the shown particles and the shapes (m)
	int clear_at = -1;
	float vert = 0.0f; // the most stretched column edge (length / rest)
	float hoop = 0.0f, diag = 0.0f; // the hoops over max(limit, limit x the row's geometric lower bound); the cell diagonals over theirs (measured only)
	float hoop_limit = 0.0f, bound = 0.0f; // the hoops over their limits; the most of the rows' bounds
	float hoop_rest = 0.0f; // the hoops over their rest length
	int hoop_at = -1, diag_at = -1;
	float ref_move = 0.0f, body_move = 0.0f; // the most a particle / a body point moved since the frame before (m)
	int move_at = -1;
	Vec3 hem[3]; // front-centre hem in the waistband's frame (side, up, forward)
};

static float ratio(const Vec3 &a, const Vec3 &b, float rest) {
	return rest > 1e-9f ? length(a - b) / rest : 1.0f;
}

static RefFrame measure(const FigureReference &f, const Xform &G, const std::vector<Vec3> &prev_ref, const std::vector<RefShape> &prev_shapes,
		const std::vector<Vec3> &prev_roots, std::vector<Vec3> &now_ref) {
	RefFrame m;
	const Reference &r = f.ref;
	const int cols = f.cols, rows = f.rows;
	const Xform inv = G.inverse();
	now_ref.resize(r.positions().size());
	for (size_t i = 0; i < now_ref.size(); i++) {
		now_ref[i] = inv * r.positions()[i];
	}
	// (a)
	for (int c = 0; c < cols; c++) {
		for (int j = 1; j < rows; j++) {
			for (const RefShape &sh : f.shapes) {
				float rad = 0.0f;
				const float dist = Reference::shape_distance(sh, r.position(c, j), rad); // (sets rad first)
				const float d = dist - r.margin(c, j, rad, f.rs);
				if (d < m.clear) {
					m.clear = d;
					m.clear_at = c * rows + j;
				}
			}
		}
	}
	// (b), (c): every edge of the lattice's triangles (af_cloth.h): down, across, and the diagonal of each cell
	const std::vector<float> bound = hoop_bounds(f);
	for (float b : bound) {
		m.bound = std::max(m.bound, b);
	}
	for (int c = 0; c < cols; c++) {
		const int c2 = (c + 1) % cols;
		for (int j = 0; j < rows; j++) {
			const Vec3 &x = r.position(c, j);
			if (j + 1 < rows) {
				m.vert = std::max(m.vert, ratio(x, r.position(c, j + 1), length(f.rest[size_t(c * rows + j)] - f.rest[size_t(c * rows + j + 1)])));
				const bool even = (c + j) % 2 == 0; // B C on even cells, A D on odd (af_cloth.h)
				const int ia = even ? c2 * rows + j : c * rows + j, ib = even ? c * rows + j + 1 : c2 * rows + j + 1;
				const float d = length(r.positions()[size_t(ia)] - r.positions()[size_t(ib)]) / r.diag_limit(c, j + 1, f.rs);
				if (d > m.diag) {
					m.diag = d;
					m.diag_at = c * rows + j;
				}
			}
			m.hoop_rest = std::max(m.hoop_rest, ratio(x, r.position(c2, j), r.hoop_rest(c, j)));
			const float lim = r.hoop_limit(c, j, f.rs);
			m.hoop_limit = std::max(m.hoop_limit, length(x - r.position(c2, j)) / lim);
			const float h = length(x - r.position(c2, j)) / std::max(lim, lim * bound[size_t(j)]);
			if (h > m.hoop) {
				m.hoop = h;
				m.hoop_at = c * rows + j;
			}
		}
	}
	// (d): in the figure's frame, the particles against the body (the shapes' ends and the waistband)
	if (!prev_ref.empty()) {
		for (size_t i = 0; i < now_ref.size(); i++) {
			const float d = length(now_ref[i] - prev_ref[i]);
			if (d > m.ref_move) {
				m.ref_move = d;
				m.move_at = int(i);
			}
		}
		for (size_t k = 0; k < f.shapes_fig.size(); k++) {
			m.body_move = std::max(m.body_move, length(f.shapes_fig[k].a - prev_shapes[k].a));
			m.body_move = std::max(m.body_move, length(f.shapes_fig[k].b - prev_shapes[k].b));
		}
		for (int c = 0; c < cols; c++) {
			m.body_move = std::max(m.body_move, length(inv * f.roots[size_t(c)] - prev_roots[size_t(c)]));
		}
	}
	// the front-centre hem (columns 23, 0, 1, the last row) in the waistband's frame (CourseSkirt::front_hem)
	Vec3 ctr;
	for (int c = 0; c < cols; c++) {
		ctr += now_ref[size_t(c * rows)];
	}
	ctr = ctr / float(cols);
	Vec3 fw = now_ref[0] - ctr;
	fw.y = 0.0f;
	fw = normalized(fw, Vec3(0, 0, 1));
	const Vec3 up(0, 1, 0), sd = cross(up, fw);
	const int ks[3] = { cols - 1, 0, 1 };
	for (int q = 0; q < 3; q++) {
		const Vec3 d = now_ref[size_t(ks[q] * rows + rows - 1)] - ctr;
		m.hem[q] = Vec3(dot(d, sd), dot(d, up), dot(d, fw));
	}
	return m;
}

struct RunStats {
	float clear = 1e9f, vert = 0.0f, hoop = 0.0f, diag = 0.0f, lips = 0.0f, hoop_rest = 0.0f, hoop_limit = 0.0f, bound = 0.0f;
	int unresolved = 0, hoop_over = 0, diag_over = 0, jumps = 0;
	std::string clear_where, hoop_where, diag_where, lips_where;
	std::map<std::string, float> back, ahead; // per phase: front hem back from standing (most), ahead of the waist (least)
};

static const char *at(int i, int rows, char *buf) {
	std::snprintf(buf, 32, "c%d r%d", i / rows, i % rows);
	return buf;
}

// continuity (d): a particle may move at most kLipschitz times the most a body point moved, plus kSlack
constexpr float kLipschitz = 3.0f, kSlack = 0.002f;

static RunStats run_course(FigureReference &f, const Vec3 &shift, float until, bool trace) {
	RunStats rs;
	const course::Course crs(until + 0.1f);
	const float dt = 1.0f / 60.0f;
	const int n = int(until * 60.0f);
	std::vector<Vec3> prev_ref, now_ref, prev_roots(size_t(f.cols));
	std::vector<RefShape> prev_shapes;
	Vec3 stand[3];
	int stand_n = 0;
	char b1[32];
	const Xform sx{ Quat(), shift };
	// AF_REF_DUMP=<path>: every frame's reference in the figure's frame, one line per frame (exploring)
	FILE *dump = std::getenv("AF_REF_DUMP") ? std::fopen(std::getenv("AF_REF_DUMP"), "w") : nullptr;
	FILE *frames = std::getenv("AF_REF_FRAMES") ? std::fopen(std::getenv("AF_REF_FRAMES"), "w") : nullptr;
	for (int fr = 0; fr <= n; fr++) {
		const float t = fr * dt;
		const Xform G = sx * crs.figure(t);
		f.pose(G, blend_pose(crs.pose(t)));
		const RefFrame m = measure(f, G, prev_ref, prev_shapes, prev_roots, now_ref);
		if (dump != nullptr) {
			std::fprintf(dump, "%.4f %s", t, course::label(t));
			for (const Vec3 &p : now_ref) {
				std::fprintf(dump, " %.5f %.5f %.5f", p.x, p.y, p.z);
			}
			std::fputc(10, dump);
		}
		if (frames != nullptr) {
			// AF_REF_FRAMES=<path>: the inputs and the reference, figure frame, for prototyping step 4
			const Xform inv = G.inverse();
			if (fr == 0) {
				std::fprintf(frames, "lattice %d %d\n", f.cols, f.rows);
				for (int c = 0; c < f.cols; c++) {
					for (int j = 0; j < f.rows; j++) {
						const float sag = (f.ref.margin(c, j, 0.02f, f.rs) - f.rs.particle_radius) * 8.0f * 0.02f;
						std::fprintf(frames, "p %d %d %.6f %.6f %.6f %.6f\n", c, j, f.ref.hoop_limit(c, j, f.rs), f.ref.hoop_rest(c, j),
								j > 0 ? length(f.rest[size_t(c * f.rows + j)] - f.rest[size_t(c * f.rows + j - 1)]) : 0.0f, sag);
					}
				}
			}
			std::fprintf(frames, "frame %.4f %s\nbound", t, course::label(t));
			for (float b : hoop_bounds(f)) {
				std::fprintf(frames, " %.5f", b);
			}
			std::fprintf(frames, "\nshapes");
			for (const RefShape &sh : f.shapes) {
				const Vec3 a = inv * sh.a, b = inv * sh.b;
				std::fprintf(frames, " %.5f %.5f %.5f %.5f %.5f %.5f %.5f %.5f", a.x, a.y, a.z, b.x, b.y, b.z, sh.ra, sh.rb);
			}
			std::fprintf(frames, "\nx");
			for (const Vec3 &p : now_ref) {
				std::fprintf(frames, " %.5f %.5f %.5f", p.x, p.y, p.z);
			}
			std::fputc(10, frames);
		}
		rs.unresolved += f.ref.stats().unresolved;
		rs.hoop_over += f.ref.stats().hoop_over;
		rs.diag_over += f.ref.stats().diag_over;
		rs.hoop_rest = std::max(rs.hoop_rest, m.hoop_rest);
		rs.hoop_limit = std::max(rs.hoop_limit, m.hoop_limit);
		rs.bound = std::max(rs.bound, m.bound);
		char buf[96];
		if (m.clear < rs.clear) {
			rs.clear = m.clear;
			std::snprintf(buf, sizeof(buf), "%.2f s %s", t, at(m.clear_at, f.rows, b1));
			rs.clear_where = buf;
		}
		rs.vert = std::max(rs.vert, m.vert);
		if (m.hoop > rs.hoop) {
			rs.hoop = m.hoop;
			std::snprintf(buf, sizeof(buf), "%.2f s %s %s", t, at(m.hoop_at, f.rows, b1), course::label(t));
			rs.hoop_where = buf;
		}
		if (m.diag > rs.diag) {
			rs.diag = m.diag;
			std::snprintf(buf, sizeof(buf), "%.2f s %s %s", t, at(m.diag_at, f.rows, b1), course::label(t));
			rs.diag_where = buf;
		}
		if (fr > 0) {
			const float l = m.ref_move / std::max(m.body_move, 1e-4f);
			if (m.ref_move > kLipschitz * m.body_move + kSlack) {
				rs.jumps++;
			}
			if (m.ref_move > kSlack && l > rs.lips) {
				rs.lips = l;
				std::snprintf(buf, sizeof(buf), "%.3f s %s %.1f/%.1f mm %s", t, at(m.move_at, f.rows, b1), m.ref_move * 1000.0f, m.body_move * 1000.0f, course::label(t));
				rs.lips_where = buf;
			}
		}
		if (t >= 1.0f && t <= 1.5f) {
			for (int q = 0; q < 3; q++) {
				stand[q] = (stand[q] * float(stand_n) + m.hem[q]) / float(stand_n + 1);
			}
			stand_n++;
		}
		if (t > 1.5f) {
			float back = 1e9f, ahead = -1e9f;
			for (int q = 0; q < 3; q++) {
				back = std::min(back, stand[q].z - m.hem[q].z);
				ahead = std::max(ahead, m.hem[q].z);
			}
			const std::string ph = course::label(t);
			rs.back[ph] = std::max(rs.back.count(ph) ? rs.back[ph] : -1e9f, back);
			rs.ahead[ph] = std::min(rs.ahead.count(ph) ? rs.ahead[ph] : 1e9f, ahead);
		}
		if (trace && t >= (std::getenv("AF_T0") ? float(std::atof(std::getenv("AF_T0"))) : 0.0f) &&
				t <= (std::getenv("AF_T1") ? float(std::atof(std::getenv("AF_T1"))) : 99.0f)) {
			char b2[32], b3[32];
			std::printf("t %.3f %-6s clear %6.1f mm (%s) vert %.3f hoop %.3f (%s) diag %.3f move %.1f/%.1f mm (%s) unres %d hoop_over %d\n", t, course::label(t), m.clear * 1000.0f,
					at(m.clear_at, f.rows, b1), m.vert, m.hoop, at(m.hoop_at, f.rows, b2), m.diag, m.ref_move * 1000.0f, m.body_move * 1000.0f, at(m.move_at, f.rows, b3),
					f.ref.stats().unresolved, f.ref.stats().hoop_over);
		}
		if (std::getenv("AF_REF_PROBE")) {
			// exploring: AF_REF_PROBE="c t0 t1": column c's segments, frame by frame, along each one's circle from
			// straight down (0) to straight up (pi) in 2 degree steps: '.' clear, a letter: the shape it is in
			// (a = shape 0), '|' where it hangs, '*' where the reference put it
			int pc = 0;
			float t0 = 0.0f, t1 = 0.0f;
			std::sscanf(std::getenv("AF_REF_PROBE"), "%d %f %f", &pc, &t0, &t1);
			if (t >= t0 - 0.5f * dt && t <= t1 + 0.5f * dt) {
				const Vec3 u = normalized(f.rs.gravity_dir, Vec3(0, -1, 0));
				for (int pcol = pc < 0 ? 0 : pc; pcol <= (pc < 0 ? f.cols - 1 : pc); pcol++) for (int j = 1; j < f.rows; j++) {
					const Vec3 o = f.ref.position(pcol, j - 1), d = f.ref.position(pcol, j) - o;
					Vec3 v = d - u * dot(d, u);
					v = length_sq(v) > 1e-10f ? normalized(v) : Vec3(1, 0, 0);
					const float len = length(d), th = std::atan2(dot(d, v), dot(d, u)), rest = th - f.ref.lift(pcol, j);
					char line[96];
					for (int k = 0; k < 91; k++) {
						const float an = kPi * float(k) / 90.0f;
						const Vec3 p = o + (u * std::cos(an) + v * std::sin(an)) * len;
						char ch = '.';
						for (int q = 0; q < int(f.shapes.size()); q++) {
							float rad = 0.0f;
							const float dist = Reference::shape_distance(f.shapes[size_t(q)], p, rad);
							if (dist - f.ref.margin(pcol, j, rad, f.rs) < 0.0f) {
								ch = char('a' + q);
							}
						}
						if (ch == '.') {
							// the segment from o: any point inside a shape (raw, no margin)
							for (int m = 1; m < 24 && ch == '.'; m++) {
								const Vec3 pm = o + (p - o) * (float(m) / 24.0f);
								for (const RefShape &sh : f.shapes) {
									float rad = 0.0f;
									if (Reference::shape_distance(sh, pm, rad) < 0.0f) {
										ch = ':';
									}
								}
							}
						}
						line[k] = ch;
					}
					line[91] = 0;
					const int kr = int(std::lround(rest / kPi * 90.0f)), kt = int(std::lround(th / kPi * 90.0f));
					if (kr >= 0 && kr < 91) line[kr] = '|';
					if (kt >= 0 && kt < 91) line[kt] = '*';
					float inside = 1e9f;
					for (const RefShape &sh : f.shapes) {
						float rad = 0.0f;
						const float dist = Reference::shape_distance(sh, f.ref.position(pcol, j), rad);
						inside = std::min(inside, dist - f.ref.margin(pcol, j, rad, f.rs));
					}
					std::printf("P %.3f c%d r%d th %6.1f rest %6.1f %s%s\n", t, pcol, j, th * 180.0f / kPi, rest * 180.0f / kPi, line, inside < 0.0f ? " IN" : "");
				}
			}
		}
		prev_ref = now_ref;
		prev_shapes = f.shapes_fig;
		const Xform inv = G.inverse();
		for (int c = 0; c < f.cols; c++) {
			prev_roots[size_t(c)] = inv * f.roots[size_t(c)];
		}
	}
	if (frames != nullptr) {
		std::fclose(frames);
	}
	if (dump != nullptr) {
		std::fclose(dump);
	}
	return rs;
}

static float median(std::vector<float> v) {
	std::sort(v.begin(), v.end());
	return v.empty() ? 0.0f : v[v.size() / 2];
}

} // namespace

TEST_CASE("reference: a tapered capsule's distance is that of the union of its spheres") {
	// against the spheres 1/4000 of the axis apart, at points round shapes that taper either way, with one
	// end a point, and one sphere holding the other; the radius is the nearest sphere's
	const RefShape shapes[] = {
		{ Vec3(0.0f, 0.0f, 0.0f), Vec3(0.0f, -0.3f, 0.05f), 0.07f, 0.03f },
		{ Vec3(0.1f, 0.2f, 0.0f), Vec3(0.12f, 0.0f, 0.0f), 0.02f, 0.065f },
		{ Vec3(0.0f, 0.0f, 0.0f), Vec3(0.2f, 0.0f, 0.0f), 0.05f, 0.005f },
		{ Vec3(0.0f, 0.0f, 0.0f), Vec3(0.0f, 0.02f, 0.0f), 0.06f, 0.03f },
		{ Vec3(0.0f, 0.0f, 0.0f), Vec3(0.0f, 0.0f, 0.1f), 0.04f, 0.04f },
	};
	float worst = 0.0f, worst_r = 0.0f;
	uint32_t seed = 7;
	auto rnd = [&]() { seed = seed * 1664525u + 1013904223u; return float(seed >> 8) / float(1 << 24) - 0.5f; };
	for (const RefShape &sh : shapes) {
		for (int k = 0; k < 2000; k++) {
			const Vec3 p = lerp(sh.a, sh.b, 0.5f) + Vec3(rnd(), rnd(), rnd()) * 0.5f;
			float best = 1e30f, best_r = 0.0f;
			for (int j = 0; j <= 4000; j++) {
				const float t = float(j) / 4000.0f, r = sh.ra + (sh.rb - sh.ra) * t;
				const float d = length(p - lerp(sh.a, sh.b, t)) - r;
				if (d < best) {
					best = d;
					best_r = r;
				}
			}
			float rad = 0.0f;
			const float d = Reference::shape_distance(sh, p, rad);
			worst = std::max(worst, std::fabs(d - best));
			worst_r = std::max(worst_r, std::fabs(rad - best_r));
		}
	}
	MESSAGE("distance off by ", worst * 1e6f, " um, radius by ", worst_r * 1e6f, " um");
	CHECK(worst < 1e-5f);
	CHECK(worst_r < 1e-4f);
}

TEST_CASE("reference: a disk's reach is the outermost X at which the column's segment meets it") {
	// against the segments 1/20000 of s apart: the segment at X runs from depth 0 to sqrt(s^2 - X^2)
	uint32_t seed = 11;
	auto rnd = [&]() { seed = seed * 1664525u + 1013904223u; return float(seed >> 8) / float(1 << 24); };
	int met = 0;
	float worst = 0.0f;
	for (int k = 0; k < 4000; k++) {
		const float s = 0.05f + 0.4f * rnd(), ax = -0.1f + 0.5f * rnd(), yc = -0.1f + 0.5f * rnd(), r = 0.005f + 0.1f * rnd();
		float sup = -1e30f;
		const int n = 20000;
		for (int j = 0; j <= n; j++) {
			const float X = s * float(j) / float(n), Y = std::sqrt(std::max(0.0f, s * s - X * X));
			const float dy = yc > Y ? yc - Y : (yc < 0.0f ? -yc : 0.0f);
			if ((X - ax) * (X - ax) + dy * dy < r * r) {
				sup = X;
			}
		}
		const float x = Reference::disk_reach(ax, yc, r, s);
		if (sup > -1e29f) {
			met++;
			// past the segments' reach (X > s) the disk is met out to its side
			worst = std::max(worst, std::fabs(std::min(x, s) - sup) - s / float(n));
		} else {
			worst = std::max(worst, x > -1e29f && x <= s ? 1.0f : 0.0f);
		}
	}
	MESSAGE(met, " of 4000 disks met; reach off by ", worst * 1e6f, " um");
	CHECK(worst < 2e-5f);
}

TEST_CASE("reference: at rest it is the rest lattice, and the same input gives the same reference") {
	FigureReference f;
	// the figure standing as at rest: the frame the identity, the shapes where they are at rest
	for (int c = 0; c < f.cols; c++) {
		f.roots[size_t(c)] = f.rest[size_t(c * f.rows)];
	}
	for (int k = 0; k < FigureReference::kDrivers; k++) {
		const figuredata::Volume &v = figuredata::kSkirtDrivers[k];
		f.shapes[size_t(k)] = { v3(v.a), v3(v.b), v.ra, v.rb };
	}
	f.frame = Xform();
	f.update();
	float worst = 0.0f;
	for (int i = 0; i < f.cols * f.rows; i++) {
		worst = std::max(worst, length(f.ref.positions()[size_t(i)] - f.rest[size_t(i)]));
	}
	MESSAGE("rest pose: largest offset from the rest lattice ", worst * 1000.0f, " mm");
	if (std::getenv("AF_TEST_VERBOSE")) {
		for (int i = 0; i < f.cols * f.rows; i++) {
			const float d = length(f.ref.positions()[size_t(i)] - f.rest[size_t(i)]);
			if (d > 1e-4f) {
				std::printf("c%d r%d off %.1f mm lift %.3f\n", i / f.rows, i % f.rows, d * 1000.0f, f.ref.lift(i / f.rows, i % f.rows));
			}
		}
	}
	CHECK(worst < 1e-4f);
	// no history: a different frame in between does not change the result
	const course::Course crs(10.0f);
	f.pose(crs.figure(6.5f), blend_pose(crs.pose(6.5f)));
	const std::vector<Vec3> a = f.ref.positions();
	f.pose(crs.figure(9.4f), blend_pose(crs.pose(9.4f)));
	f.pose(crs.figure(6.5f), blend_pose(crs.pose(6.5f)));
	bool same = true;
	for (size_t i = 0; i < a.size(); i++) {
		same = same && a[i].x == f.ref.positions()[i].x && a[i].y == f.ref.positions()[i].y && a[i].z == f.ref.positions()[i].z;
	}
	CHECK(same);
}

// docs/DESIGN.md 3, the rest lattice (C): the measuring figure's skirt is cut clear of the course's standing
// legs, so standing idle the reference is the rest lattice hung, the shapes push nothing
TEST_CASE("reference: standing idle on the course, the legs do not push the reference") {
	FigureReference f;
	const course::Course crs(1.6f);
	float worst = 0.0f, clear = 1e9f;
	for (int fr = 0; fr < 90; fr++) { // 0 - 1.5 s: Idle_Loop alone
		const float t = float(fr) / 60.0f;
		f.inputs(crs.figure(t), blend_pose(crs.pose(t)));
		f.ref.update(f.frame, f.roots.data(), f.shapes.data(), 0, f.rs);
		const std::vector<Vec3> hung = f.ref.positions();
		f.update();
		for (size_t i = 0; i < hung.size(); i++) {
			worst = std::max(worst, length(f.ref.positions()[i] - hung[i]));
		}
		for (int c = 0; c < f.cols; c++) {
			for (int j = 1; j < f.rows; j++) {
				for (const RefShape &sh : f.shapes) {
					float rad = 0.0f;
					const float dist = Reference::shape_distance(sh, f.ref.position(c, j), rad); // (sets rad first)
					clear = std::min(clear, dist - f.ref.margin(c, j, rad, f.rs));
				}
			}
		}
	}
	MESSAGE("idle 0-1.5 s: largest offset from the hung rest lattice ", worst * 1000.0f, " mm, least clearance over the margin ", clear * 1000.0f, " mm");
	CHECK(worst < 1e-5f);
	CHECK(clear > 0.0f);
}

// docs/DESIGN.md 3 (d): the course crossfades its clips (bench/course.gd CLIP_FADE); a clip changed in one
// frame (the jump's Jump_Start -> Jump_Loop at 9.55 s) is a jump of the pose itself, tested here as a
// teleport is: the reference stays outside the shapes through it, and within 0.5 s it is back, moving
// with the body and the same as on the crossfaded course.
TEST_CASE("reference: a clip changed in one frame: outside the shapes through it, back within 0.5 s") {
	const course::Course blended(10.7f), cut(10.7f, true);
	FigureReference a, b;
	const float t_cut = course::kJumpT0 + course::kJumpClipT;
	const float dt = 1.0f / 60.0f;
	std::vector<Vec3> prev_ref, now_ref, prev_roots(size_t(b.cols));
	std::vector<RefShape> prev_shapes;
	float clear = 1e9f, cut_move = 0.0f, last_jump = -1.0f, off_after = 0.0f;
	int unresolved = 0;
	for (int fr = int(9.0f * 60.0f); fr <= int(10.6f * 60.0f); fr++) {
		const float t = float(fr) * dt;
		const Xform G = cut.figure(t);
		a.pose(blended.figure(t), blend_pose(blended.pose(t)));
		b.pose(G, blend_pose(cut.pose(t)));
		unresolved += b.ref.stats().unresolved;
		const RefFrame m = measure(b, G, prev_ref, prev_shapes, prev_roots, now_ref);
		clear = std::min(clear, m.clear);
		if (!prev_ref.empty() && m.ref_move > kLipschitz * m.body_move + kSlack) {
			last_jump = t;
			cut_move = std::max(cut_move, m.ref_move);
		}
		if (t >= t_cut + 0.5f) {
			for (size_t i = 0; i < a.ref.positions().size(); i++) {
				off_after = std::max(off_after, length(a.ref.positions()[i] - b.ref.positions()[i]));
			}
		}
		prev_ref = now_ref;
		prev_shapes = b.shapes_fig;
		const Xform inv = G.inverse();
		for (int c = 0; c < b.cols; c++) {
			prev_roots[size_t(c)] = inv * b.roots[size_t(c)];
		}
	}
	MESSAGE("clip cut at ", t_cut, " s: least clearance over the margin ", clear * 1000.0f, " mm, unresolved ", unresolved, "; last frame moving more than ", kLipschitz,
			" x the body + ", kSlack * 1000.0f, " mm at ", last_jump, " s (most ", cut_move * 1000.0f, " mm); from ", t_cut + 0.5f, " s off the crossfaded course by ", off_after * 1000.0f, " mm");
	CHECK(clear >= -1e-5f);
	CHECK(unresolved == 0);
	CHECK(last_jump < t_cut + 0.5f);
	CHECK(off_after == 0.0f);
}

// M1 (docs/DESIGN.md 9): (a) and (d) over the course and the 32 perturbations. The columns, the hoops (over
// the larger of their limit and the limit x the row's geometric lower bound) and the cells' diagonals are
// measured, not judged: the reference binds none of them (v2.1; the physics does, docs/DESIGN.md 4).
TEST_CASE("reference: the course on the measuring figure, 32 perturbations: outside the shapes, continuous" * doctest::may_fail()) {
	const std::vector<Perturbation> perts = perturbations32();
	const int only = std::getenv("AF_ONLY") ? std::atoi(std::getenv("AF_ONLY")) : -1;
	const bool trace = std::getenv("AF_TEST_VERBOSE") != nullptr;
	std::vector<float> clear, vert, hoop, diag, lips, hoop_rest, hoop_limit, bound, back_run, back_stop, back_jump, ahead_min;
	int unresolved = 0, hoop_over = 0, diag_over = 0, jumps = 0;
	for (int k = 0; k < int(perts.size()); k++) {
		if (only >= 0 && k != only) {
			continue;
		}
		FigureReference f;
		f.grow = perts[size_t(k)].grow;
		const RunStats r = run_course(f, perts[size_t(k)].shift, 15.2f, trace);
		clear.push_back(r.clear);
		vert.push_back(r.vert);
		hoop.push_back(r.hoop);
		diag.push_back(r.diag);
		lips.push_back(r.lips);
		unresolved += r.unresolved;
		hoop_over += r.hoop_over;
		diag_over += r.diag_over;
		hoop_rest.push_back(r.hoop_rest);
		hoop_limit.push_back(r.hoop_limit);
		bound.push_back(r.bound);
		jumps += r.jumps;
		back_run.push_back(r.back.at("run"));
		back_stop.push_back(r.back.at("stop"));
		back_jump.push_back(r.back.at("jump"));
		float am = 1e9f;
		for (const char *ph : { "walk", "turn", "run", "stop", "jump" }) {
			am = std::min(am, r.ahead.at(ph));
		}
		ahead_min.push_back(am);
		char line[768];
		std::snprintf(line, sizeof(line),
				"run %d: clear %.2f mm (%s) | vert %.4f | hoop/max(limit, limit x bound) %.4f (%s), /limit %.3f, over rest %.3f, bound %.3f | diag/limit %.4f (%s) | move/body %.2f (%s) jumps %d | unresolved %d hoop_over %d diag_over %d | back run %.1f stop %.1f jump %.1f crouch %.1f cm, ahead min %.1f cm",
				k, r.clear * 1000.0f, r.clear_where.c_str(), r.vert, r.hoop, r.hoop_where.c_str(), r.hoop_limit, r.hoop_rest, r.bound, r.diag, r.diag_where.c_str(), r.lips, r.lips_where.c_str(), r.jumps, r.unresolved, r.hoop_over, r.diag_over,
				r.back.at("run") * 100.0f, r.back.at("stop") * 100.0f, r.back.at("jump") * 100.0f, r.back.at("crouch") * 100.0f, am * 100.0f);
		MESSAGE(line);
	}
	auto worst_min = [](const std::vector<float> &v) { return *std::min_element(v.begin(), v.end()); };
	auto worst_max = [](const std::vector<float> &v) { return *std::max_element(v.begin(), v.end()); };
	char sum[640];
	std::snprintf(sum, sizeof(sum),
			"%d runs (worst / median): clear %.2f / %.2f mm | vert %.4f | hoop/max(limit, limit x bound) %.4f / %.4f (/limit %.3f, over rest %.3f, bound %.3f) | diag/limit %.4f / %.4f | move/body %.2f / %.2f, jumps %d | unresolved %d, hoop_over %d, diag_over %d | back run %.1f stop %.1f jump %.1f cm | ahead min %.1f cm",
			int(clear.size()), worst_min(clear) * 1000.0f, median(clear) * 1000.0f, worst_max(vert), worst_max(hoop), median(hoop), worst_max(hoop_limit), worst_max(hoop_rest), worst_max(bound), worst_max(diag), median(diag), worst_max(lips), median(lips), jumps,
			unresolved, hoop_over, diag_over, worst_max(back_run) * 100.0f, worst_max(back_stop) * 100.0f, worst_max(back_jump) * 100.0f, worst_min(ahead_min) * 100.0f);
	MESSAGE(sum);
	CHECK(worst_min(clear) >= -1e-5f); // (a)
	CHECK(jumps == 0); // (d)
	CHECK(unresolved == 0);
	CHECK(worst_max(back_run) <= 0.15f);
	CHECK(worst_max(back_stop) <= 0.15f);
	CHECK(worst_max(back_jump) <= 0.15f);
	CHECK(worst_min(ahead_min) > 0.0f);
}

TEST_CASE("reference: time per frame on the course (one thread)" * doctest::may_fail()) {
	FigureReference f;
	const course::Course crs(15.3f);
	const int n = int(15.2f * 60.0f);
	const int reps = std::getenv("AF_REPS") ? std::atoi(std::getenv("AF_REPS")) : 20;
	std::vector<float> us;
	long steps = 0;
	std::vector<float> frame_steps;
	int frames = 0;
	for (int fr = 0; fr <= n; fr++, frames++) {
		const float t = fr / 60.0f;
		f.inputs(crs.figure(t), blend_pose(crs.pose(t)));
		const auto t0 = std::chrono::steady_clock::now();
		for (int k = 0; k < reps; k++) {
			f.update();
		}
		const auto t1 = std::chrono::steady_clock::now();
		us.push_back(float(std::chrono::duration<double, std::micro>(t1 - t0).count() / reps));
		steps += f.ref.stats().steps;
		frame_steps.push_back(float(f.ref.stats().steps));
	}
	std::vector<float> s = us;
	std::sort(s.begin(), s.end());
	double mean = 0.0;
	for (float v : us) {
		mean += v;
	}
	mean /= double(us.size());
	const float p99 = s[size_t(std::ceil(0.99 * s.size())) - 1];
	MESSAGE("reference (", f.cols, " x ", f.rows, ", ", FigureReference::kDrivers, " shapes): mean ", mean, " us, median ", s[s.size() / 2], " us, p99 ", p99, " us, max ", s.back(),
			" us; shape tests per frame ", double(steps) / double(frames), " (p99 ", [&] { std::vector<float> q = frame_steps; std::sort(q.begin(), q.end()); return q[size_t(std::ceil(0.99 * q.size())) - 1]; }(), ", max ", *std::max_element(frame_steps.begin(), frame_steps.end()), ")");
	CHECK(p99 <= 40.0f);
}

namespace {

// A lattice as an author's bones give it (UnityChanKAGURA's skirt: 11 columns of 4 to 6 rows): `cols`
// columns spread over `span` (2 pi: a closed ring; less: open at the front), each from a waistband of
// radius 0.15 m at y = 0 down to a hem of radius 0.24 m at y = -0.42 m, in its own number of rows (11
// columns: 13 cm apart at the hem). Two thigh capsules (radius 0.08 m) hang from hip joints 0.06 m to
// the sides and 0.12 m under the waistband, swung forward (about +X) by `swing_l` and `swing_r`.
struct AuthoredSkirt {
	Reference ref;
	ReferenceSettings rs;
	std::vector<int> rows;
	std::vector<Vec3> rest, roots;
	bool closed = true;
	float span = 2.0f * kPi;

	AuthoredSkirt(const std::vector<int> &rows_per_column, bool ring) : rows(rows_per_column), closed(ring) {
		const int cols = int(rows.size());
		span = closed ? 2.0f * kPi : 2.0f * kPi * 300.0f / 360.0f;
		for (int c = 0; c < cols; c++) {
			// front centre (+Z) at the middle of the open side; the columns spread evenly over the span
			const float a = closed ? 2.0f * kPi * float(c) / float(cols) : kPi + 0.5f * span * (2.0f * float(c) / float(cols - 1) - 1.0f);
			for (int r = 0; r < rows[size_t(c)]; r++) {
				const float t = float(r) / float(rows[size_t(c)] - 1);
				const float rad = 0.15f + 0.09f * t;
				rest.push_back(Vec3(rad * std::sin(a), -0.42f * t, rad * std::cos(a)));
			}
			roots.push_back(rest[rest.size() - size_t(rows[size_t(c)])]);
		}
		ref.build(rest, rows, closed);
	}
	static std::vector<RefShape> legs(float swing_l, float swing_r) {
		std::vector<RefShape> out;
		for (int s = 0; s < 2; s++) {
			const Vec3 hip(s == 0 ? 0.06f : -0.06f, -0.12f, 0.0f);
			const Quat q = Quat::from_axis_angle(Vec3(1, 0, 0), -(s == 0 ? swing_l : swing_r));
			out.push_back({ hip + q.rotate(Vec3(0.0f, -0.08f, 0.0f)), hip + q.rotate(Vec3(0.0f, -0.40f, 0.0f)), 0.08f, 0.08f });
		}
		return out;
	}
	void pose(float swing_l, float swing_r) {
		const std::vector<RefShape> sh = legs(swing_l, swing_r);
		ref.update(Xform(), roots.data(), sh.data(), int(sh.size()), rs);
	}
	// least (distance - margin) of the particles below the roots over the shapes
	float clear(float swing_l, float swing_r) const {
		const std::vector<RefShape> sh = legs(swing_l, swing_r);
		float worst = 1e9f;
		for (int c = 0; c < ref.columns(); c++) {
			for (int r = 1; r < ref.rows(c); r++) {
				for (const RefShape &s : sh) {
					float rad = 0.0f;
					const float dist = Reference::shape_distance(s, ref.position(c, r), rad); // (sets rad first)
					worst = std::min(worst, dist - ref.margin(c, r, rad, rs));
				}
			}
		}
		return worst;
	}
	float vert() const {
		float worst = 0.0f;
		for (int c = 0; c < ref.columns(); c++) {
			for (int r = 1; r < ref.rows(c); r++) {
				const float l0 = length(rest[size_t(ref.index(c, r))] - rest[size_t(ref.index(c, r - 1))]);
				worst = std::max(worst, std::fabs(length(ref.position(c, r) - ref.position(c, r - 1)) / l0 - 1.0f));
			}
		}
		return worst;
	}
	float hoop() const {
		float worst = 0.0f;
		for (int c = 0; c < ref.columns(); c++) {
			const int c2 = ref.next_column(c);
			for (int r = 0; c2 >= 0 && r < std::min(ref.rows(c), ref.rows(c2)); r++) {
				worst = std::max(worst, length(ref.position(c, r) - ref.position(c2, r)) / ref.hoop_rest(c, r));
			}
		}
		return worst;
	}
};

static void sweep_authored(AuthoredSkirt &s, const std::string &name) {
	s.pose(0.0f, 0.0f);
	float at_rest = 0.0f;
	for (size_t i = 0; i < s.rest.size(); i++) {
		at_rest = std::max(at_rest, length(s.ref.positions()[i] - s.rest[i]));
	}
	if (std::getenv("AF_TEST_VERBOSE")) {
		for (size_t i = 0; i < s.rest.size(); i++) {
			const float d = length(s.ref.positions()[i] - s.rest[i]);
			if (d > 1e-4f) std::printf("rest off i%d %.1f mm\n", int(i), d * 1000.0f);
		}
		std::printf("stats hoop_over %d diag_over %d unres %d\n",s.ref.stats().hoop_over, s.ref.stats().diag_over, s.ref.stats().unresolved);
	}
	CHECK(at_rest < 1e-4f);
	// a stride: the left thigh forward to 80 degrees, the right back to 30, in 400 steps
	float clear = 1e9f, vert = 0.0f, hoop = 0.0f, lips = 0.0f;
	int unresolved = 0;
	std::vector<Vec3> prev;
	const int n = 400;
	for (int k = 0; k <= n; k++) {
		const float u = float(k) / float(n);
		const float sl = 1.4f * u, sr = -0.52f * u;
		s.pose(sl, sr);
		unresolved += s.ref.stats().unresolved;
		clear = std::min(clear, s.clear(sl, sr));
		vert = std::max(vert, s.vert());
		hoop = std::max(hoop, s.hoop());
		if (!prev.empty()) {
			float move = 0.0f;
			for (size_t i = 0; i < prev.size(); i++) {
				move = std::max(move, length(s.ref.positions()[i] - prev[i]));
			}
			// the knee end of the thigh moves 0.40 * 1.4 / n per step
			lips = std::max(lips, move / (0.40f * 1.4f / float(n)));
		}
		prev = s.ref.positions();
	}
	float sag = 0.0f;
	for (int c = 0; c < s.ref.columns(); c++) {
		sag = std::max(sag, s.ref.margin(c, s.ref.rows(c) - 1, 0.1f, s.rs) - s.rs.particle_radius);
	}
	MESSAGE(name, ": at rest ", at_rest * 1000.0f, " mm off; over the stride: clear ", clear * 1000.0f, " mm, column edges off rest by ", vert, ", hoop ", hoop,
			", particle move / knee move ", lips, ", unresolved ", unresolved, "; the hem's sag over a 10 cm shape widens the margin by ", sag * 1000.0f, " mm");
	CHECK(clear >= -1e-5f);
	CHECK(vert < 1e-4f);
	CHECK(unresolved == 0);
}

} // namespace

TEST_CASE("reference: an author's lattice, columns of 4 to 6 rows, closed ring") {
	AuthoredSkirt s({ 5, 4, 6, 5, 4, 6, 5, 4, 6, 5, 4 }, true);
	// 11 columns round the hem 13 cm apart: the margin there grows by c^2 / 8r (the longest edge at the
	// particle: across to column 1's hem row, which is row 3)
	const Vec3 h0 = s.rest[size_t(s.ref.index(0, 4))], h1 = s.rest[size_t(s.ref.index(1, 3))];
	const float c = length(h0 - h1);
	MESSAGE("hem spacing ", c * 100.0f, " cm, margin over a 10 cm shape ", s.ref.margin(0, 4, 0.1f, s.rs) * 1000.0f, " mm");
	CHECK(s.ref.margin(0, 4, 0.1f, s.rs) - s.rs.particle_radius >= c * c / 0.8f - 1e-6f);
	// a row the next column does not reach has no hoop
	CHECK(s.ref.hoop_rest(0, 4) == 0.0f);
	CHECK(s.ref.hoop_rest(0, 3) > 0.0f);
	sweep_authored(s, "closed, 11 columns of 4 to 6 rows");
}

TEST_CASE("reference: an author's lattice open at the front") {
	AuthoredSkirt s({ 5, 5, 6, 6, 6, 6, 6, 5, 5 }, false);
	CHECK(s.ref.next_column(s.ref.columns() - 1) == -1);
	CHECK(s.ref.hoop_rest(s.ref.columns() - 1, 2) == 0.0f);
	sweep_authored(s, "open, 9 columns over 300 degrees");
	// the open edges keep finite normals that point away from the legs' side
	for (int c : { 0, s.ref.columns() - 1 }) {
		for (int r = 0; r < s.ref.rows(c); r++) {
			const Vec3 n = s.ref.normals()[size_t(s.ref.index(c, r))];
			CHECK(std::fabs(length(n) - 1.0f) < 1e-4f);
		}
	}
}

// (d), docs/DESIGN.md 3: the reference moves with the body, without jumps. A thigh swung forward in fine
// steps under a ring of 24 columns of 10 rows: no particle moves more than a few times the knee.
// (the hoop smoothing of 7c6d983 jumped here: 59.7 x the knee at step 1797, a pair out of reach in the
// column's plane became reachable only far round its circle)
TEST_CASE("reference: a thigh swung forward in fine steps moves the reference continuously") {
	AuthoredSkirt s(std::vector<int>(24, 10), true);
	std::vector<Vec3> prev;
	const int n = 3000;
	float lips = 0.0f;
	int at = -1;
	for (int k = 0; k <= n; k++) {
		const float u = float(k) / float(n);
		s.pose(1.4f * u, -0.3f * u);
		if (!prev.empty()) {
			float move = 0.0f;
			for (size_t i = 0; i < prev.size(); i++) {
				move = std::max(move, length(s.ref.positions()[i] - prev[i]));
			}
			const float l = move / (0.40f * 1.4f / float(n));
			if (l > lips) {
				lips = l;
				at = k;
			}
		}
		prev = s.ref.positions();
	}
	MESSAGE("24 x 10 ring, thigh to 80 degrees in ", n, " steps: largest particle move / knee move ", lips, " (step ", at, ")");
	CHECK(lips <= 4.0f);
}

// docs/DESIGN.md 3, step 4: the geometric lower bound of the hoop over the course (run 0), per phase
TEST_CASE("reference: the geometric lower bound of the hoop over the course") {
	FigureReference f;
	const course::Course crs(15.3f);
	std::map<std::string, int> over, frames;
	std::map<std::string, float> worst;
	std::map<std::string, std::string> where;
	FILE *dump = std::getenv("AF_BOUND_DUMP") ? std::fopen(std::getenv("AF_BOUND_DUMP"), "w") : nullptr; // exploring
	for (int fr = 0; fr <= int(15.2f * 60.0f); fr++) {
		const float t = float(fr) / 60.0f;
		f.inputs(crs.figure(t), blend_pose(crs.pose(t)));
		const std::vector<float> b = hoop_bounds(f);
		const std::string ph = course::label(t);
		frames[ph]++;
		int at = 0;
		for (int r = 1; r < f.rows; r++) {
			at = b[size_t(r)] > b[size_t(at)] ? r : at;
		}
		if (b[size_t(at)] > 1.0f) {
			over[ph]++;
		}
		if (b[size_t(at)] > worst[ph]) {
			worst[ph] = b[size_t(at)];
			char buf[64];
			std::snprintf(buf, sizeof(buf), "%.2f s row %d", t, at);
			where[ph] = buf;
		}
		if (dump != nullptr) {
			std::fprintf(dump, "%.4f %s", t, ph.c_str());
			for (float x : b) {
				std::fprintf(dump, " %.4f", x);
			}
			std::fputc(10, dump);
		}
	}
	if (dump != nullptr) {
		std::fclose(dump);
	}
	for (const auto &e : frames) {
		MESSAGE(e.first, ": frames ", e.second, ", bound over 1 in ", over[e.first], ", worst ", worst[e.first], " (", where[e.first], ")");
	}
}
