// The reference of a surface group (a skirt, a cape, a sleeve): the shape the cloth takes this frame,
// worked out from this frame's pose and the group's driver shapes alone (docs/DESIGN.md, 3). It keeps
// no history: the same input gives the same reference, whatever came before.
//
// The lattice is the author's bones as they are (docs/DESIGN.md 3, "作者の骨をそのまま使う場合"):
// columns of particles, each with its own number of rows (row 0 is the root: a waistband, the
// shoulders; it follows the animation), the columns side by side round a ring that is closed or open
// (a skirt open at the front). Particle (c, r) is at first(c) + r. Built every frame from the root
// down, one row at a time over all the columns that reach it:
//  1. root: row 0 where it is animated;
//  2. hang: the rest shape carried by the group's frame, then turned about the roots toward the gravity
//     (a share of the turn that takes the group's axis to the gravity), so a pelvis tipped forward does
//     not swing the hem back;
//  3. outward swing: each column is a chain in its own radial plane (the group's axis and the column);
//     the segment to row r keeps its rest length and turns from where it hangs (step 2) outward, never
//     inward, by the least angle that keeps its lower end the margin outside every driver shape;
//  4. nothing more (v2.1): the hoops are not bound by the reference; the physics keeps them within the
//     pleats' opening (measured on the mesh, `hoop_open`; else rest x (1 + hoop_slack)) with history.
//     The reference is the bound of the max distance and the place to put the cloth on a teleport. The
//     hoops and the diagonals are measured, not bound;
//  5. margin: the particle's radius plus the sag of a straight edge over a round shape: an edge of
//     length c between two particles on a cylinder of radius r cuts c^2 / 8r into it. The render mesh
//     runs straight between the bones, so where the author's columns are far apart the margin grows
//     (11 columns 11 cm apart at the hem: 15 mm more over a 10 cm thigh);
//  6. normals from the neighbours across and down, pointing away from the body.
#pragma once

#include "af_math.h"

#include <vector>

namespace af {

// A driver shape: a capsule from a to b with radius ra at a and rb at b (a sphere: a == b, ra).
struct RefShape {
	Vec3 a, b;
	float ra = 0.0f, rb = 0.0f;
};

struct ReferenceSettings {
	Vec3 gravity_dir = Vec3(0.0f, -1.0f, 0.0f); // unit
	float hang = 1.0f; // share of the turn toward the gravity (0 = carried by the frame as at rest)
	float particle_radius = 0.015f;
	float hoop_slack = 0.02f; // where the lattice has no measured opening: neighbours in a row may be this share over their rest distance
	float max_angle = 3.14159265358979f; // furthest a segment turns out from the group's axis (rad)
	int max_steps = 256; // steps of the outward search per segment (a circle running just inside a shape takes many)
	float min_step = 2e-3f; // the least step of the outward search (rad)
	float angle_tolerance = 1e-3f; // the outward search's last step is halved down to this (rad; 0.07 mm at 7 cm)
	float closure_cap = 0.0f; // exploring: > 0, a segment is put over every shape it meets out to this angle (rad)
	// each segment starts its outward search from the way to its own hung rest place (below a shape the
	// column heads back in to where it hangs) instead of from its hung rest angle
	bool toward_rest_place = false;
};

struct ReferenceStats {
	int unresolved = 0; // segments that found no place outside the shapes within max_angle
	int hoop_over = 0; // neighbours further apart than their limit
	int diag_over = 0; // cell diagonals longer than both rows' pleats open let them be (measured, not bound)
	int steps = 0; // shape tests over the frame
};

class Reference {
public:
	// The rest lattice in the group's frame (the frame update() gets carries it to the world): the
	// columns one after another, rows[c] particles each (row 0 first). closed: the last column's
	// neighbour is the first. rest_down: the way the gravity pulls in the rest frame (a skirt standing: -Y).
	// hoop_open: per particle (as rest), how far the cloth from it to the next column's particle of the
	// row lets the hoop open, over their rest distance (the pleats; 0 or none: 1 + hoop_slack)
	void build(const std::vector<Vec3> &rest, const std::vector<int> &rows, bool closed, const Vec3 &rest_down = Vec3(0.0f, -1.0f, 0.0f),
			const std::vector<float> &hoop_open = {});
	// a lattice whose columns all have the same rows
	void build(const std::vector<Vec3> &rest, int columns, int rows, bool closed, const Vec3 &rest_down = Vec3(0.0f, -1.0f, 0.0f),
			const std::vector<float> &hoop_open = {});

	// frame: the group's frame this frame (rest -> world); roots: row 0 as animated (one per column);
	// shapes: the driver shapes (world).
	void update(const Xform &frame, const Vec3 *roots, const RefShape *shapes, int shape_count, const ReferenceSettings &s);

	int columns() const { return int(rows_.size()); }
	int rows(int c) const { return rows_[size_t(c)]; }
	int max_rows() const { return max_rows_; }
	bool closed() const { return closed_; }
	int index(int c, int r) const { return first_[size_t(c)] + r; }
	int size() const { return int(x_.size()); }
	// the next column round the ring (-1 past the end of an open one)
	int next_column(int c) const { return c + 1 < columns() ? c + 1 : (closed_ ? 0 : -1); }
	const std::vector<Vec3> &positions() const { return x_; }
	const std::vector<Vec3> &normals() const { return n_; }
	const Vec3 &position(int c, int r) const { return x_[size_t(index(c, r))]; }
	// lift of the segment ending at (c, r) over where it hangs (rad)
	float lift(int c, int r) const { return theta_[size_t(index(c, r))] - theta_rest_[size_t(index(c, r))]; }
	// rest distance of (c, r) to (next_column(c), r); 0 where there is none (the end of an open ring, a
	// row the next column does not reach)
	float hoop_rest(int c, int r) const { return hoop_rest_[size_t(index(c, r))]; }
	// the longest (c, r) to (next_column(c), r) may be (the pleats open)
	float hoop_limit(int c, int r, const ReferenceSettings &s) const;
	// the longest either diagonal of the cell between columns c and next_column(c), rows r - 1 and r, may
	// be (r >= 1; both rows' pleats open, the cell not sheared)
	float diag_limit(int c, int r, const ReferenceSettings &s) const;
	// the margin (c, r) keeps outside a shape of radius `radius` at its nearest point
	float margin(int c, int r, float radius, const ReferenceSettings &s) const;
	const ReferenceStats &stats() const { return stats_; }

	// signed distance of p to a shape (< 0 inside) and the shape's radius at its nearest point. A shape is
	// a tapered capsule (round cone): the union of the spheres along a-b, radius ra at a to rb at b.
	static float shape_distance(const RefShape &sh, const Vec3 &p, float &radius);
	// the place (0 at a, 1 at b) of the shape's sphere p is nearest
	static float round_cone_t(const RefShape &sh, const Vec3 &p);
	// The obstacle field of a row (docs/DESIGN.md 3, step 4 (1)): the least distance X out from a column's
	// root o (along v, in the plane of v and u, u down the group) such that the row's particle, at path
	// length s from the root, is clear of the shape however its column bends: the particle is somewhere
	// on the segment at X from depth 0 (the root) to sqrt(s^2 - X^2) (a straight column), and every
	// point of that segment, and of those further out, is outside the shape's radius r grown by
	// a + b / max(r, 2 cm) (the margin: the particle's radius and the sag). Only the outer side counts:
	// the row goes round a shape or over it, never inside between shapes. The capsule is taken as spheres
	// half its least radius apart, each grown by the dent between two. -1e30: the shape does not matter.
	static float least_reach(const RefShape &sh, const Vec3 &o, const Vec3 &u, const Vec3 &v, float s, float a, float b);
	// one sphere's part of it: the X past which the segment at X (depth 0 to sqrt(s^2 - X^2)) misses the
	// disk of centre ax out, yc down and radius r (-1e30: it never meets it)
	static float disk_reach(float ax, float yc, float r, float s);

private:
	// least (distance - margin) of p over the shapes particle i may meet this frame; worst: that shape
	float clearance(const Vec3 &p, int i, const RefShape *shapes, const ReferenceSettings &s, int *worst = nullptr);
	// the shapes particle i (row >= 1) may meet this frame: those its sphere round the particle above reaches
	void gather_candidates(int c, int r, const RefShape *shapes, const ReferenceSettings &s);
	// the least angle from `theta` on that puts the segment's end outside the shapes
	// (cs, sn: cos and sin of theta)
	float swing_out(const Vec3 &o, float len, const Vec3 &u, const Vec3 &v, float theta, float cs, float sn, int i, const RefShape *shapes, const ReferenceSettings &s);
	Vec3 place(int c, int r, float th, const Vec3 &u) const;

	std::vector<int> rows_, first_;
	int max_rows_ = 0;
	bool closed_ = true;
	Vec3 axis_rest_; // down the group, rest frame
	std::vector<Vec3> out_rest_; // per column: outward in its radial plane, rest frame
	std::vector<float> len_, theta_rest_; // per particle (row >= 1): the segment from the row above
	std::vector<float> cos_rest_, sin_rest_; // per particle: of theta_rest_
	std::vector<float> down_rest_, out_rest_d_; // per particle: its rest place from its column's root, down the axis and out
	std::vector<float> hoop_rest_, sag_c2_; // per particle: rest distance to the next column; longest edge^2 for the sag
	std::vector<float> hoop_open_; // per particle: the pleats' opening to the next column (0: 1 + hoop_slack)
	std::vector<float> diag_rest_; // per particle (row >= 1): the longer rest diagonal of its cell to the next column
	float normal_sign_ = 1.0f;

	std::vector<Vec3> x_, n_, out_w_;
	std::vector<float> theta_;
	std::vector<int> column_cand_, cand_; // this frame: per column / per particle, the shapes it may meet
	// this frame, per shape: the round cone's constants (round_cone_t) for the narrow phase
	struct ShapeFrame {
		Vec3 a, e; // a, and the unit axis (zero for a sphere or one sphere holding the other)
		float L = 0.0f, inv_L = 0.0f, k = 0.0f; // the axis' length, 1 / L, and s / sqrt(1 - s^2), s = (ra - rb) / L
		float ra = 0.0f, dr = 0.0f, rmax = 0.0f; // radius at a, rb - ra, the larger radius
		float t_fixed = -1.0f; // >= 0: the nearest sphere is always this one (a sphere; one holding the other)
	};
	std::vector<ShapeFrame> sf_;
	std::vector<int> column_from_; // this frame, with column_cand_: the first row that can reach the shape (ascending per column)
	std::vector<float> path_; // per particle: its path length from its column's root at rest
	std::vector<float> in_most_; // per column: the furthest in (against out_w) any of its particles can be from its root
	std::vector<int> col_first_, col_count_; // per column: its run in column_cand_
	std::vector<int> cand_first_, cand_count_; // per particle: its run in cand_
	ReferenceStats stats_;
};

} // namespace af
