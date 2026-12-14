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
//  4. hoop smoothing: where two neighbours of a row are further apart than their rest distance times
//     1 + hoop_slack, the one lifted less is turned on out until they are not (outward only);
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
	float hoop_slack = 0.02f; // neighbours in a row may be this share over their rest distance
	int hoop_passes = 3;
	float max_angle = 3.14159265358979f; // furthest a segment turns out from the group's axis (rad)
	int max_steps = 64; // steps of the outward search per segment
	// each segment starts its outward search from the way to its own hung rest place (below a shape the
	// column heads back in to where it hangs) instead of from its hung rest angle
	bool toward_rest_place = false;
};

struct ReferenceStats {
	int unresolved = 0; // segments that found no place outside the shapes within max_angle
	int hoop_over = 0; // neighbours still further apart than allowed after the smoothing
	int steps = 0; // shape tests over the frame
};

class Reference {
public:
	// The rest lattice in the group's frame (the frame update() gets carries it to the world): the
	// columns one after another, rows[c] particles each (row 0 first). closed: the last column's
	// neighbour is the first. rest_down: the way the gravity pulls in the rest frame (a skirt standing: -Y).
	void build(const std::vector<Vec3> &rest, const std::vector<int> &rows, bool closed, const Vec3 &rest_down = Vec3(0.0f, -1.0f, 0.0f));
	// a lattice whose columns all have the same rows
	void build(const std::vector<Vec3> &rest, int columns, int rows, bool closed, const Vec3 &rest_down = Vec3(0.0f, -1.0f, 0.0f));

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
	// the margin (c, r) keeps outside a shape of radius `radius` at its nearest point
	float margin(int c, int r, float radius, const ReferenceSettings &s) const;
	const ReferenceStats &stats() const { return stats_; }

	// signed distance of p to a shape (< 0 inside) and the shape's radius at its nearest point
	static float shape_distance(const RefShape &sh, const Vec3 &p, float &radius);

private:
	float clearance(const Vec3 &p, int i, const RefShape *shapes, int shape_count, const ReferenceSettings &s);
	// the least angle from `theta` on that puts the segment's end outside the shapes
	float swing_out(const Vec3 &o, float len, const Vec3 &u, const Vec3 &v, float theta, int i, const RefShape *shapes, int shape_count, const ReferenceSettings &s);
	Vec3 place(int c, int r, float th, const Vec3 &u) const;

	std::vector<int> rows_, first_;
	int max_rows_ = 0;
	bool closed_ = true;
	Vec3 axis_rest_; // down the group, rest frame
	std::vector<Vec3> out_rest_; // per column: outward in its radial plane, rest frame
	std::vector<float> len_, theta_rest_; // per particle (row >= 1): the segment from the row above
	std::vector<float> down_rest_, out_rest_d_; // per particle: its rest place from its column's root, down the axis and out
	std::vector<float> hoop_rest_, sag_c2_; // per particle: rest distance to the next column; longest edge^2 for the sag
	float normal_sign_ = 1.0f;

	std::vector<Vec3> x_, n_, out_w_;
	std::vector<float> theta_;
	ReferenceStats stats_;
};

} // namespace af
