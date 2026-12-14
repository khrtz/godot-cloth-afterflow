// Cloth mesh constraints for a lattice of particles (a skirt solved as a coarse cloth). Engine
// independent; the particles themselves live in the System that owns the cloth (it integrates them,
// collides them and carries them with the character), the cloth only moves positions.
//
// The lattice: columns x rows, particle (c, r) of the owner's arrays at first[c] + r. Row 0 follows the
// animation (the waistband). Each cell is cut into two triangles, A B C and B D C where c + r is even,
// A B D and A D C where it is odd (A = (c, r), B = (c + 1, r), C = (c, r + 1), D = (c + 1, r + 1));
// closed = the last column joins the first (a ring).
//
// Constraints, XPBD (M. Macklin, M. Mueller, N. Chentanez, MIG 2016) with the Lagrange multipliers kept
// through the passes of one step and cleared at its start:
// * every triangle edge, by kind: down a column it does not stretch (stretch_compliance; the rows within
//   top_length of the fixed one may stretch by top_stretch: the band a lifted thigh pulls on); across a
//   row (round a skirt) it is free up to hoop_stretch over its rest length (pleats opening) and hard
//   beyond; a diagonal is free within shear_range of its rest length and soft beyond; shorter than its
//   rest length every edge is soft (compress_compliance), so the cloth folds instead of standing as a
//   board;
// * bending: the dihedral angle on every inner edge returns to its angle in the animated pose
//   (R. Bridson, S. Marino, R. Fedkiw, "Simulation of clothing with folds and wrinkles", SCA 2003), as
//   C = 2 sin((theta - theta0) / 2) scaled per hinge by sqrt(3 |e|^2 / (A1 + A2)) (Bridson 2003, 4): the
//   same as theta - theta0 for small folds, and without the turn of its pull at theta - theta0 = pi that a
//   constraint on the angle itself has (a fold closed flat on itself was flung through it and back);
// * long range attachment: each particle stays within its geodesic rest distance down the column from
//   the fixed row (times 1 + tether_slack), an upper bound only (T. Kim, N. Chentanez, M. Mueller-Fischer,
//   "Long Range Attachments", SCA 2012).
#pragma once

#include "af_math.h"

#include <cstdint>
#include <vector>

namespace af {

struct ClothParams {
	float stretch_compliance = 0.0f; // edges longer than at rest (m/N with unit mass); 0 = rigid
	float compress_compliance = 1e-4f; // edges shorter than at rest
	float bend_compliance = 0.1f; // rad per unit force; < 0 = off
	float tether_slack = 0.1f; // fraction over the geodesic rest distance; < 0 = off
	int passes = 2; // Gauss-Seidel passes over the edges per step
	float hoop_stretch = 0.0f; // across the rows: free up to this fraction over the rest length
	float shear_range = 0.0f; // diagonals: free within this fraction of the rest length
	float shear_compliance = 1e-4f; // diagonals beyond the free range
	float top_length = 0.0f; // m down from the fixed row where the columns may stretch by top_stretch
	float top_stretch = 0.10f;
	// constraint damping of the soft constraints (XPBD eq. 26), a time (s): beta = damping / compliance
	// (proportional to the stiffness, gamma = damping / h), against the motion along each constraint
	// since the start of the step (x - x_prev). 0 = off; hard constraints (compliance 0) get none
	float damping = 0.0f;
};

class Cloth {
public:
	struct Edge {
		int a = 0, b = 0;
		float rest = 0.0f;
		uint8_t kind = 0; // 0 down a column, 1 across a row, 2 diagonal
		float from_root = 0.0f; // rest distance of its upper end from the fixed row (columns)
	};
	struct Hinge {
		int w1 = 0, w2 = 0, e0 = 0, e1 = 0; // wings and the shared edge e0 -> e1
		float scale = 1.0f; // sqrt(3 |e|^2 / (A1 + A2)) of the rest triangles (set_rest)
	};

	// Topology of a lattice; first[c] = particle of (c, 0) in the owner's arrays.
	void build(const std::vector<int> &first, int rows, bool closed);
	// Rest lengths of the edges and the geodesic tether lengths from rest positions (owner's indexing).
	void set_rest(const std::vector<Vec3> &rest);
	void begin_step(); // clears the multipliers
	// x_prev: positions at the start of the step (for the damping)
	void solve_edges(std::vector<Vec3> &x, const std::vector<Vec3> &x_prev, const std::vector<float> &w, float h, const ClothParams &p);
	void solve_bending(std::vector<Vec3> &x, const std::vector<Vec3> &x_prev, const std::vector<float> &w, const std::vector<Vec3> &anim, float h, const ClothParams &p);
	void solve_tethers(std::vector<Vec3> &x, const std::vector<float> &w, const ClothParams &p) const;

	// Orthonormal frame of the surface at (c, r): +Y down the column, +Z across the surface's normal
	// (the sign follows the lattice's orientation, the same for every pose).
	Quat frame(const std::vector<Vec3> &pos, int c, int r) const;

	int columns() const { return int(first_.size()); }
	int rows() const { return rows_; }
	bool closed() const { return closed_; }
	int particle(int c, int r) const { return first_[c] + r; }
	const std::vector<Edge> &edges() const { return edges_; }
	const std::vector<Hinge> &hinges() const { return hinges_; }

private:
	std::vector<int> first_;
	int rows_ = 0;
	bool closed_ = false;
	std::vector<Edge> edges_;
	std::vector<float> edge_lambda_;
	std::vector<Hinge> hinges_;
	std::vector<float> hinge_lambda_;
	std::vector<float> tether_rest_; // per lattice particle (c * rows + r)
	struct Tether {
		int p = 0, root = 0;
		float rest = 0.0f;
	};
	std::vector<Tether> tethers_;
	int tether_columns_ = 2; // roots of this many columns on each side
};

} // namespace af
