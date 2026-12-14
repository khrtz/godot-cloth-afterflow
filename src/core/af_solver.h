// XPBD solver for bone chains (hair, skirts, capes, accessories). Engine independent.
//
// One System holds everything that moves together with one character: groups of chains, colliders,
// the inertia settings and the fixed internal time step. The engine layer fills the per-frame inputs
// (animated particle positions and bone rotations, collider transforms, the character's root
// transform) once per frame, calls advance(dt) and reads the output bone rotations back.
//
// Time: a fixed internal step h (default 1/240 s). Frame time is accumulated and the solver runs as
// many whole steps as fit. Inputs are interpolated between the previous and the current frame for
// every step, so the result does not depend on the frame rate (up to the interpolation of the input).
//
// References: M. Macklin, M. Mueller, N. Chentanez, "XPBD: Position-Based Simulation of Compliant
// Constrained Dynamics", MIG 2016. M. Macklin et al., "Small Steps in Physics Simulation", SCA 2019.
#pragma once

#include "af_cloth.h"
#include "af_math.h"

#include <cstdint>
#include <vector>

namespace af {

enum class GroupKind : uint8_t {
	Chains = 0, // independent chains (hair strands, ribbons, tails)
	Ring = 1, // chains around a closed loop (skirt): neighbours are linked, the last links to the first
	Sheet = 2, // chains side by side in an open sheet (cape): neighbours are linked, no wrap
};

enum class ColliderShape : uint8_t {
	Sphere = 0, // centre at the collider origin, radius_a
	Capsule = 1, // segment from (0, -half_height, 0) to (0, +half_height, 0); radius_a at -Y, radius_b at +Y
	Box = 2, // centred box, half_extents
	Plane = 3, // infinite plane through the origin, normal +Y (particles stay on the +Y side)
};

enum class TeleportMode : uint8_t {
	Reset = 0, // put every particle on the animated pose, velocities zero
	Keep = 1, // carry the particles rigidly with the root (keep the current swing)
};

// Values for one dynamic particle (the joint of a chain bone, or the tip). Filled by the engine layer
// from per-group base values and root-to-tip curves.
struct ParticleParams {
	float inv_mass = 1.0f;
	float radius = 0.02f; // collision radius (m)
	float drag = 1.0f; // velocity damping (1/s): v *= exp(-drag * h)
	float stiffness = 2.0f; // shape restoring frequency (Hz) towards the animated shape; 0 = off
	float angle_limit = 0.0f; // largest angle (rad) from the animated direction; 0 = off
	float tether = 0.0f; // largest distance (m) from the animated position; 0 = off
	float gravity_scale = 1.0f;
	float wind_scale = 1.0f;
	float friction = 0.3f; // Coulomb-like friction on colliders (0..1)
	float backstop = -1.0f; // how far (m) the particle may go inside its animated position; < 0 = off
	float weight = 1.0f; // physics weight of the bone that ends at this particle (0 = animation only)
};

struct GroupSettings {
	GroupKind kind = GroupKind::Chains;
	// stretch of the chain segments
	float stretch_compliance = 0.0f; // m/N with unit mass; 0 = rigid
	float max_stretch = 0.05f; // hard upper limit, fraction of the rest length
	// the first top_length (m) of each chain below its root may stretch up to top_max_stretch freely
	// (the band under a waistband that a lifted thigh pulls on); 0 = off
	float top_length = 0.0f;
	float top_max_stretch = 0.10f;
	// links between neighbouring chains (Ring / Sheet)
	float link_compliance = 1e-5f;
	float link_max_stretch = 0.10f; // allowed stretch before the link pulls (fraction)
	float link_max_compress = 0.6f; // allowed shrinking before the link pushes (fraction): cloth folds
	bool link_diagonal = true; // shear links (row j to row j+1 of the neighbour)
	float diagonal_compliance = 1e-4f; // the shrinking side; stretching is a hard limit (link_max_stretch)
	// bending of the cloth surface (Ring / Sheet): the angle between the two triangles on each inner edge
	// of the chain lattice returns to its animated angle; compliance in rad / unit force, < 0 = off
	float bend_compliance = 0.1f;
	// cloth mesh (Ring / Sheet): the lattice is solved as a cloth (af_cloth.h) instead of chains: every
	// bone is a particle (no tip beyond the last bone), triangle edges stiff on stretching and soft on
	// shrinking (stretch_compliance / compress_compliance), dihedral bending (bend_compliance), a
	// geodesic tether from the fixed row (tether_slack, < 0 = off); the output places every bone on its
	// particle and turns it with the surface, so a stretch shows in the mesh skinned to the bones
	bool cloth_mesh = false;
	float compress_compliance = 1e-4f;
	float tether_slack = 0.1f;
	int cloth_passes = 2;
	// steps of this group per system step (shorter steps for a cloth mesh without making the chains
	// pay for them); 1 = the system's step
	int substeps = 1;
	// the most the shapes move a particle in a step beyond their own motion, as a speed (m/s); 0 = off.
	// Not for a cloth mesh (its contacts are constraints of its own solve)
	float max_push_speed = 0.0f;
	float hoop_stretch = 0.0f; // cloth mesh: across the rows, free up to this fraction (pleats opening)
	float cloth_damping = 0.0f; // cloth mesh: damping time (s) of its soft constraints (XPBD eq. 26, af_cloth.h)
	// cloth mesh (Ring): how far the animated lattice below the waistband is turned to hang from it the
	// way it hangs at rest (its axis, the waistband's normal, turned to the gravity's direction), each
	// column about its root; 0 = as animated, carried rigidly by the pelvis (a sprint's 23 degree pitch
	// swings a rigid hem 20-25 cm back, and the max distance holds the cloth to it), 1 = hanging
	float hang_reference = 0.0f;
	float shear_range = 0.0f; // cloth mesh: diagonals free within this fraction, soft beyond
	// inertia (fraction of the root motion that the particles simply follow)
	// trust in the animated drape where it hangs: a segment the animation draws hanging (pointing
	// down) loses this share of the gravity across it, as the drawing already hangs; a segment the
	// pose lifts sideways (a cape on a back bent forward, hair of a lowered head) keeps the gravity and
	// its shape spring softens by this share, so it falls instead of standing out like a board. Both
	// go with the square of the segment's downward slope. 0 = plain gravity and springs
	float gravity_falloff = 0.0f;
	float follow_move = 0.6f; // 0 = world space, 1 = moves rigidly with the root
	float follow_rotate = 0.6f;
	float max_move_speed = 4.0f; // m/s of root motion the particles feel at most; the rest is followed
	float max_rotate_speed = 6.0f; // rad/s, same for turning
	float max_particle_speed = 8.0f; // m/s relative to the root
	// collisions
	uint32_t collision_mask = 0xFFFFFFFFu;
	bool edge_collision = true; // chain segments and links against spheres and capsules
	bool self_collision = false; // particles of non-neighbouring chains keep apart
	uint32_t mutual_layer = 0; // groups that share a bit here collide with each other's particles
	// layering: bit k set = this group lies over group k (a cape over a skirt). Its particles stay on
	// the outer side of that group's chain segments (outward from the group's axis), one way: the
	// group under it does not feel them
	uint32_t outside_groups = 0;
	// output
	float twist_to_surface = 1.0f; // Ring / Sheet: turn the bones so the cloth surface does not flip
	float influence = 1.0f; // physics weight of the whole group
	bool backstop_enabled = false; // uses the group's backstop frame input (axis along its +Y)
};

// Where the cloth of a Ring / Sheet group belongs relative to a round shape; a particle inside is
// pushed out on that side however deep it is (one-sided), never through the shape the shortest way.
enum class ClothSide : uint8_t {
	Root = 0, // the side of the chain's root, which the cloth hangs from (limbs: a thigh in a skirt)
	Radial = 1, // away from the group's axis (the body under the cloth: hips, waist, torso)
	Nearest = 2, // the nearest way out (two-sided)
};

struct ColliderDesc {
	ColliderShape shape = ColliderShape::Sphere;
	ClothSide cloth_side = ClothSide::Root;
	float radius_a = 0.05f;
	float radius_b = 0.05f;
	float half_height = 0.1f;
	Vec3 half_extents = Vec3(0.1f, 0.1f, 0.1f);
	uint32_t layer = 1;
	bool enabled = true;
};

struct SystemSettings {
	float step = 1.0f / 240.0f; // internal time step (s)
	int max_substeps = 8; // per frame; frame time beyond this is dropped (no explosion after a hitch)
	int iterations = 1; // constraint + collision passes per step (small steps: 1)
	Vec3 gravity = Vec3(0.0f, -9.8f, 0.0f);
	float teleport_distance = 1.0f; // root jump in one frame that resets (m); <= 0 = off
	float teleport_angle = 1.0471976f; // root turn in one frame that resets (rad); <= 0 = off
	TeleportMode teleport_mode = TeleportMode::Reset;
	bool extrapolate = true; // carry the last step's state to the frame time (removes up to one step of lag)
};

struct WindState {
	Vec3 velocity; // m/s, acceleration given to particles with wind_scale 1
	float turbulence = 0.0f; // 0..1, relative strength of the gusts
	float frequency = 0.6f; // Hz of the gusts
};

struct Stats {
	int substeps = 0;
	bool reset = false;
	bool teleported = false;
	int contacts = 0;
	int point_tests = 0; // point / shape pairs past the bounds test (this frame)
	int edge_tests = 0; // edge / shape pairs past the bounds test
	int pinched = 0; // cloth particles pinched between two shapes (last step)
};

class System {
public:
	System() = default;

	// ----- building (call clear(), add groups, chains and colliders, then finalize()) -----
	void clear();
	int add_group(const GroupSettings &settings);
	// A chain of bone_count bones: bone_count + 1 particles (the head of every bone plus the tip); in a
	// cloth_mesh group bone_count particles (the heads only). The first particle (head of the first
	// bone) follows the animation. Returns the chain index.
	int add_chain(int group, int bone_count, int subdivisions = 1);
	int add_collider(const ColliderDesc &desc);
	void finalize();

	SystemSettings &settings() { return settings_; }
	const SystemSettings &settings() const { return settings_; }
	GroupSettings &group(int g) { return groups_[g].settings; }
	const GroupSettings &group(int g) const { return groups_[g].settings; }
	ColliderDesc &collider(int c) { return colliders_[c].desc; }
	// the cloth of a cloth_mesh group (nullptr otherwise); valid after finalize()
	const Cloth *cloth(int g) const { return groups_[g].cloth >= 0 ? &cloths_[size_t(groups_[g].cloth)] : nullptr; }
	int group_count() const { return int(groups_.size()); }
	int chain_count() const { return int(chains_.size()); }
	int collider_count() const { return int(colliders_.size()); }
	int particle_count() const { return int(x_.size()); }
	int bone_count() const { return int(bone_chain_.size()); }

	// Particle p of chain c (0 = head of the first bone, bone_count = tip).
	int chain_first_particle(int c) const { return chains_[c].first_particle; }
	// particle of joint k of a chain (k = 0 root .. bones = tip); with subdivisions the particles in
	// between are collision particles of their own, placed on the segment in the animated pose
	int chain_joint(int c, int k) const { return chains_[c].first_particle + k * chains_[c].sub; }
	int chain_subdivisions(int c) const { return chains_[c].sub; }
	int chain_particle_count(int c) const { return chains_[c].count; }
	int chain_first_bone(int c) const { return chains_[c].first_bone; }
	int chain_group(int c) const { return chains_[c].group; }
	// a cloth mesh's chain: how far (m) its shown end reaches beyond the last particle (the last bone's
	// length; the engine turns that bone with the surface). The point there, on the line from the
	// particle before, takes part in the contacts and moves the last particle; 0 = none
	float &chain_tip_length(int c) { return chains_[c].tip; }
	ParticleParams &params(int particle) { return params_[particle]; }
	int link_count() const { return int(links_.size()); }
	void link(int i, int &a, int &b, bool &diagonal) const {
		a = links_[i].a;
		b = links_[i].b;
		diagonal = links_[i].diagonal;
	}

	// ----- per-frame input (current frame; the previous frame is kept internally) -----
	Vec3 &anim_position(int particle) { return anim_cur_[particle]; } // world space
	// the animated place the last step used (a cloth mesh's is held outside the limbs), world space
	const Vec3 &reference_position(int particle) const { return anim_step_[size_t(particle)]; }
	// the lattice at rest (world scale, any frame): with it the links keep the rest distances between
	// neighbouring chains, not the animated ones (which leg sync stretches); set after finalize()
	Vec3 &bind_position(int particle) { return bind_[particle]; }
	void set_bind_valid(bool p_valid);
	Quat &anim_rotation(int bone) { return anim_rot_cur_[bone]; } // world space, bone basis
	Xform &collider_transform(int c) { return colliders_[c].cur; }
	Xform &root_transform() { return root_cur_; }
	Xform &backstop_frame(int g) { return groups_[g].backstop_cur; }
	Vec3 &external_acceleration() { return external_; }
	WindState &wind() { return wind_; }

	// Adds a velocity change (m/s) to every simulated particle (an impulse: a hit, a landing).
	void add_velocity(const Vec3 &dv) {
		for (size_t i = 0; i < v_.size(); i++) {
			if (w_[i] > 0.0f) {
				v_[i] += dv;
			}
		}
	}
	// Snap to the animated pose on the next advance() (no one-frame delay).
	void reset() { reset_pending_ = true; }
	// Advance by one frame of length dt (s).
	void advance(float dt);

	// ----- output -----
	const Vec3 &position(int particle) const { return x_[particle]; } // simulation state (world)
	const Vec3 &output_position(int particle) const { return out_x_[particle]; } // shown pose (world)
	const Quat &output_rotation(int bone) const { return out_rot_[bone]; } // world
	const Vec3 &velocity(int particle) const { return v_[particle]; }
	const Stats &stats() const { return stats_; }
	double sim_time() const { return sim_time_; }

private:
	struct Group {
		GroupSettings settings;
		int first_chain = 0;
		int chain_count = 0;
		int first_link = 0;
		int link_count = 0;
		Xform backstop_prev, backstop_cur, backstop_step;
		// axis the cloth hangs around, this step: for a ring the centre of its roots and the mean
		// direction of the first segments; otherwise the backstop bone's origin and +Y
		Vec3 axis_o, axis_u;
		int cloth = -1; // index into cloths_ (cloth_mesh groups)
	};
	struct Chain {
		int group = 0;
		int first_particle = 0;
		int count = 0; // particles (bones + 1)
		int first_bone = 0;
		int index_in_group = 0;
		int sub = 1; // particles per bone (1 = the joints only)
		float tip = 0.0f; // cloth mesh: the shown end beyond the last particle (m)
	};
	struct Collider {
		ColliderDesc desc;
		Xform prev, cur, step0, step1, last; // last = pose at the end of the last solved step
		Xform prev_l, cur_l; // prev / cur in the root frame, once per frame
		// world-space geometry of step0 / step1, made once per step by prepare_collider()
		Vec3 a0, b0, a1, b1; // capsule / sphere axis ends
		float rb = 0.0f; // radius at b
		Vec3 normal; // plane
		Xform inv1; // box
		Vec3 lo, hi; // bounds of both poses plus the margin
		float move = 0.0f; // how far the axis moved during the step (tunnelling is only possible beyond the radius)
		Vec3 fa, fb; // round shapes: the axis ends where the frame starts (the cloth contacts are made there)
		Quat swing0, swing1; // the turn of the axis from fa -> fb to step0 / step1
		bool bounded = true;
	};
	struct Link {
		int a = 0, b = 0;
		int group = 0;
		bool diagonal = false;
	};
	// two triangles of the chain lattice on a shared edge e0 -> e1, wings w1 and w2
	struct Hinge {
		int w1 = 0, w2 = 0, e0 = 0, e1 = 0;
		int group = 0;
	};

	void snap_to_animation();
	void fill_between(std::vector<Vec3> &pos) const; // particles between joints: on the segment
	void substep(float s0, float s1, float h);
	void apply_inertia(const Xform &c0, const Xform &c1, float h);
	void hang_reference(const Group &g);
	void predict(float h);
	void solve_soft(float h); // shape spring, angle limit, bending, tether, backstop
	void solve_stretch();     // chain segments: hard upper limit and the (near) rigid length
	void solve_links(float h); // neighbouring chains: hard on stretching, soft on shrinking
	void solve_bending(float h);
	void solve_tether_backstop(bool cloth); // the groups with a cloth mesh, or the others
	Vec3 cloth_side(int group, const Vec3 &root, const Vec3 &anim, const Vec3 &cur, const Collider &col, bool roots_only = false) const;
	void collide_point_sided(int p, const Collider &col, const Vec3 &side, bool record);
	void solve_collisions(bool record_contacts);
	void update_velocities(float h);
	void solve_self_collisions();
	void collide_layers();
	void compute_output(float extra_time, float last_h);
	void collide_point(int p, const Collider &col, bool record);
	bool edge_may_touch(int a, int b, const Collider &col) const;
	void collide_edge(int a, int b, const Collider &col, const Vec3 *outward = nullptr); // after edge_may_touch()
	float collision_push(const Vec3 &x, const Vec3 &x_prev, const Collider &col, float r, Vec3 &out_push) const;
	void prepare_collider(Collider &col) const;
	float margin_ = 0.0f; // largest particle radius (collider bounds are grown by it)

	SystemSettings settings_;
	std::vector<Group> groups_;
	std::vector<Chain> chains_;
	std::vector<Collider> colliders_;
	std::vector<Link> links_;
	std::vector<Hinge> hinges_;
	std::vector<Cloth> cloths_;
	void solve_cloth(int gi, float h);
	void cloth_output();
	std::vector<Vec3> bind_;
	bool bind_valid_ = false;

	// particles (SoA)
	std::vector<Vec3> x_, v_, x_prev_, out_x_;
	std::vector<Vec3> anim_prev_, anim_cur_, anim_step_;
	std::vector<float> shape_scale_; // per particle, this step: softening of the shape spring (gravity_falloff)
	std::vector<Vec3> anim_prev_l_, anim_cur_l_; // the same in the root frame, once per frame
	std::vector<float> w_; // inverse mass, 0 = kinematic
	std::vector<ParticleParams> params_;
	std::vector<int> particle_chain_;
	std::vector<int> particle_index_; // index along the chain
	std::vector<float> contact_push_; // normal correction this step (for friction)
	std::vector<uint8_t> point_contact_; // the particle itself was pushed out of a shape this step
	std::vector<Vec3> contact_normal_;
	std::vector<Vec3> felt_velocity_; // velocity of the felt root motion this step
	// per-frame caches
	std::vector<float> seg_rest_; // rest length of the segment ending at each particle
	std::vector<float> link_rest_;
	std::vector<float> cos_limit_; // cos(angle_limit), 2 = off
	std::vector<float> damp_; // exp(-drag * h)
	std::vector<float> shape_k_; // (2 pi f)^2
	bool edge_pushed_ = false;
	std::vector<Vec3> chain_lo_, chain_hi_; // chain bounds (with particle radii) for collision culling
	std::vector<Vec3> link_lo_, link_hi_; // link bounds (both chains) for collision culling
	std::vector<uint8_t> chain_edge_pushed_; // an edge collision moved a particle of the chain this pass
	void collide_group(int g, bool points_only, bool record);
	void chain_bounds(int g, Vec3 &group_lo, Vec3 &group_hi);

	// bones (one per chain segment)
	std::vector<Quat> anim_rot_prev_, anim_rot_cur_, out_rot_;
	std::vector<int> bone_chain_;

	Xform root_prev_, root_cur_;
	Xform last_step_root_; // root at the time of the last solved step
	Xform prev_step_root_;
	Vec3 external_;
	WindState wind_;
	Stats stats_;
	double accumulator_ = 0.0;
	double sim_time_ = 0.0;
	int step_count_ = 0;
	// groups stepped at their own rates: the step state of each rate, and the groups in the current one
	struct Track {
		int rate = 1;
		int steps = 0;
		double time = 0.0;
		Xform last_root;
		std::vector<Xform> collider_last;
	};
	std::vector<Track> tracks_;
	std::vector<uint8_t> group_on_;
	bool particle_on(size_t i) const { return group_on_[size_t(chains_[size_t(particle_chain_[i])].group)] != 0; }
	void save_track(Track &t) const;
	float reference_clearance(const Group &g, const Vec3 &x) const;
	// the push cap of the current step (max_push_speed)
	bool push_cap_on_ = false;
	std::vector<Vec3> push_acc_, push_before_;
	std::vector<float> push_cap_;
	void begin_push_cap(float h);
	void collide_capped(bool record);
	void load_track(const Track &t);
	// cloth meshes: the side of each round collider a particle was last seen outside on (per particle and
	// collider) and the frame it was seen; a particle found inside leaves on that side
	std::vector<Vec3> side_mem_;
	std::vector<int> side_frame_;
	int frame_count_ = 0;
	bool remembered_side(int p, int ci, Vec3 &side) const;
	// cloth meshes: contacts with the round shapes as one-sided constraints solved with the cloth's own
	// (M. Macklin et al., "Small Steps in Physics Simulation", SCA 2019, Algorithm 1 and 4.2): made once
	// a frame for every particle (and lattice edge) within reach of the shape in that frame, each a plane
	// fixed to the shape (its outward normal chosen when the contact is made: the side the particle is
	// on, or the side it belongs on when it is inside), C = n . (x - p) - radius >= 0, its multiplier
	// kept through the passes of a step (lambda >= 0)
	struct ClothContact {
		int a = 0, b = -1; // the particle, or a lattice edge a -> b at s
		float s = 0.0f;
		// the end of a chain beyond its last particle a (tip_point(): s m on from b through a); the
		// contact moves a only
		bool tip = false;
		int col = 0;
		int group = 0;
		// the plane where the shape is when the frame starts: outward normal, and a point on it as the
		// offset from the point t of the shape's axis; carried by contact_plane()
		Vec3 n0, r0;
		float t = 0.0f;
		float lambda = 0.0f;
	};
	std::vector<ClothContact> contacts_;
	void build_cloth_contacts(float dt);
	void solve_cloth_contacts(int gi);
	std::vector<int> contact_first_, contact_index_; // the point contacts of each particle
	void contact_slide(int p, Vec3 &move) const;
	static Vec3 tip_point(const Vec3 &last, const Vec3 &before, float length) { return last + normalized(last - before, Vec3(0, -1, 0)) * length; }
	void contact_plane(const ClothContact &c, bool start, Vec3 &n, Vec3 &p) const;
	void solve_cloth_group(int gi, float h, bool last);
	// cloth meshes: particles pinched between two shapes (opposing normals: a skirt between thigh and
	// belly) are carried with one of them (a limb rather than the body) and not solved while pinched
	// (D. Baraff, A. Witkin, M. Kass, "Untangling Cloth", SIGGRAPH 2003, 4.2-4.4: flypapering)
	std::vector<int> pinch_col_;
	std::vector<Vec3> pinch_local_;
	void carry_pinched();
	void update_pinched();
	bool initialized_ = false;
	bool reset_pending_ = true;
	bool finalized_ = false;
	std::vector<int> scratch_cells_;
};

} // namespace af
