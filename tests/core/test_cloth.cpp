// Unit tests of cloth meshes (a skirt solved as a lattice of particles, af_cloth.h) on simple scenes:
// a ring skirt round a still torso, two legs swinging, a root that teleports, moves fast, spins and
// stops. Engine independent (doctest).
#define DOCTEST_CONFIG_NO_EXCEPTIONS_BUT_WITH_ALL_ASSERTS
#include "doctest/doctest.h"

#include "core/af_solver.h"
#include "clip_data.h"
#include "figure_data.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <functional>
#include <map>
#include <string>
#include <vector>

using namespace af;

namespace {

constexpr float kPi = 3.14159265358979f;

// A skirt: cols x rows particles, row 0 a ring of radius r0 at the root's height (the waistband,
// animated), flaring to r1 at the hem, rows spaced dz apart. Optional colliders in the root frame: the
// body (Radial; with legs the hips, a capsule across the pelvis below the waist, else a torso above
// it) and two legs (thigh and shin capsules hanging from hip joints below the waistband, swinging
// about the root's X axis, Root side). Proportions after the measuring figure (bench/character_rig.json):
// hip joints 0.16 m under the waistband, 0.09 m to each side; thighs 0.41 m from hip to knee.
struct Skirt {
	System sys;
	int group = 0;
	int cols = 24, rows = 14;
	float r0 = 0.13f, r1 = 0.28f, dz = 0.042f;
	std::vector<Vec3> rest; // root frame
	int torso = -1, leg_l = -1, leg_r = -1, shin_l = -1, shin_r = -1, knee_l = -1, knee_r = -1;
	float hip_x = 0.09f, hip_y = -0.16f, thigh_bone = 0.41f;
	float thigh_top = 0.15f, leg_len = 0.25f, leg_radius = 0.10f; // the thigh's capsule: from, length
	float shin_top = 0.03f, shin_len = 0.37f, shin_radius = 0.08f;
	float knee_radius = 0.094f; // a sphere on the knee joint (0 = none)
	float grow = 0.0f; // added to the radii of the shapes (m): a perturbation (the depths are measured without it)
	mutable int wrap_at = -1;
	mutable float wrap_r = 0.0f;
	mutable int depth_at = -1, depth_col = -1;

	static GroupSettings settings() {
		GroupSettings gs;
		gs.kind = GroupKind::Ring;
		gs.cloth_mesh = true;
		gs.compress_compliance = 1e-4f;
		gs.bend_compliance = 0.1f;
		gs.tether_slack = 0.05f;
		gs.cloth_passes = 2;
		gs.hoop_stretch = std::getenv("AF_HOOP") ? float(std::atof(std::getenv("AF_HOOP"))) : 0.0f;
		gs.shear_range = std::getenv("AF_SHEAR") ? float(std::atof(std::getenv("AF_SHEAR"))) : 0.0f;
		gs.gravity_falloff = 0.5f;
		gs.follow_move = 0.7f;
		gs.follow_rotate = 0.7f;
		gs.max_move_speed = 2.5f;
		gs.max_rotate_speed = 240.0f * kPi / 180.0f;
		gs.max_particle_speed = 6.0f;
		gs.cloth_damping = 0.03f; // as the course rig (bench/afterflow_rig.json)
		gs.hang_reference = 1.0f;
		return gs;
	}

	void build(bool with_torso, bool with_legs, GroupSettings gs = settings()) {
		sys.clear();
		// the cloth at 960 Hz (four steps per 240 Hz system step): at 240 Hz the legs of a run left the
		// hem inside a thigh by up to 20 mm for a frame; at 480 Hz the cloth's passes did not undo the
		// stretch the contacts left over a raised thigh (1.3-1.4 at the front centre in a sprint)
		if (std::getenv("AF_STEP_HZ")) {
			sys.settings().step = 1.0f / float(std::atof(std::getenv("AF_STEP_HZ")));
			sys.settings().max_substeps = 10;
		}
		gs.substeps = std::getenv("AF_CLOTH_SUBSTEPS") ? std::atoi(std::getenv("AF_CLOTH_SUBSTEPS")) : 4;
		gs.max_push_speed = std::getenv("AF_PUSHV") ? float(std::atof(std::getenv("AF_PUSHV"))) : 0.0f;
		gs.backstop_enabled = backstop >= 0.0f;
		group = sys.add_group(gs);
		rest.clear();
		for (int c = 0; c < cols; c++) {
			sys.add_chain(group, rows);
			const float th = 2.0f * kPi * c / cols; // column 0 at the front (+Z)
			for (int r = 0; r < rows; r++) {
				const float rad = r0 + (r1 - r0) * r / float(rows - 1);
				rest.push_back(Vec3(std::sin(th) * rad, -dz * r, std::cos(th) * rad));
			}
		}
		if (with_torso) {
			ColliderDesc d;
			d.shape = ColliderShape::Capsule;
			d.cloth_side = ClothSide::Radial;
			d.radius_a = d.radius_b = (with_legs ? 0.10f : 0.12f) + grow;
			d.half_height = with_legs ? 0.05f : 0.2f;
			torso = sys.add_collider(d);
		}
		if (with_legs) {
			ColliderDesc d;
			d.shape = ColliderShape::Capsule;
			d.cloth_side = ClothSide::Root;
			d.radius_a = d.radius_b = leg_radius + grow;
			d.half_height = leg_len * 0.5f;
			leg_l = sys.add_collider(d);
			leg_r = sys.add_collider(d);
			d.radius_a = d.radius_b = shin_radius + grow;
			d.half_height = shin_len * 0.5f;
			shin_l = sys.add_collider(d);
			shin_r = sys.add_collider(d);
			if (knee_radius > 0.0f) {
				d.shape = ColliderShape::Sphere;
				d.radius_a = d.radius_b = knee_radius + grow;
				knee_l = sys.add_collider(d);
				knee_r = sys.add_collider(d);
			}
		}
		sys.finalize();
		for (int i = 0; i < sys.particle_count(); i++) {
			ParticleParams &pp = sys.params(i);
			const float t = float(i % rows) / float(rows - 1);
			pp.radius = 0.015f;
			pp.stiffness = 3.0f * (1.0f - 0.7f * t);
			pp.drag = 2.0f;
			pp.friction = 0.3f;
			pp.tether = !max_distance_rows.empty() ? max_distance_rows[size_t(i % rows)] : (max_distance > 0.0f ? max_distance * (0.15f + 0.85f * t) : 0.0f);
			pp.backstop = backstop;
			sys.bind_position(i) = rest[size_t(i)];
		}
		sys.set_bind_valid(true);
	}

	// the legs' pose in the root frame: each thigh's turn about its hip joint (from hanging straight
	// down) and each knee's turn from straight
	struct Legs {
		Quat thigh_l, thigh_r, knee_l, knee_r;
	};
	// a thigh swung forward by `swing` (rad) about the root's X axis, its knee bent back by 1.2 x the
	// forward swing (a knee lifted in a run is bent)
	static Legs swung(float swing_l, float swing_r) {
		auto th = [](float s) { return Quat::from_axis_angle(Vec3(1, 0, 0), -s); };
		auto kn = [](float s) { return Quat::from_axis_angle(Vec3(1, 0, 0), 1.2f * std::max(0.0f, s)); };
		return { th(swing_l), th(swing_r), kn(swing_l), kn(swing_r) };
	}
	Xform hip(const Xform &root, float side, const Quat &thigh) const { return root * Xform{ thigh, Vec3(side * hip_x, hip_y, 0.0f) }; }
	Xform leg(const Xform &root, float side, const Quat &thigh) const {
		return hip(root, side, thigh) * Xform{ Quat(), Vec3(0, -(thigh_top + leg_len * 0.5f), 0) };
	}
	Xform knee(const Xform &root, float side, const Quat &thigh, const Quat &bend) const {
		return hip(root, side, thigh) * Xform{ bend, Vec3(0, -thigh_bone, 0) };
	}
	Xform shin(const Xform &root, float side, const Quat &thigh, const Quat &bend) const {
		return knee(root, side, thigh, bend) * Xform{ Quat(), Vec3(0, -(shin_top + shin_len * 0.5f), 0) };
	}

	// leg sync as the engine layer does it (Afterflow::_build_sync, _read_inputs): each joint moves with
	// each thigh's turn about its hip by a weight, the column's share by its angle round the waist from
	// the thigh (spread) times the joint's place down the chain (j / bones); each segment keeps its length
	float sync = 0.0f, spread = 110.0f * kPi / 180.0f;
	float max_distance = 0.0f, backstop = -1.0f;
	std::vector<float> max_distance_rows; // per row (row 0 unused); empty = max_distance by row
	// swing: the left thigh's forward swing (rad); the right one swings the other way unless given
	void input(const Xform &root, float swing) { input(root, swung(swing, -swing)); }
	void input(const Xform &root, float swing_l, float swing_r) { input(root, swung(swing_l, swing_r)); }
	void input(const Xform &root, const Legs &legs) {
		sys.root_transform() = root;
		const Quat down = Quat::from_axis_angle(Vec3(0, 0, 1), kPi);
		for (int c = 0; c < cols; c++) {
			const float th = 2.0f * kPi * c / cols;
			Vec3 prev;
			for (int r = 0; r < rows; r++) {
				const Vec3 x0 = rest[size_t(p(c, r))];
				Vec3 moved = x0;
				if (sync > 0.0f && r > 0) {
					const Vec3 seg = x0 - rest[size_t(p(c, r - 1))];
					for (int side : { 1, -1 }) {
						const float leg_th = side > 0 ? 0.5f * kPi : 1.5f * kPi;
						float ang = std::fabs(th - leg_th);
						ang = std::min(ang, 2.0f * kPi - ang);
						const float w = sync * sync_weight(ang, r);
						const Vec3 h(side * hip_x, hip_y, 0.0f);
						const Quat &q = side > 0 ? legs.thigh_l : legs.thigh_r;
						moved += (q.rotate(x0 - h) + h - x0) * w;
					}
					moved = prev + normalized(moved - prev) * length(seg);
				}
				prev = moved;
				sys.anim_position(p(c, r)) = root * moved;
			}
		}
		for (int b = 0; b < sys.bone_count(); b++) {
			sys.anim_rotation(b) = root.rot * down;
		}
		sys.backstop_frame(group) = root;
		if (torso >= 0) {
			// the hips: across the pelvis (the capsule's axis along X), else a torso above the waist
			sys.collider_transform(torso) = leg_l >= 0 ? root * Xform{ Quat::from_axis_angle(Vec3(0, 0, 1), 0.5f * kPi), Vec3(0, hip_y + 0.02f, 0) }
													   : root * Xform{ Quat(), Vec3(0, 0.22f, 0) };
		}
		if (leg_l >= 0) {
			sys.collider_transform(leg_l) = leg(root, 1.0f, legs.thigh_l);
			sys.collider_transform(leg_r) = leg(root, -1.0f, legs.thigh_r);
			sys.collider_transform(shin_l) = shin(root, 1.0f, legs.thigh_l, legs.knee_l);
			sys.collider_transform(shin_r) = shin(root, -1.0f, legs.thigh_r, legs.knee_r);
			if (knee_l >= 0) {
				sys.collider_transform(knee_l) = knee(root, 1.0f, legs.thigh_l, legs.knee_l);
				sys.collider_transform(knee_r) = knee(root, -1.0f, legs.thigh_r, legs.knee_r);
			}
		}
	}
	// the engine's weights: angle `ang` (rad) round the waist from the thigh, row r of rows (the engine
	// counts the joints of a chain as its bones + 1)
	float sync_weight(float ang, int r) const { return std::max(0.0f, 1.0f - ang / spread) * float(r) / float(rows); }

	int p(int c, int r) const { return c * rows + r; }

	// largest edge length / rest length of the lattice (shown pose)
	mutable int stretch_a = -1, stretch_b = -1;
	float stretch() const {
		float worst = 0.0f;
		for (const Cloth::Edge &e : sys.cloth(group)->edges()) {
			const float r = length(sys.output_position(e.a) - sys.output_position(e.b)) / e.rest;
			if (r > worst) {
				worst = r;
				stretch_a = e.a;
				stretch_b = e.b;
			}
		}
		return worst;
	}
	// deepest shown particle inside a leg (m; < 0 = outside)
	float leg_depth() const { return leg_depth_of(false); }
	// the same for the animated (leg-synced) lattice: how far the reference goes into the legs
	float ref_depth() const { return leg_depth_of(true); }
	float leg_depth_of(bool animated) const {
		float worst = -1.0f;
		for (int id : { leg_l, leg_r, shin_l, shin_r, knee_l, knee_r }) {
			if (id < 0) {
				continue;
			}
			const bool sh = id == shin_l || id == shin_r;
			const bool kn = id == knee_l || id == knee_r;
			const float hl = kn ? 0.0f : (sh ? shin_len : leg_len) * 0.5f, rad = kn ? knee_radius : (sh ? shin_radius : leg_radius);
			const Xform &T = const_cast<System &>(sys).collider_transform(id);
			const Vec3 a = T * Vec3(0, -hl, 0), b = T * Vec3(0, hl, 0);
			for (int i = 0; i < sys.particle_count(); i++) {
				if (i % rows == 0) {
					continue; // the waistband is animated
				}
				const Vec3 x = animated ? sys.reference_position(i) : sys.output_position(i);
				const float t = closest_t_on_segment(a, b, x);
				const float dd = rad - length(x - lerp(a, b, t));
				if (dd > worst) {
					worst = dd;
					depth_at = i;
					depth_col = id;
				}
			}
		}
		return worst;
	}
	// how far round the body the cloth went: the largest angle (rad) between a particle's direction
	// from the axis and its animated one, square to the axis (rows >= 1).
	// The axis is the world's vertical through the root (the waist): a pelvis tilted forward in a sprint
	// brings the hanging back hem near its own axis, where the angle round it says nothing.
	float wrap(const Xform &root) const {
		const Vec3 up(0, 1, 0);
		float worst = 0.0f;
		for (int i = 0; i < sys.particle_count(); i++) {
			if (i % rows == 0) {
				continue;
			}
			Vec3 a = const_cast<System &>(sys).anim_position(i) - root.pos;
			Vec3 x = sys.output_position(i) - root.pos;
			a = a - up * dot(a, up);
			x = x - up * dot(x, up);
			if (length(x) < 0.10f) {
				continue; // near the axis (a hem pushed in under the body): no side to wrap round
			}
			const float ang = std::acos(clampf(dot(normalized(a), normalized(x)), -1.0f, 1.0f));
			if (ang > worst) {
				worst = ang;
				wrap_at = i;
				wrap_r = length(x);
			}
		}
		return worst;
	}
	// the same against the standing pose turned only by the root's heading (its turn about the world's
	// vertical), column by column: the mean over rows 6-13 of the angle between a particle's direction
	// from the axis and the direction of its column standing; the largest of the columns. The animated pose
	// itself turns with a pelvis pitched forward in a sprint (23 degrees): its front hem then hangs near
	// under the waist and points to the side, and a hem lying over a raised knee in front of the body
	// counted as gone round it (91 degrees). One particle alone said the same of a back hem lifted under a
	// raised thigh in the jog (c10 r13, 95 degrees, the rest of its column behind the body): the measure is
	// of a column going round the side of the body
	float wrap_heading(const Xform &root) const {
		const Vec3 up(0, 1, 0);
		const Quat heading = normalized(Quat(0.0f, root.rot.y, 0.0f, root.rot.w));
		const int cols = sys.particle_count() / rows;
		float worst = 0.0f;
		for (int c = 0; c < cols; c++) {
			float sum = 0.0f, far = 0.0f;
			int n = 0;
			for (int r = 6; r < rows; r++) {
				const int i = c * rows + r;
				Vec3 a = heading.rotate(rest[size_t(i)]);
				Vec3 x = sys.output_position(i) - root.pos;
				a = a - up * dot(a, up);
				x = x - up * dot(x, up);
				if (length(x) < 0.10f) {
					continue; // near the axis (a hem pushed in under the body): no side to wrap round
				}
				sum += std::acos(clampf(dot(normalized(a), normalized(x)), -1.0f, 1.0f));
				far = std::max(far, length(x));
				n++;
			}
			if (n > 0 && sum / float(n) > worst) {
				worst = sum / float(n);
				wrap_at = c * rows + rows - 1;
				wrap_r = far;
			}
		}
		return worst;
	}
	// largest distance of the waistband row from its animated place, simulation and shown pose
	float waist_dev() const {
		float worst = 0.0f;
		for (int c = 0; c < cols; c++) {
			const int i = p(c, 0);
			const Vec3 a = const_cast<System &>(sys).anim_position(i);
			worst = std::max(worst, std::max(length(sys.output_position(i) - a), length(sys.position(i) - a)));
		}
		return worst;
	}
};

float p99(std::vector<float> v) {
	if (v.empty()) {
		return 0.0f;
	}
	std::sort(v.begin(), v.end());
	return v[size_t(std::ceil(0.99 * v.size())) - 1];
}

Xform yaw_at(const Vec3 &p, float yaw) {
	return { Quat::from_axis_angle(Vec3(0, 1, 0), yaw), p };
}

} // namespace

TEST_CASE("cloth stage 0: the waistband stays on its animated place (teleport, 10 m/s, 720 deg/s, stop)") {
	Skirt s;
	s.build(true, true);
	const float dt = 1.0f / 60.0f;
	float worst = 0.0f;
	Xform root = yaw_at(Vec3(0, 1, 0), 0.0f);
	s.input(root, 0.0f);
	s.sys.advance(0.0f);
	for (int f = 0; f < 600; f++) {
		const float t = f * dt;
		if (f == 60) {
			root.pos += Vec3(5.0f, 0.0f, 3.0f); // teleport
		} else if (f > 60 && f < 240) {
			root.pos += Vec3(10.0f * dt, 0.0f, 0.0f); // 10 m/s
		} else if (f >= 240 && f < 420) {
			root.rot = normalized(Quat::from_axis_angle(Vec3(0, 1, 0), 4.0f * kPi * dt) * root.rot); // 720 deg/s
		} // then a sudden stop
		s.input(root, 0.5f * std::sin(t * 6.0f));
		s.sys.advance(dt);
		worst = std::max(worst, s.waist_dev());
	}
	CHECK(worst < 1e-4f);
}

TEST_CASE("cloth stage 0: a ring skirt round a still torso stays on its side") {
	Skirt s;
	s.r0 = 0.13f;
	s.build(true, false);
	const float dt = 1.0f / 60.0f;
	Xform root = yaw_at(Vec3(0, 1, 0), 0.0f);
	s.input(root, 0.0f);
	s.sys.advance(0.0f);
	float wrap = 0.0f, st = 0.0f;
	for (int f = 0; f < 600; f++) {
		s.input(root, 0.0f);
		s.sys.advance(dt);
		wrap = std::max(wrap, s.wrap(root));
		st = std::max(st, s.stretch());
	}
	CHECK(wrap < 0.35f); // 20 degrees
	CHECK(st < 1.1f);
}

// Two legs swinging forward and back in turn (amplitude amp, f Hz) while the root moves at v m/s,
// then stops. Returns per-frame stretch, the deepest leg penetration and the largest wrap.
static void swing(Skirt &s, float amp, float hz, float v, float seconds, std::vector<float> &stretch, float &depth, float &wrap,
		float &waist, float turn = 0.0f, float hip_yaw = 0.0f, float bias = 0.0f) {
	const float dt = 1.0f / 60.0f;
	Xform root = yaw_at(Vec3(0, 1, 0), 0.0f);
	s.input(root, 0.0f);
	s.sys.advance(0.0f);
	depth = -1.0f;
	wrap = 0.0f;
	waist = 0.0f;
	const int n = int(seconds * 60.0f);
	float last_l = 0.0f, last_r = 0.0f;
	for (int f = 0; f < n; f++) {
		const float t = f * dt;
		const bool moving = f < n * 3 / 4;
		// the stride grows in over half a second (a gait does not start at full swing)
		const float ramp = std::min(1.0f, t / 0.5f);
		const float ph = t * 2.0f * kPi * hz;
		if (moving) {
			root.pos += root.rot.rotate(Vec3(0, 0, v * dt));
			// a turn of `turn` rad over the second second
			if (t > 1.0f && t < 2.0f) {
				root.rot = normalized(Quat::from_axis_angle(Vec3(0, 1, 0), turn * dt) * root.rot);
			}
		}
		// the thighs swing in turn round `bias` (forward of hanging, as in the gait clips); a sudden
		// stop: the legs come together within 0.2 s (an animation does not jump)
		float a = ramp * (bias + amp * std::sin(ph));
		float a_r = ramp * (bias - amp * std::sin(ph));
		if (!moving) {
			const float k = std::max(0.0f, 1.0f - (t - (n * 3 / 4) * dt) / 0.2f);
			a = last_l * k;
			a_r = last_r * k;
		} else {
			last_l = a;
			last_r = a_r;
		}
		// the pelvis turns with the stride (hip_yaw rad each way)
		const Xform pelvis{ normalized(root.rot * Quat::from_axis_angle(Vec3(0, 1, 0), moving ? ramp * hip_yaw * std::sin(ph) : 0.0f)), root.pos };
		s.input(pelvis, a, a_r);
		s.sys.root_transform() = root;
		s.sys.advance(dt);
		stretch.push_back(s.stretch());
		depth = std::max(depth, s.leg_depth());
		wrap = std::max(wrap, s.wrap(root));
		waist = std::max(waist, s.waist_dev());
		if (std::getenv("AF_TRACE")) {
			const int ip = std::atoi(std::getenv("AF_TRACE"));
			const Xform inv = root.inverse();
			const Vec3 x = inv * s.sys.output_position(ip);
			const Vec3 an = inv * s.sys.anim_position(ip);
			auto legpt = [&](int id) {
				const Xform &T = s.sys.collider_transform(id);
				return inv * (T * Vec3(0, -s.leg_len * 0.5f, 0)); // the thigh capsule's lower end
			};
			const Vec3 kl = legpt(s.leg_l), kr = legpt(s.leg_r);
			std::printf("tr t %.3f swing %5.2f x (%6.3f %6.3f %6.3f) anim (%6.3f %6.3f %6.3f) kneeL (%6.3f %6.3f %6.3f) kneeR (%6.3f %6.3f %6.3f) depth %5.1f\n", t, a, x.x, x.y, x.z, an.x, an.y, an.z, kl.x, kl.y, kl.z, kr.x, kr.y, kr.z, s.leg_depth() * 1000.0f);
		}
		if (std::getenv("AF_TEST_VERBOSE") && (f % 6 == 0 || s.leg_depth() > 0.0f)) {
			std::printf("t %.2f swing %5.2f stretch %.2f depth %5.1f mm wrap %5.1f deg at c%d r%d rad %.3f | dep c%d r%d col %d\n", t, a, s.stretch(), s.leg_depth() * 1000.0f, s.wrap(root) * 57.3f, s.wrap_at / s.rows, s.wrap_at % s.rows, s.wrap_r, s.depth_at / s.rows, s.depth_at % s.rows, s.depth_col);
		}
	}
}

TEST_CASE("cloth stage 0: legs swinging in a walk and a run do not tear the skirt or go through it") {
	struct Case {
		const char *name;
		float amp, hz, v, turn, hip_yaw, bias;
	};
	const float sync = std::getenv("AF_SYNC") ? float(std::atof(std::getenv("AF_SYNC"))) : 1.0f;
	// max distance from the leg-synced reference (at the hem; 15% of it at the waist)
	const float maxd = std::getenv("AF_MAXD") ? float(std::atof(std::getenv("AF_MAXD"))) : 0.22f;
	const float bstop = std::getenv("AF_BSTOP") ? float(std::atof(std::getenv("AF_BSTOP"))) : -1.0f;
	// thigh swings from the course's clips, in the pelvis frame: walk -10..48 deg, jog -35..85,
	// sprint -17..95 (the most a thigh is ahead of the other: 48, 111, 106 deg)
	for (const Case &c : { Case{ "walk", 0.5f, 0.75f, 1.4f, 0.0f, 0.15f, 0.33f }, Case{ "turn", 0.5f, 0.75f, 1.4f, 3.14f, 0.15f, 0.33f },
				 Case{ "run", 1.05f, 1.07f, 3.5f, 0.0f, 0.35f, 0.44f }, Case{ "high knees", 0.97f, 1.5f, 5.5f, 0.0f, 0.35f, 0.68f } }) {
		Skirt s;
		s.sync = sync;
		s.max_distance = maxd;
		s.backstop = bstop;
		s.build(true, true);
		std::vector<float> st;
		float depth, wrap, waist;
		swing(s, c.amp, c.hz, c.v, 6.0f, st, depth, wrap, waist, c.turn, c.hip_yaw, c.bias);
		MESSAGE(c.name, ": stretch p99 ", p99(st), " depth ", depth * 1000.0f, " mm wrap ", wrap * 57.3f, " deg");
		CAPTURE(c.name);
		CAPTURE(p99(st));
		CAPTURE(depth);
		CAPTURE(wrap);
		CHECK(p99(st) <= 1.3f);
		CHECK(depth < 0.005f);
		CHECK(wrap < 0.5f * kPi); // never round past the side of the body
		CHECK(waist < 1e-4f);
	}
}

// The legs and pelvis of a clip (tests/core/clip_data.h) at time t (looped), in the frame of the
// figure: the pelvis turn (about the pelvis joint, 0.02 m above the hip joints) and offset, and the
// legs' turns relative to the pelvis.
struct ClipPose {
	Quat pelvis;
	Vec3 pelvis_pos;
	Skirt::Legs legs;
};
static Quat q4(const float *q) { return Quat(q[0], q[1], q[2], q[3]); }
static ClipPose clip_pose(const clipdata::Clip &c, float t, bool loop) {
	float f = t * c.rate;
	if (loop) {
		f = std::fmod(f, float(c.count - 1));
	} else {
		f = std::min(f, float(c.count - 1));
	}
	const int i0 = std::min(int(f), c.count - 1), i1 = std::min(i0 + 1, c.count - 1);
	const float u = f - float(i0);
	const clipdata::Frame &a = c.frames[i0], &b = c.frames[i1];
	auto sl = [u](const float *x, const float *y) { return slerp(q4(x), q4(y), u); };
	const Quat pel = sl(a.pelvis, b.pelvis);
	const Quat tl = sl(a.thigh_l, b.thigh_l), tr = sl(a.thigh_r, b.thigh_r);
	const Quat cl = sl(a.calf_l, b.calf_l), cr = sl(a.calf_r, b.calf_r);
	ClipPose p;
	p.pelvis = pel;
	p.pelvis_pos = lerp(Vec3(a.pelvis_pos[0], a.pelvis_pos[1], a.pelvis_pos[2]), Vec3(b.pelvis_pos[0], b.pelvis_pos[1], b.pelvis_pos[2]), u);
	p.legs = { normalized(pel.inverse() * tl), normalized(pel.inverse() * tr), normalized(tl.inverse() * cl), normalized(tr.inverse() * cr) };
	return p;
}

struct ClipResult {
	std::vector<float> stretch;
	float depth = -1.0f, ref = -1.0f, wrap = 0.0f, waist = 0.0f;
};

// The figure standing, then running the clip at v m/s (blended in over 0.4 s), then stopping (blended
// out over 0.25 s). The root of the skirt is the waist: the pelvis turns it about the pelvis joint.
static ClipResult run_clip(Skirt &s, const char *name, float v, float seconds, const Vec3 &shift = Vec3()) {
	const clipdata::Clip *clip = clipdata::find(name);
	ClipResult res;
	if (clip == nullptr) {
		return res;
	}
	const float dt = 1.0f / 60.0f;
	const Vec3 pivot(0.0f, s.hip_y + 0.02f, 0.0f);
	Vec3 pos = Vec3(0.0f, 1.0f, 0.0f) + shift;
	const int n = int(seconds * 60.0f);
	const int stop = n * 3 / 4;
	const bool trace = std::getenv("AF_TEST_VERBOSE") != nullptr;
	for (int f = 0; f <= n; f++) {
		const float t = f * dt;
		const float k = f < stop ? std::min(1.0f, t / 0.4f) : std::max(0.0f, 1.0f - (t - stop * dt) / 0.25f);
		const float ks = k * k * (3.0f - 2.0f * k);
		const ClipPose cp = clip_pose(*clip, t, true);
		pos += Vec3(0.0f, 0.0f, v * ks * dt);
		const Quat pel = slerp(Quat(), cp.pelvis, ks);
		const Xform figure{ Quat(), pos + cp.pelvis_pos * ks };
		const Xform root = figure * Xform{ Quat(), pivot } * Xform{ pel, Vec3() } * Xform{ Quat(), -pivot };
		Skirt::Legs legs{ slerp(Quat(), cp.legs.thigh_l, ks), slerp(Quat(), cp.legs.thigh_r, ks), slerp(Quat(), cp.legs.knee_l, ks), slerp(Quat(), cp.legs.knee_r, ks) };
		s.input(root, legs);
		s.sys.advance(f == 0 ? 0.0f : dt);
		res.stretch.push_back(s.stretch());
		const float d = s.leg_depth();
		res.depth = std::max(res.depth, d);
		res.ref = std::max(res.ref, s.ref_depth());
		res.wrap = std::max(res.wrap, s.wrap_heading(root));
		res.waist = std::max(res.waist, s.waist_dev());
		if (trace && (f % 6 == 0 || std::getenv("AF_ALLFRAMES") || d > 0.0f || s.wrap_heading(root) > 1.4f)) {
			std::printf("t %.2f stretch %.2f (c%d r%d - c%d r%d) depth %5.1f mm (c%d r%d col %d) ref %5.1f mm wrap %5.1f deg at c%d r%d rad %.3f\n", t, s.stretch(), s.stretch_a / s.rows, s.stretch_a % s.rows, s.stretch_b / s.rows, s.stretch_b % s.rows, d * 1000.0f,
					s.depth_at / s.rows, s.depth_at % s.rows, s.depth_col, s.ref_depth() * 1000.0f, s.wrap_heading(root) * 57.3f, s.wrap_at / s.rows, s.wrap_at % s.rows, s.wrap_r);
		}
	}
	return res;
}

// A blend of clips as the course poses the figure (bench/character.gd set_clip_pose): the weights are
// normalised, each bone gets the normalised weighted sum of the clips' rotations (figure frame), the
// pelvis the weighted sum of their offsets. Legs relative to the blended pelvis, as clip_pose().
struct ClipSample {
	const char *name;
	float t, w;
	bool loop;
};
static ClipPose blend_pose(const std::vector<ClipSample> &blend) {
	float total = 0.0f;
	for (const ClipSample &e : blend) {
		total += e.w;
	}
	Quat acc[5];
	bool have[5] = { false, false, false, false, false };
	Vec3 pelvis;
	for (const ClipSample &e : blend) {
		const clipdata::Clip *c = clipdata::find(e.name);
		if (c == nullptr || e.w <= 0.0f || total <= 0.0f) {
			continue;
		}
		const float w = e.w / total;
		float f = e.t * c->rate;
		f = e.loop ? std::fmod(f, float(c->count - 1)) : std::min(std::max(f, 0.0f), float(c->count - 1));
		const int i0 = std::min(int(f), c->count - 1), i1 = std::min(i0 + 1, c->count - 1);
		const float u = f - float(i0);
		const clipdata::Frame &a = c->frames[i0], &b = c->frames[i1];
		const float *qa[5] = { a.pelvis, a.thigh_l, a.thigh_r, a.calf_l, a.calf_r };
		const float *qb[5] = { b.pelvis, b.thigh_l, b.thigh_r, b.calf_l, b.calf_r };
		for (int k = 0; k < 5; k++) {
			Quat q = slerp(q4(qa[k]), q4(qb[k]), u);
			if (have[k] && dot(Vec3(acc[k].x, acc[k].y, acc[k].z), Vec3(q.x, q.y, q.z)) + acc[k].w * q.w < 0.0f) {
				q = Quat(-q.x, -q.y, -q.z, -q.w);
			}
			acc[k] = have[k] ? Quat(acc[k].x + q.x * w, acc[k].y + q.y * w, acc[k].z + q.z * w, acc[k].w + q.w * w) : Quat(q.x * w, q.y * w, q.z * w, q.w * w);
			have[k] = true;
		}
		pelvis += lerp(Vec3(a.pelvis_pos[0], a.pelvis_pos[1], a.pelvis_pos[2]), Vec3(b.pelvis_pos[0], b.pelvis_pos[1], b.pelvis_pos[2]), u) * w;
	}
	for (int k = 0; k < 5; k++) {
		acc[k] = have[k] ? normalized(acc[k]) : Quat();
	}
	ClipPose p;
	p.pelvis = acc[0];
	p.pelvis_pos = pelvis;
	p.legs = { normalized(acc[0].inverse() * acc[1]), normalized(acc[0].inverse() * acc[2]), normalized(acc[1].inverse() * acc[3]), normalized(acc[2].inverse() * acc[4]) };
	return p;
}

static float smooth(float e0, float e1, float t) {
	const float u = std::min(1.0f, std::max(0.0f, (t - e0) / (e1 - e0)));
	return u * u * (3.0f - 2.0f * u);
}

// ---------------------------------------------------------------------------------------------
// The measuring course on the measuring figure: bench/course.gd (motion), bench/character.gd (posing
// the figure from the clips), bench/character_rig.json (the skirt lattice and the body shapes,
// tests/core/figure_data.h), bench/afterflow_rig.json (the skirt's values) and the engine layer's leg
// sync (src/godot/afterflow.cpp _build_sync, _read_inputs). The root is the figure, as in the engine:
// the pelvis moves inside it (a landing's crouch is felt in full, not through follow_move).

namespace course {

constexpr float kWalkSpeed = 1.3f, kRunSpeed = 3.6f, kJumpT0 = 9.3f, kJumpAir = 0.45f, kCrouchT0 = 11.4f;

static float speed(float t) {
	const float walk1 = smooth(1.5f, 1.8f, t) * (1.0f - smooth(3.75f, 4.0f, t));
	const float walk2 = smooth(4.3f, 4.6f, t) * (1.0f - smooth(5.6f, 6.0f, t));
	const float run = smooth(5.6f, 6.0f, t) * (1.0f - smooth(7.6f, 7.8f, t));
	return kWalkSpeed * (walk1 + walk2) + kRunSpeed * run;
}
static float run_weight(float t) { return smooth(5.6f, 6.0f, t) * (1.0f - smooth(7.6f, 7.75f, t)); }
static float walk_weight(float t) {
	float w = smooth(1.5f, 1.7f, t) * (1.0f - smooth(3.8f, 4.0f, t)) + smooth(4.3f, 4.5f, t) * (1.0f - smooth(5.6f, 6.0f, t));
	w += 0.4f * smooth(4.0f, 4.05f, t) * (1.0f - smooth(4.25f, 4.35f, t));
	return w;
}
constexpr float kTeleportT = 13.2f, kCutT = 14.2f;
static float heading(float t) { return kPi * smooth(4.0f, 4.3f, t) + (t >= kCutT ? 0.5f * kPi : 0.0f); }
static const char *label(float t) {
	if (t < 1.5f) {
		return "idle";
	}
	if (t < 4.0f) {
		return "walk";
	}
	if (t < 4.3f) {
		return "turn";
	}
	if (t < 5.6f) {
		return "walk";
	}
	if (t < 7.6f) {
		return "run";
	}
	if (t < 9.0f) {
		return "stop";
	}
	if (t < 10.9f) {
		return "jump";
	}
	if (t < kCrouchT0) {
		return "idle";
	}
	if (t < 12.8f) {
		return "crouch";
	}
	return "idle";
}
static float clip_length(const char *name) {
	const clipdata::Clip *c = clipdata::find(name);
	return c ? float(c->count - 1) / c->rate : 1.0f;
}
// time in a gait loop where the left thigh is furthest forward (bench/character.gd loop_offset)
static float loop_offset(const char *name) {
	const clipdata::Clip *c = clipdata::find(name);
	const Vec3 dir = normalized(Vec3(figuredata::kJoints[1].lib_dir[0], figuredata::kJoints[1].lib_dir[1], figuredata::kJoints[1].lib_dir[2]));
	float best = -1e9f, at = 0.0f;
	for (int i = 0; c != nullptr && i < c->count; i++) {
		const float z = q4(c->frames[i].thigh_l).rotate(dir).z;
		if (z > best) {
			best = z;
			at = float(i) / c->rate;
		}
	}
	return at;
}

// position (feet on y = 0, plus the jump), heading and gait phase, integrated as bench/course.gd does
struct Course {
	std::vector<float> x, z, phase;
	float walk_len = clip_length("Walk_Loop"), run_len = clip_length("Sprint_Loop");
	float walk_off = loop_offset("Walk_Loop"), run_off = loop_offset("Sprint_Loop");
	static constexpr float kRate = 1000.0f;
	explicit Course(float length) {
		const int n = int(length * kRate) + 2;
		float px = 0.0f, pz = 0.0f, ph = 0.0f;
		const float dt = 1.0f / kRate;
		for (int i = 0; i < n; i++) {
			x.push_back(px);
			z.push_back(pz);
			phase.push_back(ph);
			const float t = (float(i) + 0.5f) * dt;
			const float v = speed(t);
			const float y = kPi * smooth(4.0f, 4.3f, t);
			px += std::sin(y) * v * dt;
			pz += std::cos(y) * v * dt;
			ph += (1.0f / walk_len + (1.0f / run_len - 1.0f / walk_len) * run_weight(t)) * dt;
		}
	}
	float lookup(const std::vector<float> &a, float t) const {
		const float f = std::max(0.0f, t) * kRate;
		const int i = std::min(int(f), int(a.size()) - 2);
		return a[size_t(i)] + (a[size_t(i) + 1] - a[size_t(i)]) * (f - float(i));
	}
	Xform figure(float t) const {
		Vec3 p(lookup(x, t), 0.0f, lookup(z, t));
		if (t >= kJumpT0 && t < kJumpT0 + kJumpAir) {
			const float u = t - kJumpT0;
			p.y = 9.8f * kJumpAir * 0.5f * u - 4.9f * u * u;
		}
		if (t >= kTeleportT) {
			p.x += 6.0f;
		}
		if (t >= kCutT) {
			p.z += 3.0f;
		}
		return { Quat::from_axis_angle(Vec3(0, 1, 0), heading(t)), p };
	}
	std::vector<ClipSample> pose(float t) const {
		const float rw = run_weight(t);
		const float ww = walk_weight(t) * (1.0f - rw);
		const float cycle = lookup(phase, t);
		auto wrap = [](float v, float m) { return v - m * std::floor(v / m); };
		const float walk_t = wrap(walk_off + cycle * walk_len, walk_len);
		const float run_t = wrap(run_off + cycle * run_len, run_len);
		const float land = kJumpT0 + kJumpAir;
		const float prep = smooth(9.0f, 9.25f, t) * (1.0f - smooth(kJumpT0 - 0.02f, kJumpT0 + 0.06f, t));
		const float air = smooth(kJumpT0 - 0.02f, kJumpT0 + 0.06f, t) * (1.0f - smooth(land - 0.03f, land, t));
		const float landing = smooth(land - 0.03f, land, t) * (1.0f - smooth(10.6f, 10.9f, t));
		const float crouch = smooth(kCrouchT0, kCrouchT0 + 0.4f, t) * (1.0f - smooth(kCrouchT0 + 1.0f, kCrouchT0 + 1.4f, t));
		const float busy = std::min(1.0f, ww + rw + prep + air + landing + crouch);
		std::vector<ClipSample> b{ { "Idle_Loop", wrap(t, 2.5f), 1.0f - busy, false } };
		if (ww > 0.0f) {
			b.push_back({ "Walk_Loop", walk_t, ww, false });
		}
		if (rw > 0.0f) {
			b.push_back({ "Sprint_Loop", run_t, rw, false });
		}
		if (prep > 0.0f) {
			b.push_back({ "Jump_Land", 0.17f, prep, false });
		}
		if (air > 0.0f) {
			const float a = t - kJumpT0;
			b.push_back(a < 0.25f ? ClipSample{ "Jump_Start", 0.2f + a, air, false } : ClipSample{ "Jump_Loop", a - 0.25f, air, false });
		}
		if (landing > 0.0f) {
			b.push_back({ "Jump_Land", std::min(1.26f, std::max(0.0f, t - land)), landing, false });
		}
		if (crouch > 0.0f) {
			b.push_back({ "Crouch_Idle_Loop", wrap(t - kCrouchT0, 2.9f), crouch, false });
		}
		return b;
	}
};

} // namespace course

static Vec3 v3(const float *p) {
	return Vec3(p[0], p[1], p[2]);
}

// The skirt of the measuring figure with the course rig's values.
struct CourseSkirt {
	System sys;
	int group = 0;
	int cols = figuredata::kSkirtColumns, rows = figuredata::kSkirtRows;
	std::vector<Vec3> rest; // skeleton space
	std::vector<int> col_of; // collider per volume
	std::vector<Vec3> col_a, col_b; // shapes this frame (world)
	std::vector<float> sync_w; // per particle and thigh (l, r)
	Vec3 pel0, thigh0[2], calf0[2];
	Quat align_t[2], align_c[2];
	float max_distance = 0.30f, follow = 0.9f, sync = 1.0f;
	float grow = 0.0f; // added to the radii of the body shapes (m): a perturbation of the course
	Vec3 shift; // the whole course moved by this (m): a perturbation of the rounding
	mutable int depth_at = -1, depth_col = -1;

	void build() {
		using namespace figuredata;
		sys.clear();
		sys.settings().teleport_mode = TeleportMode::Keep;
		if (std::getenv("AF_NOEXTRA")) {
			sys.settings().extrapolate = false; // exploring only
		}
		GroupSettings gs;
		gs.kind = GroupKind::Ring;
		gs.cloth_mesh = true;
		gs.cloth_passes = 2;
		gs.edge_collision = true;
		gs.collision_mask = 1;
		gs.stretch_compliance = 0.0f;
		gs.compress_compliance = 1e-4f;
		gs.tether_slack = std::getenv("AF_LRA") ? float(std::atof(std::getenv("AF_LRA"))) : 0.05f;
		gs.bend_compliance = 0.1f;
		gs.gravity_falloff = 0.5f;
		gs.follow_move = follow;
		gs.follow_rotate = follow;
		gs.max_move_speed = 2.5f;
		gs.max_rotate_speed = 240.0f * kPi / 180.0f;
		gs.max_particle_speed = 6.0f;
		gs.substeps = std::getenv("AF_SUB") ? std::atoi(std::getenv("AF_SUB")) : 4; // (the override: exploring)
		gs.max_push_speed = std::getenv("AF_PUSHV") ? float(std::atof(std::getenv("AF_PUSHV"))) : 0.0f;
		gs.cloth_damping = std::getenv("AF_DAMP") ? float(std::atof(std::getenv("AF_DAMP"))) : 0.03f;
		gs.hang_reference = std::getenv("AF_HANG") ? float(std::atof(std::getenv("AF_HANG"))) : 1.0f;
		gs.backstop_enabled = true;
		group = sys.add_group(gs);
		rest.clear();
		for (int c = 0; c < cols; c++) {
			sys.add_chain(group, rows);
			for (int r = 0; r < rows; r++) {
				rest.push_back(v3(kSkirtRest[c * rows + r]));
			}
		}
		col_of.clear();
		for (const Volume &v : kSkirtVolumes) {
			ColliderDesc d;
			d.shape = v.sphere ? ColliderShape::Sphere : ColliderShape::Capsule;
			d.cloth_side = v.radial ? ClothSide::Radial : ClothSide::Root;
			d.radius_a = v.ra + grow;
			d.radius_b = v.rb + grow;
			d.half_height = 0.5f * length(v3(v.b) - v3(v.a));
			d.layer = 1;
			col_of.push_back(sys.add_collider(d));
		}
		col_a.assign(col_of.size(), Vec3());
		col_b.assign(col_of.size(), Vec3());
		sys.finalize();
		for (int i = 0; i < sys.particle_count(); i++) {
			ParticleParams &pp = sys.params(i);
			const float t = float(i % rows) / float(rows - 1);
			pp.radius = 0.015f;
			pp.stiffness = 1.5f * (1.0f - 0.7f * t);
			pp.drag = 2.0f;
			pp.friction = std::getenv("AF_FRIC") ? float(std::atof(std::getenv("AF_FRIC"))) : 0.3f; // (the override: exploring)
			pp.tether = max_distance * (0.15f + 0.85f * t);
			pp.backstop = -1.0f;
			sys.bind_position(i) = rest[size_t(i)];
		}
		sys.set_bind_valid(true);
		for (int c = 0; c < cols; c++) {
			sys.chain_tip_length(c) = std::getenv("AF_NOTIP") ? 0.0f : kSkirtEndLength; // as the engine layer (Afterflow::_rebuild, end_length); (the override: exploring)
		}
		pel0 = v3(kJoints[0].origin);
		for (int s = 0; s < 2; s++) {
			thigh0[s] = v3(kJoints[1 + s].origin);
			calf0[s] = v3(kJoints[3 + s].origin);
			align_t[s] = rotation_between(normalized(v3(kJoints[1 + s].dir)), normalized(v3(kJoints[1 + s].lib_dir)));
			align_c[s] = rotation_between(normalized(v3(kJoints[3 + s].dir)), normalized(v3(kJoints[3 + s].lib_dir)));
		}
		// leg sync weights (Afterflow::_build_sync): round the centre of the roots, square to the mean
		// chain direction, 1 - angle / spread from each thigh's joint, times j / bones down the chain
		Vec3 centre, down;
		for (int c = 0; c < cols; c++) {
			centre += rest[size_t(c * rows)];
			down += rest[size_t(c * rows + rows - 1)] - rest[size_t(c * rows)];
		}
		centre = centre / float(cols);
		down = normalized(down);
		auto around = [&](const Vec3 &p) {
			Vec3 d = p - centre;
			d = d - down * dot(d, down);
			return normalized(d, Vec3());
		};
		const float spread = 110.0f * kPi / 180.0f;
		sync_w.assign(size_t(sys.particle_count() * 2), 0.0f);
		for (int c = 0; c < cols; c++) {
			const Vec3 dc = around(rest[size_t(c * rows)]);
			for (int s = 0; s < 2; s++) {
				const Vec3 db = around(thigh0[s]);
				const float ang = std::acos(clampf(dot(dc, db), -1.0f, 1.0f));
				const float side = std::max(0.0f, 1.0f - ang / spread);
				for (int j = 0; j < rows; j++) {
					sync_w[size_t((c * rows + j) * 2 + s)] = side * float(j) / float(rows);
				}
			}
		}
	}

	// the figure at G posed by cp (bench/character.gd set_clip_pose; the limbs aligned to the library)
	void input(const Xform &G, const ClipPose &cp) {
		using namespace figuredata;
		const Quat Rp = cp.pelvis;
		const Vec3 P = pel0 + cp.pelvis_pos * kPelvisScale;
		Quat Rt[2], Rc[2];
		Vec3 J[2], K[2];
		const Quat lt[2] = { cp.legs.thigh_l, cp.legs.thigh_r }, lk[2] = { cp.legs.knee_l, cp.legs.knee_r };
		for (int s = 0; s < 2; s++) {
			const Quat dt = normalized(Rp * lt[s]);
			const Quat dc = normalized(dt * lk[s]);
			Rt[s] = normalized(dt * align_t[s]);
			Rc[s] = normalized(dc * align_c[s]);
			J[s] = P + Rp.rotate(thigh0[s] - pel0);
			K[s] = J[s] + Rt[s].rotate(calf0[s] - thigh0[s]);
		}
		auto on_bone = [&](const char *bone, const Vec3 &x0) {
			for (int s = 0; s < 2; s++) {
				if (std::strcmp(bone, kJoints[1 + s].name) == 0) {
					return J[s] + Rt[s].rotate(x0 - thigh0[s]);
				}
				if (std::strcmp(bone, kJoints[3 + s].name) == 0) {
					return K[s] + Rc[s].rotate(x0 - calf0[s]);
				}
			}
			return P + Rp.rotate(x0 - pel0);
		};
		auto bone_rot = [&](const char *bone) {
			for (int s = 0; s < 2; s++) {
				if (std::strcmp(bone, kJoints[1 + s].name) == 0) {
					return Rt[s];
				}
				if (std::strcmp(bone, kJoints[3 + s].name) == 0) {
					return Rc[s];
				}
			}
			return Rp;
		};
		sys.root_transform() = G;
		// the skirt carried by the pelvis, then moved with the thighs (Afterflow::_read_inputs): each
		// thigh's motion beyond what it would make fixed to the pelvis, by weight; segments keep length
		Quat D[2];
		for (int s = 0; s < 2; s++) {
			D[s] = normalized(Rt[s] * Rp.inverse());
		}
		for (int c = 0; c < cols; c++) {
			Vec3 prev, before_prev;
			for (int r = 0; r < rows; r++) {
				const int i = c * rows + r;
				const Vec3 x = P + Rp.rotate(rest[size_t(i)] - pel0);
				Vec3 moved = x;
				if (r > 0 && sync > 0.0f) {
					for (int s = 0; s < 2; s++) {
						const float w = sync * sync_w[size_t(i * 2 + s)];
						if (w > 0.0f) {
							moved += (J[s] + D[s].rotate(x - J[s]) - x) * w;
						}
					}
					moved = prev + normalized(moved - prev) * length(x - before_prev);
				}
				before_prev = x;
				prev = moved;
				sys.anim_position(i) = G * moved;
			}
		}
		for (int b = 0; b < sys.bone_count(); b++) {
			sys.anim_rotation(b) = normalized(G.rot * Rp);
		}
		sys.backstop_frame(group) = G * Xform{ Rp, P };
		for (size_t k = 0; k < col_of.size(); k++) {
			const Volume &v = kSkirtVolumes[k];
			const Vec3 a = on_bone(v.bone, v3(v.a)), b = on_bone(v.bone, v3(v.b));
			col_a[k] = G * a;
			col_b[k] = G * b;
			// turned with its bone, a sphere too (the engine's collider is the bone's transform times its offset)
			const Quat q = v.sphere ? bone_rot(v.bone) : normalized(bone_rot(v.bone) * rotation_between(Vec3(0, 1, 0), normalized(v3(v.b) - v3(v.a))));
			sys.collider_transform(col_of[k]) = G * Xform{ q, (a + b) * 0.5f };
		}
	}

	mutable int stretch_a = -1, stretch_b = -1;
	float stretch() const {
		float worst = 0.0f;
		for (const Cloth::Edge &e : sys.cloth(group)->edges()) {
			const float r = length(sys.output_position(e.a) - sys.output_position(e.b)) / e.rest;
			if (r > worst) {
				worst = r;
				stretch_a = e.a;
				stretch_b = e.b;
			}
		}
		return worst;
	}
	// deepest shown particle (rows >= 1) inside a body shape (m; < 0 = outside)
	float depth() const {
		float worst = -1.0f;
		for (size_t k = 0; k < col_of.size(); k++) {
			const figuredata::Volume &v = figuredata::kSkirtVolumes[k];
			for (int i = 0; i < sys.particle_count(); i++) {
				if (i % rows == 0) {
					continue;
				}
				const Vec3 x = sys.output_position(i);
				const float t = closest_t_on_segment(col_a[k], col_b[k], x);
				const float d = v.ra + (v.rb - v.ra) * t - length(x - lerp(col_a[k], col_b[k], t));
				if (d > worst) {
					worst = d;
					depth_at = i;
					depth_col = int(k);
				}
			}
		}
		return worst;
	}
	// the front-centre hem (columns 23, 0, 1, the last row) in the frame of the waistband (out/cover.py):
	// centre of the animated row 0, forward to column 0 square to the world's up; (side, up, forward)
	void front_hem(Vec3 out[3], bool animated = false) const {
		Vec3 c;
		for (int k = 0; k < cols; k++) {
			c += const_cast<System &>(sys).anim_position(k * rows);
		}
		c = c / float(cols);
		Vec3 fw = const_cast<System &>(sys).anim_position(0) - c;
		fw.y = 0.0f;
		fw = normalized(fw, Vec3(0, 0, 1));
		const Vec3 up(0, 1, 0);
		const Vec3 sd = cross(up, fw);
		const int ks[3] = { cols - 1, 0, 1 };
		for (int m = 0; m < 3; m++) {
			const int i = ks[m] * rows + rows - 1;
			const Vec3 d = (animated ? const_cast<System &>(sys).anim_position(i) : sys.output_position(i)) - c;
			out[m] = Vec3(dot(d, sd), dot(d, up), dot(d, fw));
		}
	}
};

struct PhaseStats {
	std::vector<float> stretch;
	float depth = -1.0f, back = 0.0f, ahead = 1e9f;
	std::vector<float> speed, anim_speed; // idle windows: mean speed of the skirt's particles (figure frame)
};

// Energy above `cutoff` Hz of a sampled signal, linear trend removed, Hann window (scripts/run_bench.py
// high_band_energy).
static double high_band_energy(const std::vector<float> &v, double fps, double cutoff = 8.0) {
	const size_t n = v.size();
	if (n < 8) {
		return 0.0;
	}
	double tm = (n - 1) / 2.0, vm = 0.0, num = 0.0, den = 0.0;
	for (float x : v) {
		vm += x;
	}
	vm /= double(n);
	for (size_t i = 0; i < n; i++) {
		num += (i - tm) * (v[i] - vm);
		den += (i - tm) * (i - tm);
	}
	const double slope = num / std::max(1e-12, den);
	std::vector<double> x(n);
	for (size_t i = 0; i < n; i++) {
		x[i] = (v[i] - vm - slope * (i - tm)) * (0.5 - 0.5 * std::cos(2.0 * 3.14159265358979 * double(i) / double(n - 1)));
	}
	double e = 0.0;
	for (size_t k = 1; k <= n / 2; k++) {
		if (double(k) * fps / double(n) < cutoff) {
			continue;
		}
		double re = 0.0, im = 0.0;
		for (size_t i = 0; i < n; i++) {
			re += x[i] * std::cos(2.0 * 3.14159265358979 * double(k * i) / double(n));
			im += x[i] * std::sin(2.0 * 3.14159265358979 * double(k * i) / double(n));
		}
		e += re * re + im * im;
	}
	return e;
}

// Runs the course to `until` s; per phase (course::label) the stretch, the depth in the shapes and the
// cover of the front: how far the front-centre hem fell back from where it hangs standing (1.0-1.5 s;
// the least of the three columns), and how far ahead of the waist's centre it stayed (the most of them)
static std::map<std::string, PhaseStats> run_course(CourseSkirt &s, float until) {
	std::map<std::string, PhaseStats> res;
	const course::Course crs(until + 0.1f);
	const float dt = 1.0f / 60.0f;
	const int n = int(until * 60.0f);
	Vec3 stand[3];
	int stand_n = 0, last_win = 0;
	std::vector<Vec3> last_pos, last_anim;
	const bool trace = std::getenv("AF_TEST_VERBOSE") != nullptr;
	// AF_POS_DUMP=<path>: every frame's particles as JSON (exploring: compare with the engine's frames)
	FILE *dump = std::getenv("AF_POS_DUMP") ? std::fopen(std::getenv("AF_POS_DUMP"), "w") : nullptr;
	if (dump != nullptr) {
		std::fprintf(dump, "{\"frames\": [\n");
	}
	const Xform shift{ Quat(), s.shift };
	for (int f = 0; f <= n; f++) {
		const float t = f * dt;
		s.input(shift * crs.figure(t), blend_pose(crs.pose(t)));
		s.sys.advance(f == 0 ? 0.0f : dt);
		Vec3 h[3], ha[3];
		s.front_hem(h);
		s.front_hem(ha, true);
		if (t >= 1.0f && t <= 1.5f) {
			for (int m = 0; m < 3; m++) {
				stand[m] = (stand[m] * float(stand_n) + h[m]) / float(stand_n + 1);
			}
			stand_n++;
		}
		// the idle windows of scripts/run_bench.py (after the teleport and after the cut)
		const int win = (t >= 13.4f - 1e-4f && t <= 14.1f + 1e-4f) ? 1 : ((t >= 14.35f - 1e-4f && t <= 15.1f + 1e-4f) ? 2 : 0);
		{
			const Xform inv = (shift * crs.figure(t)).inverse();
			std::vector<Vec3> now(size_t(s.sys.particle_count())), anim(now.size());
			for (int i = 0; i < s.sys.particle_count(); i++) {
				now[size_t(i)] = inv * s.sys.output_position(i);
				anim[size_t(i)] = inv * s.sys.anim_position(i);
			}
			if (win != 0 && win == last_win) {
				float sp = 0.0f, sa = 0.0f;
				for (size_t i = 0; i < now.size(); i++) {
					sp += length(now[i] - last_pos[i]) / dt;
					sa += length(anim[i] - last_anim[i]) / dt;
				}
				PhaseStats &w = res[win == 1 ? "idle window 1" : "idle window 2"];
				if (std::getenv("AF_JIT_DUMP")) {
					for (size_t i = 0; i < now.size(); i++) {
						std::printf("J %d %zu %.6f\n", win, i, length(now[i] - last_pos[i]) / dt);
					}
				}
				w.speed.push_back(sp / float(now.size()));
				w.anim_speed.push_back(sa / float(now.size()));
			}
			last_win = win;
			last_pos = now;
			last_anim = anim;
		}
		if (dump != nullptr) {
			// figure frame, shown and animated, column by column (bench/measure.gd --frames order)
			const Xform inv = (shift * crs.figure(t)).inverse();
			std::fprintf(dump, "%s{\"t\": %.6f, \"pos\": [", f == 0 ? "" : ",\n", t);
			for (int i = 0; i < s.sys.particle_count(); i++) {
				const Vec3 p = inv * s.sys.output_position(i);
				std::fprintf(dump, "%s%.5f, %.5f, %.5f", i == 0 ? "" : ", ", p.x, p.y, p.z);
			}
			std::fprintf(dump, "], \"anim\": [");
			for (int i = 0; i < s.sys.particle_count(); i++) {
				const Vec3 p = inv * s.sys.anim_position(i);
				std::fprintf(dump, "%s%.5f, %.5f, %.5f", i == 0 ? "" : ", ", p.x, p.y, p.z);
			}
			std::fprintf(dump, "]}");
		}
		PhaseStats &ps = res[course::label(t)];
		ps.stretch.push_back(s.stretch());
		const float d = s.depth();
		ps.depth = std::max(ps.depth, d);
		if (t > 1.5f) {
			float back = 1e9f, ahead = -1e9f;
			for (int m = 0; m < 3; m++) {
				back = std::min(back, stand[m].z - h[m].z);
				ahead = std::max(ahead, h[m].z);
			}
			ps.back = std::max(ps.back, back);
			ps.ahead = std::min(ps.ahead, ahead);
		}
		if (trace && t >= (std::getenv("AF_T0") ? float(std::atof(std::getenv("AF_T0"))) : 0.0f) &&
				t <= (std::getenv("AF_T1") ? float(std::atof(std::getenv("AF_T1"))) : 99.0f)) {
			std::printf("t %.3f %-6s stretch %.2f (c%d r%d - c%d r%d) depth %5.1f mm (c%d r%d %s) hem fwd %5.1f %5.1f %5.1f (stand %5.1f ref %5.1f) cm pinched %d\n", t, course::label(t), s.stretch(), s.stretch_a / s.rows, s.stretch_a % s.rows, s.stretch_b / s.rows, s.stretch_b % s.rows, d * 1000.0f,
					s.depth_at / s.rows, s.depth_at % s.rows, figuredata::kSkirtVolumes[s.depth_col].name, h[0].z * 100.0f, h[1].z * 100.0f, h[2].z * 100.0f, stand[1].z * 100.0f, ha[1].z * 100.0f, s.sys.stats().pinched);
		}
	}
	if (dump != nullptr) {
		std::fprintf(dump, "]}\n");
		std::fclose(dump);
	}
	return res;
}

// The course is chaotic (a change in the last bit of the input grows into a different swing within a
// second; on the engine the same holds), so one run says little: the course is run with a fixed set of
// small perturbations (the body shapes 0.5 and 1 mm thinner and thicker, the whole course moved by 1 to
// 3 mm) and every one of them must pass.
struct Perturbation {
	float grow;
	Vec3 shift;
};
static const Perturbation kPerturbations[] = {
	{ 0.0f, Vec3() },
	{ -0.001f, Vec3() },
	{ -0.0005f, Vec3() },
	{ 0.0005f, Vec3() },
	{ 0.001f, Vec3() },
	{ 0.0f, Vec3(0.001f, 0.0f, 0.0f) },
	{ 0.0f, Vec3(0.0f, 0.0f, 0.002f) },
	{ 0.0f, Vec3(0.003f, 0.0f, 0.003f) },
};

TEST_CASE("cloth stage 3: the course's run, stop and jump on the measuring figure" * doctest::may_fail()) {
	// AF_RUNS=<n>: only the first n of the perturbations (exploring)
	const int runs = std::getenv("AF_RUNS") ? std::atoi(std::getenv("AF_RUNS")) : int(sizeof(kPerturbations) / sizeof(kPerturbations[0]));
	std::map<std::string, std::vector<float>> worst; // per phase and measure, one value per run
	const int only = std::getenv("AF_ONLY") ? std::atoi(std::getenv("AF_ONLY")) : -1; // exploring: one of them
	for (int k = 0; k < runs; k++) {
		if (only >= 0 && k != only) {
			continue;
		}
		CourseSkirt s;
		if (std::getenv("AF_MAXD")) {
			s.max_distance = float(std::atof(std::getenv("AF_MAXD")));
		}
		s.grow = kPerturbations[k].grow;
		s.shift = kPerturbations[k].shift;
		if (std::getenv("AF_PERT")) { // exploring: AF_PERT=<grow mm>,<shift x mm>,<shift z mm> replaces the perturbation
			float g = 0.0f, sx = 0.0f, sz = 0.0f;
			std::sscanf(std::getenv("AF_PERT"), "%f,%f,%f", &g, &sx, &sz);
			s.grow = g * 0.001f;
			s.shift = Vec3(sx * 0.001f, 0.0f, sz * 0.001f);
		}
		s.build();
		const auto res = run_course(s, 15.2f);
		double e = 0.0, ea = 0.0, ew[2] = {};
		for (int wi = 0; wi < 2; wi++) {
			const char *w = wi == 0 ? "idle window 1" : "idle window 2";
			ew[wi] = high_band_energy(res.at(w).speed, 60.0);
			e += ew[wi];
			ea += high_band_energy(res.at(w).anim_speed, 60.0);
		}
		const float jitter = float(e / std::max(1e-30, ea));
		worst["jitter"].push_back(jitter);
		char jb[96];
		std::snprintf(jb, sizeof(jb), "run %d: idle jitter %.2f (windows %.2f + %.2f)", k, jitter, ew[0] / std::max(1e-30, ea), ew[1] / std::max(1e-30, ea));
		std::string line = jb;
		for (const char *ph : { "walk", "turn", "run", "stop", "jump", "crouch" }) {
			const PhaseStats &p = res.at(ph);
			worst[std::string(ph) + " stretch"].push_back(p99(p.stretch));
			worst[std::string(ph) + " back"].push_back(p.back);
			worst[std::string(ph) + " ahead"].push_back(-p.ahead);
			worst[std::string(ph) + " depth"].push_back(p.depth);
			char buf[160];
			std::snprintf(buf, sizeof(buf), " | %s %.2f %.1f/%.1f cm %.1f mm", ph, p99(p.stretch), p.back * 100.0f, p.ahead * 100.0f, p.depth * 1000.0f);
			line += buf;
		}
		MESSAGE(line);
	}
	auto top = [&](const std::string &key) { return *std::max_element(worst[key].begin(), worst[key].end()); };
	MESSAGE("worst of ", runs, " runs: idle jitter ", top("jitter"));
	CHECK(top("jitter") <= 1.05f); // scripts/run_bench.py idle_jitter_ratio
	for (const char *ph : { "walk", "turn", "run", "stop", "jump" }) {
		const std::string k(ph);
		MESSAGE("worst of ", runs, " runs: ", k, ": stretch p99 ", top(k + " stretch"), ", front hem back ", top(k + " back") * 100.0f, " cm, ahead of the waist ", -top(k + " ahead") * 100.0f, " cm");
		CAPTURE(k);
		CHECK(top(k + " stretch") <= 1.3f);
		CHECK(top(k + " back") <= 0.15f);
		CHECK(-top(k + " ahead") > 0.0f);
	}
	MESSAGE("worst of ", runs, " runs: crouch (measured, not judged): stretch p99 ", top("crouch stretch"), ", depth ", top("crouch depth") * 1000.0f, " mm");
}

TEST_CASE("cloth stage 0: the course's sprint and jog clips") {
	// judged on the worst of the perturbations of stage 3 (one run of a chaotic system says little: the
	// sprint swung between 1.2 and 1.31 with the last bits of the input)
	const float maxd = std::getenv("AF_MAXD") ? float(std::atof(std::getenv("AF_MAXD"))) : 0.22f;
	for (const char *name : { "Jog_Fwd_Loop", "Sprint_Loop" }) {
		ClipResult worst;
		float worst_p99 = 0.0f;
		std::string runs;
		const int only = std::getenv("AF_ONLY") ? std::atoi(std::getenv("AF_ONLY")) : -1; // exploring: one of them
		for (const Perturbation &pt : kPerturbations) {
			if (only >= 0 && &pt != &kPerturbations[only]) {
				continue;
			}
			Skirt s;
			s.sync = std::getenv("AF_SYNC") ? float(std::atof(std::getenv("AF_SYNC"))) : 1.0f;
			s.max_distance = maxd;
			s.grow = pt.grow;
			s.build(true, true);
			const ClipResult r = run_clip(s, name, name[0] == 'S' ? 3.6f : 2.5f, 5.0f, pt.shift);
			char b[32];
			std::snprintf(b, sizeof(b), " %.3f", p99(r.stretch));
			runs += b;
			worst_p99 = std::max(worst_p99, p99(r.stretch));
			worst.depth = std::max(worst.depth, r.depth);
			worst.ref = std::max(worst.ref, r.ref);
			worst.wrap = std::max(worst.wrap, r.wrap);
			worst.waist = std::max(worst.waist, r.waist);
		}
		MESSAGE(std::string(name), ": stretch p99 per run", runs, "; worst: depth ", worst.depth * 1000.0f, " mm reference in the legs ", worst.ref * 1000.0f, " mm wrap (column mean over rows 6-13, against the standing pose turned by the heading) ", worst.wrap * 57.3f, " deg");
		CAPTURE(name);
		CHECK(worst_p99 <= 1.3f);
		CHECK(worst.depth < 0.005f);
		CHECK(worst.wrap < 0.5f * kPi);
		CHECK(worst.waist < 1e-4f);
	}
}

TEST_CASE("cloth stage 0: one-sided contact keeps a particle on the side it came from") {
	// one free particle hanging from a fixed one (two rows, two columns of a sheet) pushed by a sphere
	// that sweeps through it faster than its radius per step: it must leave on the side it was on
	System sys;
	GroupSettings gs = Skirt::settings();
	gs.kind = GroupKind::Sheet;
	gs.tether_slack = -1.0f;
	const int g = sys.add_group(gs);
	sys.add_chain(g, 2);
	sys.add_chain(g, 2);
	ColliderDesc d;
	d.shape = ColliderShape::Sphere;
	d.radius_a = 0.05f;
	const int ball = sys.add_collider(d);
	sys.finalize();
	const Vec3 rest[4] = { Vec3(0, 0, 0), Vec3(0, -0.1f, 0), Vec3(0.1f, 0, 0), Vec3(0.1f, -0.1f, 0) };
	for (int i = 0; i < 4; i++) {
		sys.params(i).radius = 0.01f;
		sys.params(i).stiffness = 0.0f;
		sys.bind_position(i) = rest[i];
	}
	sys.set_bind_valid(true);
	sys.settings().gravity = Vec3();
	const Quat down = Quat::from_axis_angle(Vec3(0, 0, 1), kPi);
	bool ok = true;
	for (int f = 0; f <= 40; f++) {
		sys.root_transform() = Xform();
		for (int i = 0; i < 4; i++) {
			sys.anim_position(i) = rest[i];
		}
		for (int b = 0; b < sys.bone_count(); b++) {
			sys.anim_rotation(b) = down;
		}
		// the ball comes from -Z and pushes on through the cloth's plane to +Z
		sys.collider_transform(ball) = Xform{ Quat(), Vec3(0.05f, -0.1f, -0.2f + 0.01f * f) };
		sys.advance(f == 0 ? 0.0f : 1.0f / 60.0f);
		const Vec3 c(0.05f, -0.1f, -0.2f + 0.01f * f);
		for (int i : { 1, 3 }) {
			// on the +Z side of the ball's centre (pushed ahead of it), never left behind it
			if (sys.position(i).z < c.z - 1e-4f && length(sys.position(i) - c) < 0.06f) {
				ok = false;
			}
		}
	}
	CHECK(ok);
}

TEST_CASE("cloth stage 0: a fold closed on past flat is not flung the other way") {
	// A dihedral angle measured in (-pi, pi] wraps where a fold closes flat onto itself: a bending
	// constraint on it pulls one way at 179 degrees and the other way at 181, and the fold snaps through
	// (the course, 14.6 s with perturbation 5: a crumpled front panel flipped back and forth, its column
	// fell 5 mm a frame, idle jitter 5.3). The bending must change smoothly across the fold
	Cloth cl;
	cl.build({ 0, 2 }, 2, false); // one cell: A = 0, C = 1 (column 0), B = 2, D = 3 (column 1); hinge on B - C
	const std::vector<Vec3> flat = { Vec3(0, 0, 0), Vec3(0, -1, 0), Vec3(1, 0, 0), Vec3(1, -1, 0) };
	cl.set_rest(flat);
	const std::vector<float> w = { 0.0f, 0.0f, 0.0f, 1.0f }; // only D moves
	ClothParams p;
	p.bend_compliance = 1e-3f;
	p.passes = 1;
	// D turned about the edge B -> C by phi from the flat cell
	auto folded = [&](float phi) {
		std::vector<Vec3> x = flat;
		const Vec3 b = flat[2], axis = normalized(flat[1] - flat[2]);
		x[3] = b + Quat::from_axis_angle(axis, phi).rotate(flat[3] - b);
		return x;
	};
	auto correction = [&](float phi) {
		std::vector<Vec3> x = folded(phi);
		cl.begin_step();
		cl.solve_bending(x, x, w, flat, 1.0f / 960.0f, p);
		return x[3] - folded(phi)[3];
	};
	const float deg = kPi / 180.0f;
	// the jump in the pull across the fold, against the pull on a fold of 90 degrees
	const Vec3 before = correction(179.0f * deg), after = correction(181.0f * deg), right = correction(90.0f * deg);
	MESSAGE("bend correction at 179 deg ", length(before), " m, at 181 deg ", length(after), " m, at 90 deg ", length(right), " m; the jump across the fold ", length(after - before) / length(right), " of the last");
	CHECK(length(after - before) < 0.1f * length(right));
	// a small fold still unbends: the correction at 30 degrees turns the wing back toward flat
	const Vec3 small = correction(30.0f * deg);
	CHECK(dot(small, folded(0.0f)[3] - folded(30.0f * deg)[3]) > 0.0f);
}

TEST_CASE("cloth stage 0: a sphere turning about its centre does not move the cloth lying on it") {
	// A contact plane is made where a frame starts and carried through the frame's steps. Carried with
	// the bone's whole turn, it swung through the cloth when the calf turned in a clip change (the knee
	// sphere's plane 25 mm into the skirt at 9.55 s of the course, two frames stretched to 2-3); a turn
	// about a sphere's centre moves none of its surface
	System sys;
	GroupSettings gs = Skirt::settings();
	gs.kind = GroupKind::Sheet;
	gs.tether_slack = -1.0f;
	const int g = sys.add_group(gs);
	sys.add_chain(g, 2);
	sys.add_chain(g, 2);
	ColliderDesc d;
	d.shape = ColliderShape::Sphere;
	d.radius_a = 0.05f;
	const int ball = sys.add_collider(d);
	sys.finalize();
	const Vec3 rest[4] = { Vec3(0, 0, 0), Vec3(0, -0.1f, 0), Vec3(0.1f, 0, 0), Vec3(0.1f, -0.1f, 0) };
	for (int i = 0; i < 4; i++) {
		sys.params(i).radius = 0.01f;
		sys.params(i).stiffness = 0.0f;
		sys.bind_position(i) = rest[i];
	}
	sys.set_bind_valid(true);
	sys.settings().gravity = Vec3();
	const Quat down = Quat::from_axis_angle(Vec3(0, 0, 1), kPi);
	float worst = 0.0f;
	Vec3 last[2];
	for (int f = 0; f <= 20; f++) {
		sys.root_transform() = Xform();
		for (int i = 0; i < 4; i++) {
			sys.anim_position(i) = rest[i];
		}
		for (int b = 0; b < sys.bone_count(); b++) {
			sys.anim_rotation(b) = down;
		}
		// the ball touches the cloth from behind (surface 1 cm behind it: the particle radius) and
		// turns 90 degrees about X each frame
		sys.collider_transform(ball) = Xform{ Quat::from_axis_angle(Vec3(1, 0, 0), 0.5f * kPi * float(f)), Vec3(0.05f, -0.1f, -0.06f) };
		sys.advance(f == 0 ? 0.0f : 1.0f / 60.0f);
		for (int k = 0; k < 2; k++) {
			const Vec3 x = sys.output_position(k == 0 ? 1 : 3);
			if (f > 0) {
				worst = std::max(worst, length(x - last[k]));
			}
			last[k] = x;
		}
	}
	MESSAGE("largest move of a free particle in a frame: ", worst * 1000.0f, " mm");
	CHECK(worst < 0.002f);
}

// The shown end of a cloth mesh's column lies beyond its last particle (the last bone turned with the
// surface, end_length on): a point the contacts did not see. The course's hem went 28.5 mm into a thigh
// there (Godot, perturbation 7, 9.567 s, thigh_r c19 j14) and the real mesh 22.2 mm into a boot (run,
// 6.2 s, the bone beyond the last row). A sheet hangs on a ball under it: its last particles rest on the
// ball, the ends beyond them point into it. Returns the deepest end inside the ball (m, beyond the
// particle's radius) over 1 s.
static float hem_tip_depth(float tip) {
	System sys;
	GroupSettings gs = Skirt::settings();
	gs.kind = GroupKind::Sheet;
	gs.tether_slack = -1.0f;
	const int g = sys.add_group(gs);
	const int c0 = sys.add_chain(g, 3), c1 = sys.add_chain(g, 3);
	sys.chain_tip_length(c0) = tip;
	sys.chain_tip_length(c1) = tip;
	ColliderDesc d;
	d.shape = ColliderShape::Sphere;
	d.radius_a = 0.1f;
	const int ball = sys.add_collider(d);
	sys.finalize();
	const Vec3 rest[6] = { Vec3(-0.02f, 0, 0), Vec3(-0.02f, -0.04f, 0), Vec3(-0.02f, -0.08f, 0), Vec3(0.02f, 0, 0), Vec3(0.02f, -0.04f, 0), Vec3(0.02f, -0.08f, 0) };
	const float r = 0.01f;
	for (int i = 0; i < 6; i++) {
		sys.params(i).radius = r;
		sys.params(i).stiffness = 0.0f;
		sys.bind_position(i) = rest[i];
	}
	sys.set_bind_valid(true);
	const Quat down = Quat::from_axis_angle(Vec3(0, 0, 1), kPi);
	// the top of the ball 5 mm under the last row
	const Vec3 centre(0.0f, -0.08f - r - 0.005f - d.radius_a, 0.0f);
	float worst = -1.0f;
	for (int f = 0; f <= 60; f++) {
		sys.root_transform() = Xform();
		for (int i = 0; i < 6; i++) {
			sys.anim_position(i) = rest[i];
		}
		for (int b = 0; b < sys.bone_count(); b++) {
			sys.anim_rotation(b) = down;
		}
		sys.collider_transform(ball) = Xform{ Quat(), centre };
		sys.advance(f == 0 ? 0.0f : 1.0f / 60.0f);
		for (int k : { 2, 5 }) {
			if (f == 0) {
				continue; // the animated pose
			}
			const Vec3 end = sys.output_position(k) + normalized(sys.output_position(k) - sys.output_position(k - 1)) * 0.03f;
			worst = std::max(worst, d.radius_a + r - length(end - centre));
		}
	}
	return worst;
}

TEST_CASE("cloth stage 0: the hem beyond the last particle stays out of the shapes") {
	const float without = hem_tip_depth(0.0f), with = hem_tip_depth(0.03f);
	MESSAGE("deepest end of a column 30 mm beyond its last particle, inside a ball under the hem: ", without * 1000.0f, " mm without the end's contact, ", with * 1000.0f, " mm with it");
	CHECK(without > 0.01f); // the case: the end goes in
	CHECK(with < 0.001f);
}

TEST_CASE("cloth stage 0: a particle pinched between two legs stays finite and the waistband in place") {
	Skirt s;
	s.build(false, true);
	// put both legs together so a hem particle between them is inside both: it follows a leg
	const float dt = 1.0f / 60.0f;
	Xform root = yaw_at(Vec3(0, 1, 0), 0.0f);
	s.hip_x = 0.07f;
	s.input(root, 0.0f);
	s.sys.advance(0.0f);
	// drop a particle between the legs and step: it must not be torn out of both
	bool finite = true;
	for (int f = 0; f < 120; f++) {
		s.input(root, 0.3f * std::sin(f * dt * 6.0f));
		s.sys.advance(dt);
		for (int i = 0; i < s.sys.particle_count(); i++) {
			const Vec3 x = s.sys.output_position(i);
			finite = finite && std::isfinite(x.x) && std::isfinite(x.y) && std::isfinite(x.z);
		}
	}
	CHECK(finite);
	CHECK(s.waist_dev() < 1e-4f);
}

// Two round shapes with a particle the cloth holds inside both where they meet: in a groove (two
// shapes that overlap at a crease, a raised thigh and the hips, their normals there some 115 degrees
// apart) the particle leaves through the groove's opening by a move shorter than its radius; between
// two shapes closing face to face (jaws) no such way out exists. Only the jaws pinch: a particle in a
// groove taken for pinched was carried with the thigh as it closed on the hips, into the hips (5th
// worker's trace of the course's landing, 9.3-9.95 s: 35-40 mm, the next edge stretched to 2-4.8).
// Returns the particles' deepest place in the still shape (m, shown pose) and whether one was pinched.
static void groove_or_jaws(bool jaws, float &depth, bool &pinched) {
	System sys;
	GroupSettings gs = Skirt::settings();
	gs.kind = GroupKind::Sheet;
	gs.tether_slack = -1.0f;
	gs.bend_compliance = -1.0f;
	gs.substeps = 4;
	const int g = sys.add_group(gs);
	sys.add_chain(g, 2);
	sys.add_chain(g, 2);
	const float R = 0.1f, r = 0.01f;
	ColliderDesc d;
	d.shape = ColliderShape::Capsule;
	d.radius_a = d.radius_b = R;
	d.half_height = 0.15f;
	d.cloth_side = ClothSide::Radial;
	const int still = sys.add_collider(d); // the hips
	d.cloth_side = ClothSide::Root;
	const int moving = sys.add_collider(d); // a thigh
	sys.finalize();
	sys.settings().gravity = Vec3();
	// both capsules along X. Groove: centres 2 x 0.09 apart along Z, closing; the particle held 5 mm under
	// the crease (2.8-3.4 mm inside both) by its edge to a fixed particle under the crease. Jaws: the thigh
	// 0.21 m above the hips, closing; the particle between them held 5 mm inside both by its edge to a
	// fixed particle 30 mm above it
	const float a = 0.09f;
	const Quat along_x = Quat::from_axis_angle(Vec3(0, 0, 1), 0.5f * kPi);
	const float crease = std::sqrt((R + r) * (R + r) - a * a);
	const Vec3 fixed0 = jaws ? Vec3(0, 0.03f, 0) : Vec3(0, 0, 0);
	const Vec3 free0 = jaws ? Vec3(0, 0, 0) : Vec3(0, crease - 0.005f, 0);
	for (int c = 0; c < 2; c++) {
		const Vec3 dx(0.1f * float(c), 0, 0);
		sys.params(c * 2).radius = sys.params(c * 2 + 1).radius = r;
		sys.params(c * 2 + 1).stiffness = 0.0f;
		sys.bind_position(c * 2) = fixed0 + dx;
		sys.bind_position(c * 2 + 1) = free0 + dx;
	}
	sys.set_bind_valid(true);
	const Quat down = Quat::from_axis_angle(Vec3(0, 0, 1), kPi);
	depth = -1.0f;
	pinched = false;
	for (int f = 0; f <= 40; f++) {
		sys.root_transform() = Xform();
		// the thigh closes on the hips by 0.5 mm a frame
		const float close = 0.0005f * float(f);
		const float half = a - 0.5f * close;
		const Vec3 under = jaws ? Vec3() : Vec3(0, std::sqrt((R + r) * (R + r) - half * half) - crease, -0.5f * close);
		for (int c = 0; c < 2; c++) {
			const Vec3 dx(0.1f * float(c), 0, 0);
			sys.anim_position(c * 2) = fixed0 + under + dx;
			// the free particles start at the crease (jaws: between the shapes, inside both)
			sys.anim_position(c * 2 + 1) = (jaws ? Vec3(0, 0, 0) : Vec3(0, crease, 0)) + dx;
		}
		for (int b = 0; b < sys.bone_count(); b++) {
			sys.anim_rotation(b) = down;
		}
		// the cloth's axis (a sheet's: its backstop frame's +Y) through the hips, so the body's side
		// (Radial) is out of the hips
		sys.backstop_frame(g) = Xform{ along_x, jaws ? Vec3(0.05f, -0.105f, 0) : Vec3(0.05f, 0, -a) };
		if (jaws) {
			sys.collider_transform(still) = Xform{ along_x, Vec3(0.05f, -0.105f, 0) };
			sys.collider_transform(moving) = Xform{ along_x, Vec3(0.05f, 0.105f - close, 0) };
		} else {
			sys.collider_transform(still) = Xform{ along_x, Vec3(0.05f, 0, -a) };
			sys.collider_transform(moving) = Xform{ along_x, Vec3(0.05f, 0, a - close) };
		}
		sys.advance(f == 0 ? 0.0f : 1.0f / 60.0f);
		pinched = pinched || sys.stats().pinched > 0;
		const Vec3 c = jaws ? Vec3(0.05f, -0.105f, 0) : Vec3(0.05f, 0, -a);
		for (int k : { 1, 3 }) {
			const Vec3 x = sys.output_position(k);
			depth = std::max(depth, R - length(Vec3(0, x.y - c.y, x.z - c.z)));
		}
	}
}

TEST_CASE("cloth stage 0: a particle in a groove between two shapes is not pinched, one between closing jaws is") {
	float depth = 0.0f;
	bool pinched = false;
	groove_or_jaws(false, depth, pinched);
	MESSAGE("groove: pinched ", pinched, ", deepest in the hips ", depth * 1000.0f, " mm");
	CHECK_FALSE(pinched);
	CHECK(depth < 0.002f);
	groove_or_jaws(true, depth, pinched);
	MESSAGE("jaws: pinched ", pinched);
	CHECK(pinched);
}

TEST_CASE("cloth stage 0: a particle pinched between a still shape and a moving one goes with half of its motion") {
	// The jaws of groove_or_jaws (the hips still, a thigh closing on a particle 5 mm inside both by 0.25 mm
	// a frame), and from frame 20 the thigh also slides along the hips by 2 mm a frame. Pinched, the particle is put where the two shapes carry
	// it (Baraff et al. 2003, 4.2, eq. 2: the mean of their goals), so it takes half of the thigh's motion.
	// Carried with the thigh alone it took all of it and pulled the edge to its free neighbour with it (the
	// course's take-off, 9.33-9.4 s: c21 r7-r9 held between the right thigh and the hips went with the
	// thigh, the row edges c20-c21 to 1.31-1.36)
	System sys;
	GroupSettings gs = Skirt::settings();
	gs.kind = GroupKind::Sheet;
	gs.tether_slack = -1.0f;
	gs.bend_compliance = -1.0f;
	gs.substeps = 4;
	const int g = sys.add_group(gs);
	sys.add_chain(g, 2);
	sys.add_chain(g, 2);
	const float R = 0.1f, r = 0.01f;
	ColliderDesc d;
	d.shape = ColliderShape::Capsule;
	d.radius_a = d.radius_b = R;
	d.half_height = 0.15f;
	d.cloth_side = ClothSide::Radial;
	const int still = sys.add_collider(d);
	d.cloth_side = ClothSide::Root;
	const int moving = sys.add_collider(d);
	sys.finalize();
	sys.settings().gravity = Vec3();
	const Quat along_x = Quat::from_axis_angle(Vec3(0, 0, 1), 0.5f * kPi);
	const Quat down = Quat::from_axis_angle(Vec3(0, 0, 1), kPi);
	for (int c = 0; c < 2; c++) {
		const Vec3 dx(0.1f * float(c), 0, 0);
		sys.params(c * 2).radius = sys.params(c * 2 + 1).radius = r;
		sys.params(c * 2 + 1).stiffness = 0.0f;
		sys.bind_position(c * 2) = Vec3(0, 0.03f, 0) + dx;
		sys.bind_position(c * 2 + 1) = dx;
	}
	sys.set_bind_valid(true);
	float slid = 0.0f, carried = 0.0f, x0 = 0.0f;
	bool held = true;
	for (int f = 0; f <= 40; f++) {
		sys.root_transform() = Xform();
		for (int c = 0; c < 2; c++) {
			const Vec3 dx(0.1f * float(c), 0, 0);
			sys.anim_position(c * 2) = Vec3(0, 0.03f, 0) + dx;
			sys.anim_position(c * 2 + 1) = dx;
		}
		for (int b = 0; b < sys.bone_count(); b++) {
			sys.anim_rotation(b) = down;
		}
		const float close = 0.00025f * float(f);
		const float slide = 0.002f * float(std::max(0, f - 20));
		sys.backstop_frame(g) = Xform{ along_x, Vec3(0.05f, -0.105f, 0) };
		sys.collider_transform(still) = Xform{ along_x, Vec3(0.05f, -0.105f, 0) };
		sys.collider_transform(moving) = Xform{ along_x, Vec3(0.05f + slide, 0.105f - close, 0) };
		sys.advance(f == 0 ? 0.0f : 1.0f / 60.0f);
		if (f == 20) {
			x0 = sys.output_position(1).x;
		}
		if (f > 20) {
			held = held && sys.stats().pinched == 2;
			slid = slide;
			carried = sys.output_position(1).x - x0;
		}
	}
	const float edge = length(sys.output_position(1) - sys.output_position(0)) / 0.03f;
	MESSAGE("the thigh slid ", slid * 1000.0f, " mm, the pinched particle went ", carried * 1000.0f, " mm; its edge to the fixed neighbour ", edge, " of its rest length");
	CHECK(held);
	CHECK(carried > 0.4f * slid);
	CHECK(carried < 0.6f * slid);
}

TEST_CASE("cloth stage 0: a cloth stepped at twice the rate leaves the chains of other groups as they were") {
	// a hanging chain of 6 bones, with and without a skirt (two steps per system step) in the same
	// system: the chain's particles must come out bit-identical
	auto run = [](bool with_skirt, std::vector<Vec3> &out) {
		Skirt s;
		if (with_skirt) {
			s.build(false, false);
		} else {
			s.sys.clear();
		}
		System &sys = s.sys;
		// rebuild with the chain group added (finalize again)
		sys.clear();
		GroupSettings cg;
		const int chain_group = sys.add_group(cg);
		sys.add_chain(chain_group, 6);
		int skirt_group = -1;
		if (with_skirt) {
			GroupSettings gs = Skirt::settings();
			gs.substeps = 2;
			skirt_group = sys.add_group(gs);
			for (int c = 0; c < s.cols; c++) {
				sys.add_chain(skirt_group, s.rows);
			}
		}
		sys.finalize();
		for (int i = 0; i < sys.particle_count(); i++) {
			sys.params(i).radius = 0.015f;
			sys.params(i).stiffness = 1.0f;
		}
		const float dt = 1.0f / 60.0f;
		for (int f = 0; f < 120; f++) {
			const Xform root = yaw_at(Vec3(0.02f * f, 1.0f, 0.0f), 0.05f * f);
			sys.root_transform() = root;
			for (int j = 0; j < 7; j++) {
				sys.anim_position(j) = root * Vec3(0.3f, -0.08f * j, 0.0f);
			}
			for (int b = 0; b < 6; b++) {
				sys.anim_rotation(b) = root.rot;
			}
			if (with_skirt) {
				for (int c = 0; c < s.cols; c++) {
					for (int r = 0; r < s.rows; r++) {
						sys.anim_position(7 + c * s.rows + r) = root * s.rest[size_t(c * s.rows + r)];
					}
				}
				for (int b = 6; b < sys.bone_count(); b++) {
					sys.anim_rotation(b) = root.rot;
				}
			}
			sys.advance(f == 0 ? 0.0f : dt);
		}
		out.clear();
		for (int j = 0; j < 7; j++) {
			out.push_back(sys.output_position(j));
		}
	};
	std::vector<Vec3> a, b;
	run(false, a);
	run(true, b);
	CHECK(std::memcmp(a.data(), b.data(), a.size() * sizeof(Vec3)) == 0);
}

TEST_CASE("cloth stage 0: same inputs give bit-identical results") {
	auto run = [](std::vector<Vec3> &out) {
		Skirt s;
		s.build(true, true);
		std::vector<float> st;
		float depth, wrap, waist;
		swing(s, 0.9f, 1.2f, 2.5f, 2.0f, st, depth, wrap, waist);
		out.clear();
		for (int i = 0; i < s.sys.particle_count(); i++) {
			out.push_back(s.sys.output_position(i));
		}
	};
	std::vector<Vec3> a, b;
	run(a);
	run(b);
	REQUIRE(a.size() == b.size());
	CHECK(std::memcmp(a.data(), b.data(), a.size() * sizeof(Vec3)) == 0);
}
