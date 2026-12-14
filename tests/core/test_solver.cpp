// Unit tests of the engine-independent solver (doctest).
#define DOCTEST_CONFIG_IMPLEMENT_WITH_MAIN
#define DOCTEST_CONFIG_NO_EXCEPTIONS_BUT_WITH_ALL_ASSERTS
#include "doctest/doctest.h"

#include "core/af_solver.h"

#include <cmath>
#include <cstring>
#include <functional>
#include <vector>

using namespace af;

namespace {

constexpr float kPi = 3.14159265358979f;

// One vertical chain of `bones` bones hanging from a root at height y0 (bone length len).
struct Rig {
	System sys;
	int group = 0;
	std::vector<int> chains;
	int bones = 0;
	float len = 0.1f;
	std::vector<Vec3> rest_offsets; // per particle, relative to the root transform
	std::vector<int> particle;

	void build(GroupKind kind, int chain_count, int bone_count, float bone_len, float ring_radius, const GroupSettings &gs_in = GroupSettings()) {
		sys.clear();
		GroupSettings gs = gs_in;
		gs.kind = kind;
		group = sys.add_group(gs);
		bones = bone_count;
		len = bone_len;
		chains.clear();
		rest_offsets.clear();
		for (int c = 0; c < chain_count; c++) {
			const int ci = sys.add_chain(group, bone_count);
			chains.push_back(ci);
			const float th = chain_count > 1 ? 2.0f * kPi * c / chain_count : 0.0f;
			const Vec3 radial(std::sin(th), 0.0f, std::cos(th));
			for (int j = 0; j <= bone_count; j++) {
				rest_offsets.push_back(radial * ring_radius + Vec3(0, -bone_len * j, 0));
			}
		}
		sys.finalize();
	}

	// Animated pose = the rest offsets carried by the root transform; bones point down (-Y), so the
	// bone basis turns +Y to -Y.
	void set_input(const Xform &root) {
		sys.root_transform() = root;
		const Quat down = Quat::from_axis_angle(Vec3(0, 0, 1), kPi);
		for (int i = 0; i < sys.particle_count(); i++) {
			sys.anim_position(i) = root * rest_offsets[i];
		}
		for (int b = 0; b < sys.bone_count(); b++) {
			sys.anim_rotation(b) = root.rot * down;
		}
		for (int g = 0; g < sys.group_count(); g++) {
			sys.backstop_frame(g) = root;
		}
	}

	Vec3 tip(int chain = 0) const {
		const int p = sys.chain_first_particle(chains[chain]) + sys.chain_particle_count(chains[chain]) - 1;
		return sys.output_position(p);
	}
};

Xform at(const Vec3 &p, float yaw = 0.0f) {
	return { Quat::from_axis_angle(Vec3(0, 1, 0), yaw), p };
}

// Root path used by the frame-rate tests: still, a run start, a stop and a turn (continuous in time).
Xform path(double t) {
	double x = 0.0;
	if (t > 0.3) {
		const double u = std::min(t, 1.2) - 0.3;
		x += 3.0 * u; // 3 m/s from 0.3 s to 1.2 s
	}
	const float yaw = t > 1.2 ? float(std::min(1.0, (t - 1.2) / 0.2) * kPi) : 0.0f;
	const float bob = float(0.03 * std::sin(t * 2.0 * kPi * 2.8));
	return at(Vec3(float(x), 1.0f + bob, 0.0f), yaw);
}

// Plays `path` at a fixed frame rate and records the tips (root frame) at the times of `times`.
std::vector<Vec3> play(Rig &rig, double fps, const std::vector<double> &times, double jitter = 0.0) {
	std::vector<Vec3> out;
	double t = 0.0;
	rig.set_input(path(0.0));
	rig.sys.advance(0.0f);
	size_t next = 0;
	unsigned seed = 12345u;
	while (next < times.size()) {
		double dt = 1.0 / fps;
		if (jitter > 0.0) {
			seed = seed * 1664525u + 1013904223u;
			const double r = double(seed >> 8) / double(1u << 24);
			dt *= 1.0 + jitter * (2.0 * r - 1.0);
		}
		if (t + dt > times[next] - 1e-9 && t < times[next] - 1e-9) {
			dt = times[next] - t; // land exactly on the sample time
		}
		t += dt;
		rig.set_input(path(t));
		rig.sys.advance(float(dt));
		if (std::fabs(t - times[next]) < 1e-6) {
			const Xform inv = path(t).inverse();
			for (int c = 0; c < int(rig.chains.size()); c++) {
				out.push_back(inv * rig.tip(c));
			}
			next++;
		}
	}
	return out;
}

float rms_diff(const std::vector<Vec3> &a, const std::vector<Vec3> &b) {
	double s = 0.0;
	for (size_t i = 0; i < a.size(); i++) {
		s += length_sq(a[i] - b[i]);
	}
	return float(std::sqrt(s / double(a.size())));
}

} // namespace

TEST_CASE("math: quaternion rotation and rotation_between") {
	const Quat q = Quat::from_axis_angle(Vec3(0, 0, 1), kPi * 0.5f);
	const Vec3 r = q.rotate(Vec3(1, 0, 0));
	CHECK(r.x == doctest::Approx(0.0f).epsilon(1e-5));
	CHECK(r.y == doctest::Approx(1.0f).epsilon(1e-5));
	const Quat b = rotation_between(Vec3(0, 1, 0), normalized(Vec3(1, 1, 0)));
	const Vec3 u = b.rotate(Vec3(0, 1, 0));
	CHECK(u.x == doctest::Approx(0.70710678f).epsilon(1e-4));
	const Quat opposite = rotation_between(Vec3(0, 1, 0), Vec3(0, -1, 0));
	CHECK(opposite.rotate(Vec3(0, 1, 0)).y == doctest::Approx(-1.0f).epsilon(1e-4));
	float s, t;
	closest_segment_segment(Vec3(-1, 0, 0), Vec3(1, 0, 0), Vec3(0, -1, 1), Vec3(0, 1, 1), s, t);
	CHECK(s == doctest::Approx(0.5f));
	CHECK(t == doctest::Approx(0.5f));
}

TEST_CASE("stretch: a chain keeps its bone lengths under gravity and motion") {
	Rig rig;
	GroupSettings gs;
	gs.max_stretch = 0.02f;
	rig.build(GroupKind::Chains, 1, 6, 0.1f, 0.0f, gs);
	for (int i = 0; i < rig.sys.particle_count(); i++) {
		rig.sys.params(i).stiffness = 0.0f;
	}
	double t = 0.0;
	float worst = 0.0f;
	for (int f = 0; f < 120; f++) {
		t += 1.0 / 60.0;
		rig.set_input(path(t));
		rig.sys.advance(1.0f / 60.0f);
		for (int j = 1; j <= rig.bones; j++) {
			const float l = length(rig.sys.position(j) - rig.sys.position(j - 1));
			worst = std::max(worst, std::fabs(l - 0.1f) / 0.1f);
		}
	}
	CHECK(worst <= 0.025f); // the hard cap runs root to tip; later passes may stretch a little again
}

TEST_CASE("shape: stiffness holds the animated shape against gravity") {
	auto sag = [](float stiffness) {
		Rig rig;
		rig.build(GroupKind::Chains, 1, 5, 0.1f, 0.0f);
		for (int i = 0; i < rig.sys.particle_count(); i++) {
			rig.sys.params(i).stiffness = stiffness;
		}
		// the animated chain points sideways (+X); gravity pulls it down
		for (int j = 0; j <= 5; j++) {
			rig.rest_offsets[j] = Vec3(0.1f * j, 0, 0);
		}
		for (int f = 0; f < 240; f++) {
			rig.set_input(at(Vec3(0, 1, 0)));
			rig.sys.advance(1.0f / 60.0f);
		}
		return 1.0f - rig.tip().y; // drop of the tip below the root
	};
	const float soft = sag(0.0f);
	const float stiff = sag(8.0f);
	CHECK(soft > 0.4f); // hangs down
	CHECK(stiff < 0.08f); // stays close to horizontal
}

TEST_CASE("angle limit: the chain stays inside the cone around the animated direction") {
	Rig rig;
	rig.build(GroupKind::Chains, 1, 4, 0.1f, 0.0f);
	for (int i = 0; i < rig.sys.particle_count(); i++) {
		rig.sys.params(i).stiffness = 0.0f;
		rig.sys.params(i).angle_limit = 0.35f; // 20 degrees
		rig.sys.params(i).gravity_scale = 0.0f;
	}
	rig.sys.external_acceleration() = Vec3(30.0f, 0, 0); // strong push sideways
	for (int f = 0; f < 120; f++) {
		rig.set_input(at(Vec3(0, 1, 0)));
		rig.sys.advance(1.0f / 60.0f);
	}
	const Vec3 d = normalized(rig.sys.position(1) - rig.sys.position(0));
	CHECK(std::acos(clampf(dot(d, Vec3(0, -1, 0)), -1, 1)) <= 0.35f + 0.01f);
}

TEST_CASE("tether: particles never leave the animated position by more than the tether") {
	Rig rig;
	rig.build(GroupKind::Chains, 1, 4, 0.1f, 0.0f);
	for (int i = 0; i < rig.sys.particle_count(); i++) {
		rig.sys.params(i).stiffness = 0.0f;
		rig.sys.params(i).tether = 0.05f;
	}
	rig.sys.external_acceleration() = Vec3(0, 0, 40.0f);
	float worst = 0.0f;
	for (int f = 0; f < 60; f++) {
		rig.set_input(at(Vec3(0, 1, 0)));
		rig.sys.advance(1.0f / 60.0f);
		for (int p = 1; p < rig.sys.particle_count(); p++) {
			worst = std::max(worst, length(rig.sys.position(p) - rig.sys.anim_position(p)));
		}
	}
	CHECK(worst <= 0.0501f);
}

TEST_CASE("links: neighbouring chains of a ring stay within the stretch range") {
	auto widest = [](bool linked) {
		Rig rig;
		GroupSettings gs;
		gs.link_max_stretch = 0.1f;
		gs.link_compliance = 0.0f;
		rig.build(linked ? GroupKind::Ring : GroupKind::Chains, 12, 5, 0.1f, 0.17f, gs);
		for (int i = 0; i < rig.sys.particle_count(); i++) {
			rig.sys.params(i).stiffness = 0.5f;
		}
		// settle, then push chain 0 outwards hard (as a leg would): only it feels a strong wind
		float worst = 0.0f;
		for (int f = 0; f < 90; f++) {
			rig.set_input(at(Vec3(0, 1, 0)));
			rig.sys.advance(1.0f / 60.0f);
		}
		for (int i = 0; i < rig.sys.particle_count(); i++) {
			rig.sys.params(i).wind_scale = i < 6 ? 1.0f : 0.0f;
		}
		rig.sys.wind().velocity = Vec3(0, 0, 60.0f);
		for (int f = 0; f < 60; f++) {
			rig.set_input(at(Vec3(0, 1, 0)));
			rig.sys.advance(1.0f / 60.0f);
			for (int j = 1; j <= 5; j++) {
				const int a = rig.sys.chain_first_particle(0) + j;
				const int b = rig.sys.chain_first_particle(1) + j;
				const float rest = length(rig.sys.anim_position(a) - rig.sys.anim_position(b));
				worst = std::max(worst, length(rig.sys.position(a) - rig.sys.position(b)) / rest);
			}
		}
		return worst;
	};
	const float free_ratio = widest(false);
	const float linked_ratio = widest(true);
	CHECK(free_ratio > 1.5f);
	CHECK(linked_ratio < 1.25f);
}

TEST_CASE("collisions: points are pushed out of sphere, capsule, box and plane") {
	const ColliderShape shapes[] = { ColliderShape::Sphere, ColliderShape::Capsule, ColliderShape::Box, ColliderShape::Plane };
	for (ColliderShape shape : shapes) {
		Rig rig;
		rig.build(GroupKind::Chains, 1, 4, 0.1f, 0.0f);
		ColliderDesc cd;
		cd.shape = shape;
		cd.radius_a = cd.radius_b = 0.08f;
		cd.half_height = 0.1f;
		cd.half_extents = Vec3(0.08f, 0.08f, 0.08f);
		const int c = rig.sys.add_collider(cd);
		rig.sys.finalize();
		for (int i = 0; i < rig.sys.particle_count(); i++) {
			rig.sys.params(i).radius = 0.01f;
			rig.sys.params(i).stiffness = 0.0f;
		}
		// the collider sits right under the root, in the chain's way
		const Xform cx = shape == ColliderShape::Plane ? at(Vec3(0, 0.78f, 0)) : at(Vec3(0.02f, 0.8f, 0));
		float worst = 0.0f;
		for (int f = 0; f < 60; f++) {
			rig.set_input(at(Vec3(0, 1, 0)));
			rig.sys.collider_transform(c) = cx;
			rig.sys.advance(1.0f / 60.0f);
			if (f < 2) {
				continue; // the first frame snaps to the animated pose, which starts inside the shape
			}
			for (int p = 1; p < rig.sys.particle_count(); p++) {
				const Vec3 x = rig.sys.position(p);
				float depth = 0.0f;
				if (shape == ColliderShape::Sphere) {
					depth = 0.09f - length(x - cx.pos);
				} else if (shape == ColliderShape::Capsule) {
					const Vec3 a = cx * Vec3(0, -0.1f, 0), b = cx * Vec3(0, 0.1f, 0);
					depth = 0.09f - length(x - lerp(a, b, closest_t_on_segment(a, b, x)));
				} else if (shape == ColliderShape::Box) {
					const Vec3 l = x - cx.pos;
					const float q = std::max(std::fabs(l.x), std::max(std::fabs(l.y), std::fabs(l.z)));
					depth = q < 0.08f ? 0.08f - q : 0.0f;
				} else {
					depth = 0.79f - x.y;
				}
				worst = std::max(worst, depth);
			}
		}
		CAPTURE(int(shape));
		CHECK(worst < 0.002f);
	}
}

TEST_CASE("collisions: a fast capsule does not pass through a chain (swept test)") {
	Rig rig;
	GroupSettings gs;
	gs.follow_move = 1.0f;
	rig.build(GroupKind::Chains, 1, 3, 0.1f, 0.0f, gs);
	ColliderDesc cd;
	cd.shape = ColliderShape::Capsule;
	cd.radius_a = cd.radius_b = 0.03f;
	cd.half_height = 0.3f;
	const int c = rig.sys.add_collider(cd);
	rig.sys.finalize();
	for (int i = 0; i < rig.sys.particle_count(); i++) {
		rig.sys.params(i).radius = 0.005f;
		rig.sys.params(i).stiffness = 4.0f;
		rig.sys.params(i).gravity_scale = 0.0f;
	}
	rig.sys.settings().step = 1.0f / 60.0f; // coarse steps make the capsule jump 8 cm per step
	// a horizontal capsule (along X) sweeps through the chain along +Z at 5 m/s
	const Quat lying = Quat::from_axis_angle(Vec3(0, 0, 1), kPi * 0.5f);
	float z = -0.2f;
	for (int f = 0; f < 10; f++) {
		rig.set_input(at(Vec3(0, 1, 0)));
		rig.sys.collider_transform(c) = { lying, Vec3(0, 0.8f, z) };
		rig.sys.advance(1.0f / 60.0f);
		z += 5.0f / 60.0f;
	}
	// the capsule ended in front (z > 0.3): the tip must have been dragged along, not left behind it
	CHECK(rig.sys.position(2).z > 0.05f);
}

TEST_CASE("edge collision: the segment between two particles does not cut through a capsule") {
	Rig rig;
	GroupSettings gs;
	gs.edge_collision = true;
	gs.link_diagonal = false;
	rig.build(GroupKind::Sheet, 2, 3, 0.1f, 0.0f, gs);
	// two chains 0.2 m apart along X
	for (int j = 0; j <= 3; j++) {
		rig.rest_offsets[j] = Vec3(-0.1f, -0.1f * j, 0);
		rig.rest_offsets[4 + j] = Vec3(0.1f, -0.1f * j, 0);
	}
	ColliderDesc cd;
	cd.shape = ColliderShape::Capsule;
	cd.radius_a = cd.radius_b = 0.04f;
	cd.half_height = 0.3f;
	const int c = rig.sys.add_collider(cd);
	rig.sys.finalize();
	for (int i = 0; i < rig.sys.particle_count(); i++) {
		rig.sys.params(i).radius = 0.005f;
		rig.sys.params(i).stiffness = 3.0f;
	}
	// a vertical capsule pushes through the gap between the chains along -Z
	float z = 0.1f;
	float worst = 0.0f;
	for (int f = 0; f < 30; f++) {
		rig.set_input(at(Vec3(0, 1, 0)));
		rig.sys.collider_transform(c) = { Quat(), Vec3(0, 0.75f, z) }; // capsule along Y, between the chains
		rig.sys.advance(1.0f / 60.0f);
		z -= 0.01f;
		// depth of the horizontal link at row 2 into the capsule axis
		const Vec3 a = rig.sys.position(2), b = rig.sys.position(6);
		float s, t;
		const Vec3 ca(0, 0.45f, z + 0.01f), cb(0, 1.05f, z + 0.01f);
		closest_segment_segment(a, b, ca, cb, s, t);
		worst = std::max(worst, 0.045f - length(lerp(a, b, s) - lerp(ca, cb, t)));
	}
	CHECK(worst < 0.004f);
}

TEST_CASE("edge collision: a shape over a chain's fixed root does not fling the first joint") {
	// The course's cape: the root of its outer column lies on the upper arm (inside it by the particle
	// radius). The arm touches the first segment next to the root, about as deep as the root itself;
	// pushing that point out by moving the free end alone moves the end by depth / s (s the place on the
	// segment, near 0 there): 4.6 m in one step, then the stretch limit set the joint back on the far
	// side of its root: a 7 cm jump in a still pose (the idle jitter ratio 10.7, 13.6 s).
	Rig rig;
	GroupSettings gs;
	gs.edge_collision = true;
	rig.build(GroupKind::Chains, 1, 2, 0.15f, 0.0f, gs);
	rig.rest_offsets[0] = Vec3(0, 0, 0);
	rig.rest_offsets[1] = normalized(Vec3(0, -0.15f, -0.01f)) * 0.15f;
	rig.rest_offsets[2] = rig.rest_offsets[1] + Vec3(0, -0.15f, 0);
	ColliderDesc cd;
	cd.shape = ColliderShape::Capsule;
	cd.radius_a = cd.radius_b = 0.04f;
	cd.half_height = 0.2f;
	const int c = rig.sys.add_collider(cd);
	rig.sys.finalize();
	for (int i = 0; i < rig.sys.particle_count(); i++) {
		rig.sys.params(i).radius = 0.025f;
		rig.sys.params(i).stiffness = 3.0f;
		rig.sys.params(i).gravity_scale = 0.0f; // held on the pose
	}
	// a capsule along X, 5.5 cm behind the root: the root is 1.5 cm off its surface, 1 cm inside it with
	// the particle radius; the first segment leans 4 degrees toward it, nearest at s = 0.024
	const Xform shape{ Quat::from_axis_angle(Vec3(0, 0, 1), 0.5f * kPi), Vec3(0, 1, -0.055f) };
	float worst = 0.0f;
	Vec3 last;
	for (int f = 0; f < 30; f++) {
		rig.set_input(at(Vec3(0, 1, 0)));
		rig.sys.collider_transform(c) = shape;
		rig.sys.advance(f == 0 ? 0.0f : 1.0f / 60.0f);
		const Vec3 p = rig.sys.output_position(1);
		if (f > 0) {
			worst = std::max(worst, length(p - last));
		}
		last = p;
	}
	MESSAGE("largest move of the first joint in a frame: ", worst * 1000.0f, " mm");
	CHECK(worst < 0.005f);
}

TEST_CASE("frame rate: 30, 60 and 144 fps and jittered frames follow the same path") {
	std::vector<double> times;
	for (int k = 1; k <= 12; k++) {
		times.push_back(k / 6.0); // common to 30, 60 and 144 fps
	}
	auto run = [&](double fps, double jitter) {
		Rig rig;
		rig.build(GroupKind::Ring, 8, 5, 0.1f, 0.16f);
		for (int i = 0; i < rig.sys.particle_count(); i++) {
			rig.sys.params(i).stiffness = 2.0f;
			rig.sys.params(i).drag = 2.0f;
		}
		return play(rig, fps, times, jitter);
	};
	const auto r60 = run(60, 0);
	const auto r30 = run(30, 0);
	const auto r144 = run(144, 0);
	const auto rj = run(60, 0.3);
	CHECK(rms_diff(r30, r60) < 0.01f);
	CHECK(rms_diff(r144, r60) < 0.01f);
	CHECK(rms_diff(rj, r60) < 0.01f);
}

TEST_CASE("frame rate: same inputs and same steps give bit-identical results") {
	std::vector<double> times = { 0.5, 1.0, 1.5, 2.0 };
	Rig a, b;
	a.build(GroupKind::Ring, 10, 5, 0.1f, 0.16f);
	b.build(GroupKind::Ring, 10, 5, 0.1f, 0.16f);
	const auto ra = play(a, 60, times);
	const auto rb = play(b, 60, times);
	REQUIRE(ra.size() == rb.size());
	CHECK(std::memcmp(ra.data(), rb.data(), ra.size() * sizeof(Vec3)) == 0);
}

TEST_CASE("reset: a teleport snaps to the animated pose in the same frame") {
	Rig rig;
	rig.build(GroupKind::Ring, 8, 5, 0.1f, 0.16f);
	double t = 0.0;
	for (int f = 0; f < 60; f++) {
		t += 1.0 / 30.0;
		rig.set_input(path(t));
		rig.sys.advance(1.0f / 30.0f);
	}
	// jump 5 m
	Xform jumped = path(t);
	jumped.pos += Vec3(5, 0, 0);
	rig.set_input(jumped);
	rig.sys.advance(1.0f / 30.0f);
	CHECK(rig.sys.stats().teleported);
	float worst = 0.0f;
	for (int p = 0; p < rig.sys.particle_count(); p++) {
		worst = std::max(worst, length(rig.sys.output_position(p) - rig.sys.anim_position(p)));
	}
	CHECK(worst < 0.001f);
	// an explicit reset() also acts in the frame it is asked for
	for (int f = 0; f < 10; f++) {
		t += 1.0 / 30.0;
		Xform x = path(t);
		x.pos += Vec3(5, 0, 0);
		rig.set_input(x);
		rig.sys.advance(1.0f / 30.0f);
	}
	rig.sys.reset();
	Xform x = path(t);
	x.pos += Vec3(5, 0, 0);
	rig.set_input(x);
	rig.sys.advance(1.0f / 30.0f);
	worst = 0.0f;
	for (int p = 0; p < rig.sys.particle_count(); p++) {
		worst = std::max(worst, length(rig.sys.output_position(p) - rig.sys.anim_position(p)));
	}
	CHECK(worst < 0.001f);
}

TEST_CASE("inertia: follow 1 moves rigidly with the root, follow 0 lags, speed caps limit the lag") {
	auto lag = [](float follow, float max_speed) {
		Rig rig;
		GroupSettings gs;
		gs.follow_move = follow;
		gs.max_move_speed = max_speed;
		rig.build(GroupKind::Chains, 1, 5, 0.1f, 0.0f, gs);
		for (int i = 0; i < rig.sys.particle_count(); i++) {
			rig.sys.params(i).stiffness = 1.0f;
			rig.sys.params(i).drag = 0.0f;
		}
		float worst = 0.0f;
		for (int f = 0; f < 30; f++) {
			const float x = f < 2 ? 0.0f : (f - 2) * (4.0f / 60.0f); // sudden 4 m/s
			rig.set_input(at(Vec3(x, 1, 0)));
			rig.sys.advance(1.0f / 60.0f);
			const Vec3 local = rig.tip() - Vec3(x, 1, 0);
			worst = std::max(worst, std::fabs(local.x));
		}
		return worst;
	};
	CHECK(lag(1.0f, 100.0f) < 1e-4f);
	const float free_lag = lag(0.0f, 100.0f);
	const float capped = lag(0.0f, 1.0f);
	CHECK(free_lag > 0.05f);
	CHECK(capped < free_lag * 0.6f);
}

TEST_CASE("output: bone rotations point at the particles and ring bones do not flip") {
	Rig rig;
	rig.build(GroupKind::Ring, 10, 4, 0.1f, 0.16f);
	double t = 0.0;
	float worst_dir = 0.0f;
	float worst_twist = 0.0f;
	for (int f = 0; f < 90; f++) {
		t += 1.0 / 60.0;
		rig.set_input(path(t));
		rig.sys.advance(1.0f / 60.0f);
		for (int c = 0; c < rig.sys.chain_count(); c++) {
			const int p0 = rig.sys.chain_first_particle(c);
			const int b0 = rig.sys.chain_first_bone(c);
			for (int j = 0; j < 4; j++) {
				const Vec3 seg = normalized(rig.sys.output_position(p0 + j + 1) - rig.sys.output_position(p0 + j));
				const Vec3 by = rig.sys.output_rotation(b0 + j).rotate(Vec3(0, 1, 0));
				worst_dir = std::max(worst_dir, length(seg - by));
				// the twist added on top of the swing stays within the 60 degree clamp (no flip)
				const Vec3 da = normalized(rig.sys.anim_position(p0 + j + 1) - rig.sys.anim_position(p0 + j));
				const Quat qa = rig.sys.anim_rotation(b0 + j);
				const Quat swing_only = rotation_between(da, by) * qa;
				const Quat twist = rig.sys.output_rotation(b0 + j) * swing_only.inverse();
				worst_twist = std::max(worst_twist, twist.angle());
			}
		}
	}
	CHECK(worst_dir < 1e-3f);
	CHECK(worst_twist < kPi / 3.0f + 0.01f);
}

TEST_CASE("frame drop: a long frame is capped at max_substeps") {
	Rig rig;
	rig.build(GroupKind::Chains, 1, 4, 0.1f, 0.0f);
	rig.set_input(at(Vec3(0, 1, 0)));
	rig.sys.advance(0.0f);
	rig.set_input(at(Vec3(0.2f, 1, 0)));
	rig.sys.advance(0.5f);
	CHECK(rig.sys.stats().substeps == rig.sys.settings().max_substeps);
	for (int p = 0; p < rig.sys.particle_count(); p++) {
		CHECK(std::isfinite(rig.sys.position(p).x));
	}
}


TEST_CASE("shape: a slanted chain kicked off its pose settles back (no flutter)") {
	// a shape target turned with the parent's present direction acts on the child alone (a follower
	// force) and pumps energy into a chain: this one fluttered and never settled
	Rig rig;
	rig.build(GroupKind::Chains, 1, 6, 0.077f, 0.0f);
	for (int j = 0; j <= 6; j++) {
		rig.rest_offsets[j] = normalized(Vec3(0.06f, -0.93f, -0.35f)) * (0.077f * j);
	}
	for (int i = 1; i < rig.sys.particle_count(); i++) {
		const float t = float(i - 1) / 5.0f;
		ParticleParams &pp = rig.sys.params(i);
		pp.stiffness = 5.0f * (1.0f - 0.55f * t);
		pp.drag = 2.5f;
		pp.gravity_scale = 0.0f;
		pp.angle_limit = 80.0f * kPi / 180.0f;
	}
	rig.set_input(at(Vec3(0, 1.5f, 0)));
	rig.sys.advance(1.0f / 60.0f);
	for (int j = 0; j <= 6; j++) {
		rig.rest_offsets[j] = normalized(Vec3(0.0f, -0.95f, -0.25f)) * (0.077f * j);
	}
	float late = 0.0f;
	for (int f = 0; f < 150; f++) {
		rig.set_input(at(Vec3(0, 1.5f, 0)));
		rig.sys.advance(1.0f / 60.0f);
		if (f >= 120) {
			late = std::max(late, length(rig.tip() - (Vec3(0, 1.5f, 0) + rig.rest_offsets[6])));
		}
	}
	CHECK(late < 0.01f);
}

TEST_CASE("math: dihedral angle gradient matches finite differences") {
	const Vec3 x[4] = { Vec3(0.3f, 0.9f, 0.2f), Vec3(0.6f, -0.8f, 0.35f), Vec3(0.0f, 0.0f, 0.0f), Vec3(1.0f, 0.1f, -0.05f) };
	float th;
	Vec3 g[4];
	REQUIRE(dihedral_angle(x[0], x[1], x[2], x[3], th, g[0], g[1], g[2], g[3]));
	const float eps = 1e-3f;
	for (int i = 0; i < 4; i++) {
		for (int k = 0; k < 3; k++) {
			Vec3 xp[4] = { x[0], x[1], x[2], x[3] };
			Vec3 xm[4] = { x[0], x[1], x[2], x[3] };
			float *cp = &xp[i].x;
			float *cm = &xm[i].x;
			cp[k] += eps;
			cm[k] -= eps;
			float tp, tm;
			Vec3 d0, d1, d2, d3;
			dihedral_angle(xp[0], xp[1], xp[2], xp[3], tp, d0, d1, d2, d3);
			dihedral_angle(xm[0], xm[1], xm[2], xm[3], tm, d0, d1, d2, d3);
			const float fd = (tp - tm) / (2.0f * eps);
			const float an = (&g[i].x)[k];
			CHECK(std::fabs(fd - an) < 2e-2f * std::max(1.0f, std::fabs(fd)));
		}
	}
	// flat hinge: zero angle
	REQUIRE(dihedral_angle(Vec3(0.5f, 1, 0), Vec3(0.5f, -1, 0), Vec3(0, 0, 0), Vec3(1, 0, 0), th, g[0], g[1], g[2], g[3]));
	CHECK(std::fabs(th) < 1e-6f);
}

TEST_CASE("math: quaternion from an orthonormal basis") {
	for (int i = 0; i < 50; i++) {
		const Vec3 axis = normalized(Vec3(std::sin(i * 1.3f), std::cos(i * 0.7f), std::sin(i * 2.1f + 0.3f)));
		const Quat q = Quat::from_axis_angle(axis, -3.0f + i * 0.12f);
		const Quat r = quat_from_basis(q.rotate(Vec3(1, 0, 0)), q.rotate(Vec3(0, 1, 0)), q.rotate(Vec3(0, 0, 1)));
		const Vec3 v(0.3f, -0.8f, 0.5f);
		CHECK(length(q.rotate(v) - r.rotate(v)) < 1e-4f);
	}
}

TEST_CASE("cloth mesh: a swinging ring keeps its triangle edges and sits its bones on the particles") {
	System sys;
	GroupSettings gs;
	gs.kind = GroupKind::Ring;
	gs.cloth_mesh = true;
	gs.compress_compliance = 1e-4f;
	gs.tether_slack = 0.05f;
	gs.cloth_passes = 2;
	const int g = sys.add_group(gs);
	const int cols = 12, rows = 8;
	std::vector<Vec3> rest;
	for (int c = 0; c < cols; c++) {
		sys.add_chain(g, rows);
		const float th = 2.0f * kPi * c / cols;
		for (int r = 0; r < rows; r++) {
			const float rad = 0.15f + 0.02f * r;
			rest.push_back(Vec3(std::sin(th) * rad, -0.05f * r, std::cos(th) * rad));
		}
	}
	sys.finalize();
	REQUIRE(sys.particle_count() == cols * rows);
	REQUIRE(sys.bone_count() == cols * rows);
	REQUIRE(sys.cloth(g) != nullptr);
	for (int i = 0; i < sys.particle_count(); i++) {
		sys.bind_position(i) = rest[size_t(i)];
	}
	sys.set_bind_valid(true);
	const Quat down = Quat::from_axis_angle(Vec3(0, 0, 1), kPi);
	float worst = 0.0f;
	for (int f = 0; f < 240; f++) {
		const float t = f / 60.0f;
		Xform root;
		root.pos = Vec3(0.3f * std::sin(t * 6.0f), 1.0f, 0.0f);
		root.rot = Quat::from_axis_angle(Vec3(0, 1, 0), 0.8f * std::sin(t * 3.0f));
		sys.root_transform() = root;
		for (int i = 0; i < sys.particle_count(); i++) {
			sys.anim_position(i) = root * rest[size_t(i)];
		}
		for (int b = 0; b < sys.bone_count(); b++) {
			sys.anim_rotation(b) = root.rot * down;
		}
		sys.advance(1.0f / 60.0f);
		for (const Cloth::Edge &e : sys.cloth(g)->edges()) {
			worst = std::max(worst, length(sys.position(e.a) - sys.position(e.b)) / e.rest);
		}
		if (f == 0) {
			// snapped to the animation: every bone keeps its animated rotation
			for (int b = 0; b < sys.bone_count(); b++) {
				const Quat d = sys.output_rotation(b) * (root.rot * down).inverse();
				CHECK(d.angle() < 1e-3f);
			}
		}
		for (int i = 0; i < sys.particle_count(); i++) {
			CHECK(length(sys.output_position(i) - sys.position(i)) < 0.05f);
		}
	}
	CHECK(worst < 1.05f);
}
