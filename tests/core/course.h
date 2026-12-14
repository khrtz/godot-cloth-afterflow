// The measuring course on the measuring figure, shared by the core tests: the clips (clip_data.h)
// blended as bench/character.gd poses the figure, the course's motion (bench/course.gd) and the figure's
// legs and pelvis posed from them (figure_data.h). Engine independent.
#pragma once

#include "core/af_math.h"
#include "clip_data.h"
#include "figure_data.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <iterator>
#include <vector>

namespace af {
namespace coursefig {

constexpr float kPi = 3.14159265358979f;

// the legs' pose: each thigh's turn about its hip joint (from hanging straight down) and each knee's
// turn from straight
struct LegTurns {
	Quat thigh_l, thigh_r, knee_l, knee_r;
};

// The legs and pelvis of a clip (tests/core/clip_data.h) at time t (looped), in the frame of the
// figure: the pelvis turn (about the pelvis joint, 0.02 m above the hip joints) and offset, and the
// legs' turns relative to the pelvis.
struct ClipPose {
	Quat pelvis;
	Vec3 pelvis_pos;
	LegTurns legs;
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
// a change of clip is crossfaded over kClipFade (bench/course.gd CLIP_FADE): the jump's Jump_Start ->
// Jump_Loop from kJumpClipT into the air
constexpr float kClipFade = 0.15f, kJumpClipT = 0.25f;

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
	bool cut_clips = false; // the clip changes in one frame instead of crossfaded
	float walk_len = clip_length("Walk_Loop"), run_len = clip_length("Sprint_Loop");
	float walk_off = loop_offset("Walk_Loop"), run_off = loop_offset("Sprint_Loop");
	static constexpr float kRate = 1000.0f;
	explicit Course(float length, bool cut = false) : cut_clips(cut) {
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
			// Jump_Start -> Jump_Loop at kJumpClipT into the air (9.55 s): crossfaded over kClipFade, or in one
			// frame (cut_clips: the cut is tested on its own, as a teleport is)
			const float a = t - kJumpT0;
			const float k = cut_clips ? (a < kJumpClipT ? 0.0f : 1.0f) : smooth(kJumpClipT, kJumpClipT + kClipFade, a);
			if (k < 1.0f) {
				b.push_back({ "Jump_Start", 0.2f + a, air * (1.0f - k), false });
			}
			if (k > 0.0f) {
				b.push_back({ "Jump_Loop", std::max(0.0f, a - kJumpClipT), air * k, false });
			}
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

// The figure posed (figure frame, skeleton space): the pelvis, thigh and calf joints and turns, the
// limbs aligned to the library as bench/character.gd does (CourseSkirt::input).
struct FigurePose {
	Quat Rp, Rt[2], Rc[2];
	Vec3 P, J[2], K[2];
	Vec3 pel0, thigh0[2], calf0[2];

	explicit FigurePose(const ClipPose &cp) {
		using namespace figuredata;
		pel0 = v3(kJoints[0].origin);
		Quat align_t[2], align_c[2];
		for (int s = 0; s < 2; s++) {
			thigh0[s] = v3(kJoints[1 + s].origin);
			calf0[s] = v3(kJoints[3 + s].origin);
			align_t[s] = rotation_between(normalized(v3(kJoints[1 + s].dir)), normalized(v3(kJoints[1 + s].lib_dir)));
			align_c[s] = rotation_between(normalized(v3(kJoints[3 + s].dir)), normalized(v3(kJoints[3 + s].lib_dir)));
		}
		Rp = cp.pelvis;
		P = pel0 + cp.pelvis_pos * kPelvisScale;
		const Quat lt[2] = { cp.legs.thigh_l, cp.legs.thigh_r }, lk[2] = { cp.legs.knee_l, cp.legs.knee_r };
		for (int s = 0; s < 2; s++) {
			const Quat dt = normalized(Rp * lt[s]);
			const Quat dc = normalized(dt * lk[s]);
			Rt[s] = normalized(dt * align_t[s]);
			Rc[s] = normalized(dc * align_c[s]);
			J[s] = P + Rp.rotate(thigh0[s] - pel0);
			K[s] = J[s] + Rt[s].rotate(calf0[s] - thigh0[s]);
		}
	}
	// a rest point (skeleton space) carried by a bone: the thighs and calves by theirs, the rest by the pelvis
	Vec3 on_bone(const char *bone, const Vec3 &x0) const {
		using namespace figuredata;
		for (int s = 0; s < 2; s++) {
			if (std::strcmp(bone, kJoints[1 + s].name) == 0) {
				return J[s] + Rt[s].rotate(x0 - thigh0[s]);
			}
			if (std::strcmp(bone, kJoints[3 + s].name) == 0) {
				return K[s] + Rc[s].rotate(x0 - calf0[s]);
			}
		}
		return P + Rp.rotate(x0 - pel0);
	}
	Quat bone_rot(const char *bone) const {
		using namespace figuredata;
		for (int s = 0; s < 2; s++) {
			if (std::strcmp(bone, kJoints[1 + s].name) == 0) {
				return Rt[s];
			}
			if (std::strcmp(bone, kJoints[3 + s].name) == 0) {
				return Rc[s];
			}
		}
		return Rp;
	}
};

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
// the 8 above and 24 more (out/ens32.sh): shapes 0.75 and 0.25 mm thinner and thicker, each with the
// course moved by (0.5, 0), (0, 0.5), (1.5, 0), (0, 1.5), (2.5, 1), (1, 2.5) mm in x and z
inline std::vector<Perturbation> perturbations32() {
	std::vector<Perturbation> out(std::begin(kPerturbations), std::end(kPerturbations));
	const float grows[4] = { -0.75f, -0.25f, 0.25f, 0.75f };
	const float shifts[6][2] = { { 0.5f, 0.0f }, { 0.0f, 0.5f }, { 1.5f, 0.0f }, { 0.0f, 1.5f }, { 2.5f, 1.0f }, { 1.0f, 2.5f } };
	for (float g : grows) {
		for (const auto &sh : shifts) {
			out.push_back({ g * 0.001f, Vec3(sh[0] * 0.001f, 0.0f, sh[1] * 0.001f) });
		}
	}
	return out;
}

} // namespace coursefig
} // namespace af
