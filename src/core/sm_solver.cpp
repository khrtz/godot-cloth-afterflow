#include "sm_solver.h"

#include <algorithm>
#include <cmath>

namespace sm {

static constexpr float kPi = 3.14159265358979f;
static constexpr float kTau = 6.28318530717959f;

void closest_segment_segment(const Vec3 &p0, const Vec3 &p1, const Vec3 &q0, const Vec3 &q1, float &s, float &t) {
	// C. Ericson, Real-Time Collision Detection, 5.1.9.
	const Vec3 d1 = p1 - p0;
	const Vec3 d2 = q1 - q0;
	const Vec3 r = p0 - q0;
	const float a = dot(d1, d1);
	const float e = dot(d2, d2);
	const float f = dot(d2, r);
	const float eps = 1e-12f;
	if (a <= eps && e <= eps) {
		s = t = 0.0f;
		return;
	}
	if (a <= eps) {
		s = 0.0f;
		t = clampf(f / e, 0.0f, 1.0f);
		return;
	}
	const float c = dot(d1, r);
	if (e <= eps) {
		t = 0.0f;
		s = clampf(-c / a, 0.0f, 1.0f);
		return;
	}
	const float b = dot(d1, d2);
	const float denom = a * e - b * b;
	s = denom > eps ? clampf((b * f - c * e) / denom, 0.0f, 1.0f) : 0.0f;
	t = (b * s + f) / e;
	if (t < 0.0f) {
		t = 0.0f;
		s = clampf(-c / a, 0.0f, 1.0f);
	} else if (t > 1.0f) {
		t = 1.0f;
		s = clampf((b - c) / a, 0.0f, 1.0f);
	}
}

// ---------------------------------------------------------------------------------------------
// building

void System::clear() {
	*this = System();
}

int System::add_group(const GroupSettings &settings) {
	Group g;
	g.settings = settings;
	g.first_chain = int(chains_.size());
	groups_.push_back(g);
	finalized_ = false;
	return int(groups_.size()) - 1;
}

int System::add_chain(int group, int bone_count) {
	Group &g = groups_[group];
	// chains of one group must be added one after another
	if (g.chain_count > 0 && g.first_chain + g.chain_count != int(chains_.size())) {
		return -1;
	}
	if (g.chain_count == 0) {
		g.first_chain = int(chains_.size());
	}
	Chain c;
	c.group = group;
	c.first_particle = int(x_.size());
	c.count = bone_count + 1;
	c.first_bone = int(bone_chain_.size());
	c.index_in_group = g.chain_count;
	const int ci = int(chains_.size());
	chains_.push_back(c);
	g.chain_count++;
	for (int i = 0; i < c.count; i++) {
		x_.push_back(Vec3());
		params_.push_back(ParticleParams());
		w_.push_back(i == 0 ? 0.0f : 1.0f);
		particle_chain_.push_back(ci);
		particle_index_.push_back(i);
	}
	for (int i = 0; i < bone_count; i++) {
		bone_chain_.push_back(ci);
	}
	finalized_ = false;
	return ci;
}

int System::add_collider(const ColliderDesc &desc) {
	Collider c;
	c.desc = desc;
	colliders_.push_back(c);
	return int(colliders_.size()) - 1;
}

void System::finalize() {
	const size_t n = x_.size();
	v_.assign(n, Vec3());
	x_prev_.assign(n, Vec3());
	out_x_.assign(n, Vec3());
	anim_prev_.assign(n, Vec3());
	anim_cur_.resize(n);
	anim_step_.assign(n, Vec3());
	contact_push_.assign(n, 0.0f);
	contact_normal_.assign(n, Vec3());
	felt_velocity_.assign(n, Vec3());
	const size_t nb = bone_chain_.size();
	anim_rot_prev_.assign(nb, Quat());
	anim_rot_cur_.resize(nb);
	out_rot_.assign(nb, Quat());

	// links between neighbouring chains of Ring / Sheet groups, row by row (rows >= 1: the first
	// particle follows the animation on both sides)
	links_.clear();
	for (int gi = 0; gi < int(groups_.size()); gi++) {
		const Group &g = groups_[gi];
		if (g.settings.kind == GroupKind::Chains || g.chain_count < 2) {
			continue;
		}
		const bool ring = g.settings.kind == GroupKind::Ring && g.chain_count > 2;
		const int pairs = ring ? g.chain_count : g.chain_count - 1;
		for (int k = 0; k < pairs; k++) {
			const Chain &ca = chains_[g.first_chain + k];
			const Chain &cb = chains_[g.first_chain + (k + 1) % g.chain_count];
			const int rows = std::min(ca.count, cb.count);
			for (int j = 1; j < rows; j++) {
				links_.push_back({ ca.first_particle + j, cb.first_particle + j, gi, false });
			}
			if (g.settings.link_diagonal) {
				for (int j = 1; j + 1 < rows; j++) {
					links_.push_back({ ca.first_particle + j, cb.first_particle + j + 1, gi, true });
					links_.push_back({ ca.first_particle + j + 1, cb.first_particle + j, gi, true });
				}
			}
		}
	}
	for (size_t i = 0; i < n; i++) {
		w_[i] = particle_index_[i] == 0 ? 0.0f : params_[i].inv_mass;
	}
	initialized_ = false;
	reset_pending_ = true;
	accumulator_ = 0.0;
	finalized_ = true;
}

// ---------------------------------------------------------------------------------------------
// frame

void System::snap_to_animation() {
	const size_t n = x_.size();
	for (size_t i = 0; i < n; i++) {
		x_[i] = anim_cur_[i];
		x_prev_[i] = anim_cur_[i];
		v_[i] = Vec3();
		anim_prev_[i] = anim_cur_[i];
	}
	anim_rot_prev_ = anim_rot_cur_;
	for (Collider &c : colliders_) {
		c.prev = c.cur;
		c.last = c.cur;
	}
	for (Group &g : groups_) {
		g.backstop_prev = g.backstop_cur;
	}
	root_prev_ = root_cur_;
	last_step_root_ = root_cur_;
	prev_step_root_ = root_cur_;
	accumulator_ = 0.0;
	initialized_ = true;
	reset_pending_ = false;
	stats_.reset = true;
	compute_output(0.0f, settings_.step);
}

void System::advance(float dt) {
	stats_ = Stats();
	if (!finalized_ || x_.empty()) {
		return;
	}
	for (size_t i = 0; i < x_.size(); i++) {
		w_[i] = particle_index_[i] == 0 ? 0.0f : params_[i].inv_mass;
	}
	if (!initialized_ || reset_pending_) {
		snap_to_animation();
		return;
	}
	// teleport / camera cut: decided on the whole frame, acted on in this frame
	const Vec3 jump = root_cur_.pos - root_prev_.pos;
	const float turn = (root_cur_.rot * root_prev_.rot.inverse()).angle();
	const bool jumped_far = settings_.teleport_distance > 0.0f && length(jump) > settings_.teleport_distance;
	const bool turned = settings_.teleport_angle > 0.0f && turn > settings_.teleport_angle;
	if (jumped_far || turned) {
		stats_.teleported = true;
		if (settings_.teleport_mode == TeleportMode::Reset) {
			snap_to_animation();
			stats_.teleported = true;
			return;
		}
		const Xform d = root_cur_ * root_prev_.inverse();
		for (size_t i = 0; i < x_.size(); i++) {
			if (w_[i] > 0.0f) {
				x_[i] = d * x_[i];
				v_[i] = d.rot.rotate(v_[i]);
			} else {
				x_[i] = anim_cur_[i];
			}
		}
		root_prev_ = root_cur_;
		anim_prev_ = anim_cur_;
		anim_rot_prev_ = anim_rot_cur_;
		for (Collider &c : colliders_) {
			c.prev = c.cur;
			c.last = c.cur;
		}
		for (Group &g : groups_) {
			g.backstop_prev = g.backstop_cur;
		}
		last_step_root_ = root_cur_;
		compute_output(0.0f, settings_.step);
		return;
	}

	const double h = settings_.step;
	if (dt > 0.0f) {
		const double before = accumulator_; // time the solver is behind the previous frame
		accumulator_ += dt;
		int n = int(std::floor(accumulator_ / h + 1e-4)); // tolerate the rounding of a float step
		if (n > settings_.max_substeps) {
			n = settings_.max_substeps;
			accumulator_ = n * h; // drop the rest: slow motion instead of an explosion
		}
		float s_prev = 0.0f;
		for (int k = 1; k <= n; k++) {
			const double t_end = -before + k * h; // relative to the previous frame
			const float s = float(std::min(1.0, std::max(0.0, t_end / dt)));
			substep(s_prev, s, float(h));
			s_prev = s;
		}
		accumulator_ -= n * h;
		if (accumulator_ < 0.0) {
			accumulator_ = 0.0;
		}
		stats_.substeps = n;
	}
	compute_output(settings_.extrapolate ? float(accumulator_) : 0.0f, float(h));

	root_prev_ = root_cur_;
	anim_prev_ = anim_cur_;
	anim_rot_prev_ = anim_rot_cur_;
	for (Collider &c : colliders_) {
		c.prev = c.cur;
	}
	for (Group &g : groups_) {
		g.backstop_prev = g.backstop_cur;
	}
}

void System::substep(float s0, float s1, float h) {
	(void)s0;
	// the step starts where the last one ended (which may lie in the previous frame)
	const Xform c0 = last_step_root_;
	const Xform c1 = interpolate(root_prev_, root_cur_, s1);
	// inputs are interpolated in the root's frame and carried by the interpolated root, so a turning
	// character sweeps its pose along arcs, not chords
	const Xform ip = root_prev_.inverse();
	const Xform ic = root_cur_.inverse();
	const size_t n = x_.size();
	for (size_t i = 0; i < n; i++) {
		anim_step_[i] = c1 * lerp(ip * anim_prev_[i], ic * anim_cur_[i], s1);
	}
	for (Collider &c : colliders_) {
		c.step0 = c.last;
		c.step1 = c1 * interpolate(ip * c.prev, ic * c.cur, s1);
	}
	for (Group &g : groups_) {
		g.backstop_step = c1 * interpolate(ip * g.backstop_prev, ic * g.backstop_cur, s1);
	}
	apply_inertia(c0, c1, h);
	predict(h);
	const int iters = std::max(1, settings_.iterations);
	for (int it = 0; it < iters; it++) {
		solve_constraints(h);
		solve_self_collisions();
		solve_collisions(it == iters - 1);
	}
	update_velocities(h);
	for (Collider &c : colliders_) {
		c.last = c.step1;
	}
	prev_step_root_ = c0;
	last_step_root_ = c1;
	sim_time_ += h;
}

void System::apply_inertia(const Xform &c0, const Xform &c1, float h) {
	const Vec3 dp = c1.pos - c0.pos;
	const Quat dq = normalized(c1.rot * c0.rot.inverse());
	const float theta = dq.angle();
	const Vec3 axis = dq.axis();
	for (const Group &g : groups_) {
		const GroupSettings &s = g.settings;
		// the part of the root motion the particles feel (world space), capped by speed
		Vec3 felt = dp * (1.0f - clampf(s.follow_move, 0.0f, 1.0f));
		const float felt_len = length(felt);
		const float cap = s.max_move_speed * h;
		if (s.max_move_speed >= 0.0f && felt_len > cap) {
			felt = felt * (cap / felt_len);
		}
		const Vec3 carried_t = dp - felt;
		float felt_angle = theta * (1.0f - clampf(s.follow_rotate, 0.0f, 1.0f));
		if (s.max_rotate_speed >= 0.0f) {
			felt_angle = std::min(felt_angle, s.max_rotate_speed * h);
		}
		const float carried_angle = theta - felt_angle;
		const Quat rc = Quat::from_axis_angle(axis, carried_angle);
		const Vec3 felt_v = felt / h;
		const Vec3 felt_w = axis * (felt_angle / h);
		const int p_begin = chains_[g.first_chain].first_particle;
		const Chain &last = chains_[g.first_chain + g.chain_count - 1];
		const int p_end = last.first_particle + last.count;
		for (int p = p_begin; p < p_end; p++) {
			if (w_[p] <= 0.0f) {
				x_[p] = anim_step_[p];
				felt_velocity_[p] = Vec3();
				continue;
			}
			x_[p] = rc.rotate(x_[p] - c0.pos) + c0.pos + carried_t;
			v_[p] = rc.rotate(v_[p]);
			felt_velocity_[p] = felt_v + cross(felt_w, x_[p] - c1.pos);
		}
	}
}

static Vec3 wind_at(const WindState &w, const Vec3 &x, double t) {
	const float strength = length(w.velocity);
	if (strength <= 0.0f) {
		return Vec3();
	}
	if (w.turbulence <= 0.0f) {
		return w.velocity;
	}
	const float ph = float(std::fmod(t * double(w.frequency), 1000.0)) * kTau;
	const float n1 = 0.5f * std::sin(ph + 2.1f * x.x + 1.3f * x.y + 0.7f * x.z) +
			0.3f * std::sin(1.73f * ph + 1.3f - 0.9f * x.x + 2.6f * x.y + 1.9f * x.z) +
			0.2f * std::sin(2.91f * ph + 2.7f + 3.1f * x.x - 1.7f * x.y + 2.3f * x.z);
	const float n2 = 0.6f * std::sin(1.37f * ph + 0.4f + 1.7f * x.x + 2.2f * x.z) +
			0.4f * std::sin(2.23f * ph + 1.9f + 2.9f * x.y - 1.1f * x.z);
	const Vec3 dir = w.velocity / strength;
	const Vec3 side = any_perpendicular(dir);
	return w.velocity * (1.0f + w.turbulence * n1) + side * (strength * w.turbulence * 0.5f * n2);
}

void System::predict(float h) {
	const size_t n = x_.size();
	for (size_t i = 0; i < n; i++) {
		x_prev_[i] = x_[i];
		contact_push_[i] = 0.0f;
		if (w_[i] <= 0.0f) {
			continue;
		}
		const ParticleParams &pp = params_[i];
		Vec3 a = settings_.gravity * pp.gravity_scale + external_;
		if (pp.wind_scale != 0.0f) {
			a += wind_at(wind_, x_[i], sim_time_) * pp.wind_scale;
		}
		v_[i] += a * h;
		x_[i] += v_[i] * h;
	}
}

void System::solve_constraints(float h) {
	const float inv_h2 = 1.0f / (h * h);
	// a. stretch: parent to child along each chain (root to tip, Gauss-Seidel)
	for (const Chain &c : chains_) {
		const GroupSettings &gs = groups_[c.group].settings;
		const float alpha = gs.stretch_compliance * inv_h2;
		for (int j = 1; j < c.count; j++) {
			const int a = c.first_particle + j - 1;
			const int b = c.first_particle + j;
			const float rest = length(anim_step_[b] - anim_step_[a]);
			Vec3 d = x_[a] - x_[b];
			float len = length(d);
			if (len < 1e-9f) {
				continue;
			}
			Vec3 nrm = d / len;
			const float wsum = w_[a] + w_[b];
			if (wsum <= 0.0f) {
				continue;
			}
			const float C = len - rest;
			const float dl = -C / (wsum + alpha);
			x_[a] += nrm * (w_[a] * dl);
			x_[b] -= nrm * (w_[b] * dl);
			// hard upper limit
			d = x_[a] - x_[b];
			len = length(d);
			const float maxlen = rest * (1.0f + gs.max_stretch);
			if (len > maxlen && len > 1e-9f) {
				nrm = d / len;
				const float C2 = len - maxlen;
				x_[a] -= nrm * (C2 * w_[a] / wsum);
				x_[b] += nrm * (C2 * w_[b] / wsum);
			}
		}
	}
	// b. shape: back to the animated shape, relative to the parent's current direction; angle limit
	for (const Chain &c : chains_) {
		for (int j = 1; j < c.count; j++) {
			const int p = c.first_particle + j;
			const int pa = p - 1;
			const ParticleParams &pp = params_[p];
			if (w_[p] <= 0.0f || (pp.stiffness <= 0.0f && pp.angle_limit <= 0.0f)) {
				continue;
			}
			Vec3 anim_off = anim_step_[p] - anim_step_[pa];
			if (j >= 2) {
				const Vec3 da = normalized(anim_step_[pa] - anim_step_[pa - 1]);
				const Vec3 ds = normalized(x_[pa] - x_[pa - 1]);
				anim_off = rotation_between(da, ds).rotate(anim_off);
			}
			if (pp.stiffness > 0.0f) {
				const Vec3 target = x_[pa] + anim_off;
				const Vec3 d = x_[p] - target;
				const float C = length(d);
				if (C > 1e-9f) {
					const float k = (kTau * pp.stiffness) * (kTau * pp.stiffness);
					const float alpha = inv_h2 / k;
					const float dl = -C / (w_[p] + alpha);
					x_[p] += (d / C) * (w_[p] * dl);
				}
			}
			if (pp.angle_limit > 0.0f) {
				const Vec3 seg = x_[p] - x_[pa];
				const float len = length(seg);
				if (len > 1e-9f) {
					const Vec3 dir = seg / len;
					const Vec3 want = normalized(anim_off);
					const float c = clampf(dot(dir, want), -1.0f, 1.0f);
					const float ang = std::acos(c);
					if (ang > pp.angle_limit) {
						const Quat back = Quat::from_axis_angle(normalized(cross(dir, want), any_perpendicular(dir)), ang - pp.angle_limit);
						x_[p] = x_[pa] + back.rotate(dir) * len;
					}
				}
			}
		}
	}
	// c. links between neighbouring chains: a distance range [compress, stretch]
	for (const Link &l : links_) {
		const GroupSettings &gs = groups_[l.group].settings;
		const float rest = length(anim_step_[l.a] - anim_step_[l.b]);
		const Vec3 d = x_[l.a] - x_[l.b];
		const float len = length(d);
		if (len < 1e-9f) {
			continue;
		}
		const float hi = rest * (1.0f + gs.link_max_stretch);
		const float lo = rest * (1.0f - gs.link_max_compress);
		float C = 0.0f;
		if (len > hi) {
			C = len - hi;
		} else if (len < lo) {
			C = len - lo;
		} else {
			continue;
		}
		const float wsum = w_[l.a] + w_[l.b];
		if (wsum <= 0.0f) {
			continue;
		}
		const float alpha = (l.diagonal ? gs.diagonal_compliance : gs.link_compliance) * inv_h2;
		const float dl = -C / (wsum + alpha);
		const Vec3 nrm = d / len;
		x_[l.a] += nrm * (w_[l.a] * dl);
		x_[l.b] -= nrm * (w_[l.b] * dl);
	}
	// d. tether and backstop (hard)
	for (const Chain &c : chains_) {
		const Group &g = groups_[c.group];
		const Vec3 bo = g.backstop_step.pos;
		const Vec3 bu = g.backstop_step.rot.rotate(Vec3(0, 1, 0));
		for (int j = 1; j < c.count; j++) {
			const int p = c.first_particle + j;
			const ParticleParams &pp = params_[p];
			if (w_[p] <= 0.0f) {
				continue;
			}
			if (pp.tether > 0.0f) {
				const Vec3 d = x_[p] - anim_step_[p];
				const float len = length(d);
				if (len > pp.tether) {
					x_[p] = anim_step_[p] + d * (pp.tether / len);
				}
			}
			if (g.settings.backstop_enabled && pp.backstop >= 0.0f) {
				const Vec3 r = anim_step_[p] - bo;
				const Vec3 radial = r - bu * dot(r, bu);
				const float rl = length(radial);
				if (rl > 1e-6f) {
					const Vec3 out = radial / rl;
					const float depth = dot(x_[p] - anim_step_[p], out);
					if (depth < -pp.backstop) {
						x_[p] += out * (-pp.backstop - depth);
					}
				}
			}
		}
	}
}

// Penetration of a sphere of radius r at x into the collider at its step1 pose, with x_prev and the
// step0 pose used to catch a particle that went through a fast sphere or capsule. Returns the push
// length (0 = none) and the push vector.
float System::collision_push(const Vec3 &x, const Vec3 &x_prev, const Collider &col, float r, Vec3 &out_push) const {
	const ColliderDesc &d = col.desc;
	const Xform &X1 = col.step1;
	switch (d.shape) {
		case ColliderShape::Sphere:
		case ColliderShape::Capsule: {
			const float hh = d.shape == ColliderShape::Capsule ? d.half_height : 0.0f;
			const Vec3 a1 = X1 * Vec3(0, -hh, 0);
			const Vec3 b1 = X1 * Vec3(0, hh, 0);
			const float t1 = closest_t_on_segment(a1, b1, x);
			const Vec3 q1 = lerp(a1, b1, t1);
			const float rb = d.shape == ColliderShape::Capsule ? d.radius_b : d.radius_a;
			const float R1 = d.radius_a + (rb - d.radius_a) * t1 + r;
			const Vec3 dv = x - q1;
			const float dist = length(dv);
			// went through? compare with the side the particle was on at the start of the step
			const Xform &X0 = col.step0;
			const Vec3 a0 = X0 * Vec3(0, -hh, 0);
			const Vec3 b0 = X0 * Vec3(0, hh, 0);
			const float t0 = closest_t_on_segment(a0, b0, x_prev);
			const Vec3 n0 = x_prev - lerp(a0, b0, t0);
			const float R0 = d.radius_a + (rb - d.radius_a) * t0 + r;
			const float n0len = length(n0);
			if (n0len >= R0 * 0.98f && dot(dv, n0) < 0.0f) {
				// relative path from n0 to dv passes within R of the axis?
				const float tt = closest_t_on_segment(n0, dv, Vec3());
				if (length(lerp(n0, dv, tt)) < R1) {
					const Vec3 dir = n0 / n0len;
					const Vec3 target = q1 + dir * R1;
					out_push = target - x;
					return length(out_push);
				}
			}
			if (dist < R1) {
				Vec3 dir;
				if (dist > 1e-7f) {
					dir = dv / dist;
				} else {
					dir = n0len > 1e-7f ? n0 / n0len : any_perpendicular(normalized(b1 - a1));
				}
				out_push = dir * (R1 - dist);
				return R1 - dist;
			}
			return 0.0f;
		}
		case ColliderShape::Box: {
			const Xform inv = X1.inverse();
			const Vec3 p = inv * x;
			const Vec3 he = d.half_extents;
			const Vec3 q(std::fabs(p.x) - he.x, std::fabs(p.y) - he.y, std::fabs(p.z) - he.z);
			if (q.x > r || q.y > r || q.z > r) {
				return 0.0f;
			}
			const Vec3 c(clampf(p.x, -he.x, he.x), clampf(p.y, -he.y, he.y), clampf(p.z, -he.z, he.z));
			const Vec3 diff = p - c;
			const float dist = length(diff);
			Vec3 local;
			if (dist > 1e-7f) {
				if (dist >= r) {
					return 0.0f;
				}
				local = diff / dist * (r - dist);
			} else {
				// inside: leave through the nearest face
				int k = 0;
				float best = q.x;
				if (q.y > best) {
					best = q.y;
					k = 1;
				}
				if (q.z > best) {
					best = q.z;
					k = 2;
				}
				const float push = r - best; // best <= 0
				const float sx = p.x < 0.0f ? -1.0f : 1.0f;
				const float sy = p.y < 0.0f ? -1.0f : 1.0f;
				const float sz = p.z < 0.0f ? -1.0f : 1.0f;
				local = k == 0 ? Vec3(sx * push, 0, 0) : (k == 1 ? Vec3(0, sy * push, 0) : Vec3(0, 0, sz * push));
			}
			out_push = X1.rot.rotate(local);
			return length(out_push);
		}
		case ColliderShape::Plane: {
			const Vec3 nrm = X1.rot.rotate(Vec3(0, 1, 0));
			const float dist = dot(x - X1.pos, nrm);
			if (dist < r) {
				out_push = nrm * (r - dist);
				return r - dist;
			}
			return 0.0f;
		}
	}
	return 0.0f;
}

void System::collide_point(int p, const Collider &col, bool record) {
	Vec3 push;
	const float len = collision_push(x_[p], x_prev_[p], col, params_[p].radius, push);
	if (len > 0.0f) {
		x_[p] += push;
		contact_push_[p] += len;
		contact_normal_[p] = push / len;
		if (record) {
			stats_.contacts++;
		}
	}
}

void System::collide_edge(int a, int b, const Collider &col) {
	const ColliderDesc &d = col.desc;
	if (d.shape != ColliderShape::Capsule && d.shape != ColliderShape::Sphere) {
		return;
	}
	const float hh = d.shape == ColliderShape::Capsule ? d.half_height : 0.0f;
	const float rb = d.shape == ColliderShape::Capsule ? d.radius_b : d.radius_a;
	const Vec3 ca = col.step1 * Vec3(0, -hh, 0);
	const Vec3 cb = col.step1 * Vec3(0, hh, 0);
	float s, t;
	closest_segment_segment(x_[a], x_[b], ca, cb, s, t);
	if (s <= 0.0f || s >= 1.0f) {
		return; // the end points are handled as points
	}
	const Vec3 p = lerp(x_[a], x_[b], s);
	const Vec3 q = lerp(ca, cb, t);
	const float R = d.radius_a + (rb - d.radius_a) * t + params_[a].radius + (params_[b].radius - params_[a].radius) * s;
	const Vec3 dv = p - q;
	const float dist = length(dv);
	if (dist >= R || dist < 1e-7f) {
		return;
	}
	const Vec3 nrm = dv / dist;
	const float C = R - dist;
	const float wa = w_[a] * (1.0f - s);
	const float wb = w_[b] * s;
	const float denom = wa * (1.0f - s) + wb * s;
	if (denom <= 1e-9f) {
		return;
	}
	const float k = C / denom;
	x_[a] += nrm * (wa * k);
	x_[b] += nrm * (wb * k);
	contact_push_[a] += wa * k;
	contact_push_[b] += wb * k;
	contact_normal_[a] = nrm;
	contact_normal_[b] = nrm;
}

void System::solve_collisions(bool record) {
	for (size_t ci = 0; ci < colliders_.size(); ci++) {
		const Collider &col = colliders_[ci];
		if (!col.desc.enabled) {
			continue;
		}
		for (const Group &g : groups_) {
			if ((g.settings.collision_mask & col.desc.layer) == 0 || g.chain_count == 0) {
				continue;
			}
			for (int k = 0; k < g.chain_count; k++) {
				const Chain &c = chains_[g.first_chain + k];
				if (g.settings.edge_collision) {
					for (int j = 1; j < c.count; j++) {
						collide_edge(c.first_particle + j - 1, c.first_particle + j, col);
					}
				}
				for (int j = 1; j < c.count; j++) {
					collide_point(c.first_particle + j, col, record);
				}
			}
		}
		if (!links_.empty()) {
			for (const Link &l : links_) {
				const GroupSettings &gs = groups_[l.group].settings;
				if (l.diagonal || !gs.edge_collision || (gs.collision_mask & col.desc.layer) == 0) {
					continue;
				}
				collide_edge(l.a, l.b, col);
			}
		}
	}
	// the points last, so a pushed edge cannot leave a point inside
	for (size_t ci = 0; ci < colliders_.size(); ci++) {
		const Collider &col = colliders_[ci];
		if (!col.desc.enabled) {
			continue;
		}
		for (const Group &g : groups_) {
			if (!g.settings.edge_collision || (g.settings.collision_mask & col.desc.layer) == 0) {
				continue;
			}
			for (int k = 0; k < g.chain_count; k++) {
				const Chain &c = chains_[g.first_chain + k];
				for (int j = 1; j < c.count; j++) {
					collide_point(c.first_particle + j, col, false);
				}
			}
		}
	}
}

void System::solve_self_collisions() {
	// particles of groups that self-collide or share a mutual layer; neighbouring chains are skipped
	bool any = false;
	for (const Group &g : groups_) {
		any = any || g.settings.self_collision || g.settings.mutual_layer != 0;
	}
	if (!any) {
		return;
	}
	std::vector<int> &idx = scratch_cells_;
	idx.clear();
	float rmax = 0.0f;
	for (size_t i = 0; i < x_.size(); i++) {
		const GroupSettings &gs = groups_[chains_[particle_chain_[i]].group].settings;
		if (particle_index_[i] > 0 && (gs.self_collision || gs.mutual_layer != 0)) {
			idx.push_back(int(i));
			rmax = std::max(rmax, params_[i].radius);
		}
	}
	if (idx.size() < 2 || rmax <= 0.0f) {
		return;
	}
	const float cell = 2.0f * rmax;
	auto key = [cell](const Vec3 &p) {
		const int64_t ix = int64_t(std::floor(p.x / cell));
		const int64_t iy = int64_t(std::floor(p.y / cell));
		const int64_t iz = int64_t(std::floor(p.z / cell));
		return (ix * 73856093) ^ (iy * 19349663) ^ (iz * 83492791);
	};
	std::vector<std::pair<int64_t, int>> cells;
	cells.reserve(idx.size());
	for (int i : idx) {
		cells.push_back({ key(x_[i]), i });
	}
	std::sort(cells.begin(), cells.end());
	for (int i : idx) {
		const int ci = particle_chain_[i];
		const Chain &chi = chains_[ci];
		const GroupSettings &gi = groups_[chi.group].settings;
		const int64_t ix = int64_t(std::floor(x_[i].x / cell));
		const int64_t iy = int64_t(std::floor(x_[i].y / cell));
		const int64_t iz = int64_t(std::floor(x_[i].z / cell));
		for (int dx = -1; dx <= 1; dx++) {
			for (int dy = -1; dy <= 1; dy++) {
				for (int dz = -1; dz <= 1; dz++) {
					const int64_t k = ((ix + dx) * 73856093) ^ ((iy + dy) * 19349663) ^ ((iz + dz) * 83492791);
					auto it = std::lower_bound(cells.begin(), cells.end(), std::make_pair(k, -1));
					for (; it != cells.end() && it->first == k; ++it) {
						const int j = it->second;
						if (j <= i) {
							continue;
						}
						const int cj = particle_chain_[j];
						const Chain &chj = chains_[cj];
						if (ci == cj) {
							continue;
						}
						const GroupSettings &gj = groups_[chj.group].settings;
						if (chi.group == chj.group) {
							if (!gi.self_collision) {
								continue;
							}
							const int n = groups_[chi.group].chain_count;
							int gap = std::abs(chi.index_in_group - chj.index_in_group);
							if (gi.kind == GroupKind::Ring) {
								gap = std::min(gap, n - gap);
							}
							if (gap <= 1) {
								continue;
							}
						} else if ((gi.mutual_layer & gj.mutual_layer) == 0) {
							continue;
						}
						const Vec3 d = x_[i] - x_[j];
						const float len = length(d);
						const float R = params_[i].radius + params_[j].radius;
						const float wsum = w_[i] + w_[j];
						if (len >= R || len < 1e-7f || wsum <= 0.0f) {
							continue;
						}
						const Vec3 nrm = d / len;
						const float C = R - len;
						x_[i] += nrm * (C * w_[i] / wsum);
						x_[j] -= nrm * (C * w_[j] / wsum);
					}
				}
			}
		}
	}
}

void System::update_velocities(float h) {
	const float inv_h = 1.0f / h;
	for (size_t i = 0; i < x_.size(); i++) {
		if (w_[i] <= 0.0f) {
			v_[i] = Vec3();
			continue;
		}
		const ParticleParams &pp = params_[i];
		const GroupSettings &gs = groups_[chains_[particle_chain_[i]].group].settings;
		Vec3 v = (x_[i] - x_prev_[i]) * inv_h;
		v *= std::exp(-pp.drag * h);
		// friction on contact: take tangential speed away in proportion to the normal push
		if (contact_push_[i] > 0.0f && pp.friction > 0.0f) {
			const Vec3 nrm = contact_normal_[i];
			const Vec3 vn = nrm * dot(v, nrm);
			const Vec3 vt = v - vn;
			const float vtl = length(vt);
			if (vtl > 1e-7f) {
				const float dv = std::min(vtl, pp.friction * contact_push_[i] * inv_h);
				v -= vt * (dv / vtl);
			}
		}
		// speed limit relative to the felt root motion
		if (gs.max_particle_speed > 0.0f) {
			const Vec3 rel = v - felt_velocity_[i];
			const float l = length(rel);
			if (l > gs.max_particle_speed) {
				v = felt_velocity_[i] + rel * (gs.max_particle_speed / l);
			}
		}
		v_[i] = v;
	}
}

// Builds the shown pose: the last solved step carried to the frame time, pushed out of the colliders at
// their frame pose, then turned into bone rotations (swing from the animated rotation, twist to the
// cloth surface for Ring / Sheet groups, physics weight).
void System::compute_output(float extra_time, float last_h) {
	(void)last_h;
	const Xform carry = root_cur_ * last_step_root_.inverse();
	const size_t n = x_.size();
	for (size_t i = 0; i < n; i++) {
		if (w_[i] <= 0.0f) {
			out_x_[i] = anim_cur_[i];
			continue;
		}
		Vec3 p = x_[i];
		if (extra_time > 0.0f) {
			p += (v_[i] - felt_velocity_[i]) * extra_time;
		}
		out_x_[i] = carry * p;
	}
	// colliders at the frame pose
	for (Collider &c : colliders_) {
		c.step0 = c.cur;
		c.step1 = c.cur;
	}
	for (int pass = 0; pass < 2; pass++) {
		for (const Collider &col : colliders_) {
			if (!col.desc.enabled) {
				continue;
			}
			for (const Group &g : groups_) {
				if ((g.settings.collision_mask & col.desc.layer) == 0) {
					continue;
				}
				for (int k = 0; k < g.chain_count; k++) {
					const Chain &c = chains_[g.first_chain + k];
					for (int j = 1; j < c.count; j++) {
						const int p = c.first_particle + j;
						Vec3 push;
						if (collision_push(out_x_[p], out_x_[p], col, params_[p].radius, push) > 0.0f) {
							out_x_[p] += push;
						}
					}
				}
			}
		}
	}
	// bone rotations along each chain (forward kinematics from the animated root)
	for (size_t ci = 0; ci < chains_.size(); ci++) {
		const Chain &c = chains_[ci];
		const Group &g = groups_[c.group];
		const GroupSettings &gs = g.settings;
		const bool surface = gs.kind != GroupKind::Chains && g.chain_count >= 2 && gs.twist_to_surface > 0.0f;
		int left = -1, right = -1;
		if (surface) {
			const int k = c.index_in_group;
			const int nch = g.chain_count;
			if (gs.kind == GroupKind::Ring && nch > 2) {
				left = g.first_chain + (k + nch - 1) % nch;
				right = g.first_chain + (k + 1) % nch;
			} else {
				left = g.first_chain + std::max(0, k - 1);
				right = g.first_chain + std::min(nch - 1, k + 1);
			}
		}
		Vec3 head = anim_cur_[c.first_particle];
		for (int j = 0; j + 1 < c.count; j++) {
			const int bone = c.first_bone + j;
			const int p0 = c.first_particle + j;
			const int p1 = p0 + 1;
			const Quat qa = anim_rot_cur_[bone];
			const Vec3 da = anim_cur_[p1] - anim_cur_[p0];
			const Vec3 target = out_x_[p1] - head;
			const Vec3 dan = normalized(da);
			const Vec3 tn = normalized(target, dan);
			const Quat swing = rotation_between(dan, tn);
			Quat q = swing * qa;
			if (surface && left != right) {
				const Chain &cl = chains_[left];
				const Chain &cr = chains_[right];
				if (j + 1 < cl.count && j + 1 < cr.count) {
					const int pl = cl.first_particle + j + 1;
					const int pr = cr.first_particle + j + 1;
					Vec3 ta = swing.rotate(anim_cur_[pr] - anim_cur_[pl]);
					Vec3 ts = out_x_[pr] - out_x_[pl];
					ta = ta - tn * dot(ta, tn);
					ts = ts - tn * dot(ts, tn);
					if (length_sq(ta) > 1e-12f && length_sq(ts) > 1e-12f) {
						// at most 60 degrees: neighbours that crossed over must not turn the bone inside out
						const float ang = clampf(std::atan2(dot(cross(ta, ts), tn), dot(ta, ts)), -kPi / 3.0f, kPi / 3.0f);
						q = Quat::from_axis_angle(tn, ang * gs.twist_to_surface) * q;
					}
				}
			}
			const float wgt = clampf(params_[p1].weight * gs.influence, 0.0f, 1.0f);
			const Quat qf = normalized(slerp(qa, q, wgt));
			out_rot_[bone] = qf;
			head = head + (qf * qa.inverse()).rotate(da);
			out_x_[p1] = head;
		}
	}
}

} // namespace sm
