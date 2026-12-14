#include "af_solver.h"

#include <algorithm>
#include <array>
#include <cmath>

#ifdef AF_PROFILE
#include <chrono>
#include <cstdio>
namespace af {
double g_prof[8];
long long g_count[8];
struct ProfScope {
	int k;
	std::chrono::steady_clock::time_point t0;
	explicit ProfScope(int kk) : k(kk), t0(std::chrono::steady_clock::now()) {}
	~ProfScope() { g_prof[k] += std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t0).count(); }
};
} // namespace af
#define AF_PROF(k) ProfScope prof_##k(k)
#define AF_COUNT(k) g_count[k]++
#else
#define AF_PROF(k)
#define AF_COUNT(k)
#endif

namespace af {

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

int System::add_chain(int group, int bone_count, int subdivisions) {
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
	c.sub = std::max(1, subdivisions);
	const bool mesh = g.settings.cloth_mesh && g.settings.kind != GroupKind::Chains;
	if (mesh) {
		c.sub = 1;
	}
	c.count = mesh ? std::max(2, bone_count) : bone_count * c.sub + 1;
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
	bind_.assign(n, Vec3());
	bind_valid_ = false;
	anim_prev_l_.assign(n, Vec3());
	shape_scale_.assign(n, 1.0f);
	anim_cur_l_.assign(n, Vec3());
	contact_push_.assign(n, 0.0f);
	point_contact_.assign(n, 0);
	contact_normal_.assign(n, Vec3());
	felt_velocity_.assign(n, Vec3());
	seg_rest_.assign(n, 0.0f);
	cos_limit_.assign(n, 2.0f);
	damp_.assign(n, 1.0f);
	shape_k_.assign(n, 0.0f);
	const size_t nb = bone_chain_.size();
	anim_rot_prev_.assign(nb, Quat());
	anim_rot_cur_.resize(nb);
	out_rot_.assign(nb, Quat());

	// links between neighbouring chains of Ring / Sheet groups, row by row (rows >= 1: the first
	// particle follows the animation on both sides)
	links_.clear();
	for (int gi = 0; gi < int(groups_.size()); gi++) {
		Group &g = groups_[gi];
		g.first_link = int(links_.size());
		g.link_count = 0;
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
				for (int j = 0; j + 1 < rows; j++) {
					links_.push_back({ ca.first_particle + j, cb.first_particle + j + 1, gi, true });
					links_.push_back({ ca.first_particle + j + 1, cb.first_particle + j, gi, true });
				}
			}
		}
		g.link_count = int(links_.size()) - g.first_link;
	}
	// triangles of the lattice (two per cell: A B C and B D C, A = chain k row j, B = chain k+1 row j,
	// C and D the next row), then a hinge on every edge two triangles share
	hinges_.clear();
	for (int gi = 0; gi < int(groups_.size()); gi++) {
		const Group &g = groups_[gi];
		if (g.settings.kind == GroupKind::Chains || g.chain_count < 2 || g.settings.cloth_mesh) {
			continue;
		}
		const bool ring = g.settings.kind == GroupKind::Ring && g.chain_count > 2;
		const int pairs = ring ? g.chain_count : g.chain_count - 1;
		std::vector<std::array<int, 3>> tris;
		for (int k = 0; k < pairs; k++) {
			const Chain &ca = chains_[g.first_chain + k];
			const Chain &cb = chains_[g.first_chain + (k + 1) % g.chain_count];
			const int rows = std::min(ca.count, cb.count);
			for (int j = 0; j + 1 < rows; j++) {
				const int A = ca.first_particle + j, B = cb.first_particle + j;
				const int C = ca.first_particle + j + 1, D = cb.first_particle + j + 1;
				tris.push_back({ A, B, C });
				tris.push_back({ B, D, C });
			}
		}
		std::vector<std::array<int, 4>> edges; // lo, hi, triangle, opposite vertex
		for (int t = 0; t < int(tris.size()); t++) {
			for (int e = 0; e < 3; e++) {
				const int u = tris[t][e], v = tris[t][(e + 1) % 3], o = tris[t][(e + 2) % 3];
				edges.push_back({ std::min(u, v), std::max(u, v), t, o });
			}
		}
		std::sort(edges.begin(), edges.end());
		for (size_t e = 0; e + 1 < edges.size(); e++) {
			if (edges[e][0] != edges[e + 1][0] || edges[e][1] != edges[e + 1][1]) {
				continue;
			}
			Hinge hg;
			hg.e0 = edges[e][0];
			hg.e1 = edges[e][1];
			hg.w1 = edges[e][3];
			hg.w2 = edges[e + 1][3];
			hg.group = gi;
			hinges_.push_back(hg);
			e++;
		}
	}
	// cloth meshes
	cloths_.clear();
	for (Group &g : groups_) {
		g.cloth = -1;
		if (!g.settings.cloth_mesh || g.settings.kind == GroupKind::Chains || g.chain_count < 2) {
			continue;
		}
		std::vector<int> first;
		int rows = 1 << 30;
		for (int k = 0; k < g.chain_count; k++) {
			first.push_back(chains_[g.first_chain + k].first_particle);
			rows = std::min(rows, chains_[g.first_chain + k].count);
		}
		Cloth cl;
		cl.build(first, rows, g.settings.kind == GroupKind::Ring);
		g.cloth = int(cloths_.size());
		cloths_.push_back(cl);
	}
	chain_lo_.assign(chains_.size(), Vec3());
	chain_edge_pushed_.assign(chains_.size(), 0);
	link_lo_.assign(links_.size(), Vec3());
	link_hi_.assign(links_.size(), Vec3());
	chain_hi_.assign(chains_.size(), Vec3());
	for (size_t i = 0; i < n; i++) {
		w_[i] = particle_index_[i] == 0 ? 0.0f : params_[i].inv_mass;
	}
	link_rest_.assign(links_.size(), 0.0f);
	pinch_col_.assign(n, -1);
	pinch_col2_.assign(n, -1);
	// the step rates of the groups (a cloth mesh may take more, shorter steps than the chains)
	group_on_.assign(groups_.size(), 1);
	tracks_.clear();
	for (const Group &g : groups_) {
		const int rate = std::max(1, g.settings.substeps);
		if (std::none_of(tracks_.begin(), tracks_.end(), [rate](const Track &t) { return t.rate == rate; })) {
			Track t;
			t.rate = rate;
			tracks_.push_back(t);
		}
	}
	std::sort(tracks_.begin(), tracks_.end(), [](const Track &a, const Track &b) { return a.rate < b.rate; });
	for (Track &t : tracks_) {
		save_track(t);
	}
	side_mem_.assign(cloths_.empty() ? 0 : n * colliders_.size(), Vec3());
	side_frame_.assign(side_mem_.size(), -100);
	contacts_.clear();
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
	for (Track &tr : tracks_) {
		save_track(tr);
	}
	if (!bind_valid_) {
		for (Cloth &cl : cloths_) {
			cl.set_rest(anim_cur_);
		}
	}
	contacts_.clear();
	initialized_ = true;
	reset_pending_ = false;
	stats_.reset = true;
	compute_output(0.0f, settings_.step);
}

void System::fill_between(std::vector<Vec3> &pos) const {
	if (pos.size() != x_.size()) {
		return;
	}
	for (const Chain &c : chains_) {
		if (c.sub <= 1) {
			continue;
		}
		for (int j = 0; j + c.sub < c.count; j += c.sub) {
			const Vec3 a = pos[c.first_particle + j];
			const Vec3 b = pos[c.first_particle + j + c.sub];
			for (int s = 1; s < c.sub; s++) {
				pos[c.first_particle + j + s] = lerp(a, b, float(s) / float(c.sub));
			}
		}
	}
}

void System::set_bind_valid(bool p_valid) {
	bind_valid_ = p_valid;
	fill_between(bind_);
	if (bind_valid_) {
		for (Cloth &cl : cloths_) {
			cl.set_rest(bind_);
		}
	}
}

void System::save_track(Track &t) const {
	t.steps = step_count_;
	t.time = sim_time_;
	t.last_root = last_step_root_;
	t.collider_last.resize(colliders_.size());
	for (size_t i = 0; i < colliders_.size(); i++) {
		t.collider_last[i] = colliders_[i].last;
	}
}

void System::load_track(const Track &t) {
	step_count_ = t.steps;
	sim_time_ = t.time;
	last_step_root_ = t.last_root;
	for (size_t i = 0; i < colliders_.size() && i < t.collider_last.size(); i++) {
		colliders_[i].last = t.collider_last[i];
	}
}

void System::advance(float dt) {
	stats_ = Stats();
	if (!finalized_ || x_.empty()) {
		return;
	}
	fill_between(anim_cur_);
	margin_ = 0.0f;
	for (size_t i = 0; i < x_.size(); i++) {
		w_[i] = particle_index_[i] == 0 ? 0.0f : params_[i].inv_mass;
		margin_ = std::max(margin_, params_[i].radius);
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
		// what the next frame's contacts start from, carried along: the sides the cloth was seen on and
		// the axes the cloths hang round
		for (Vec3 &side : side_mem_) {
			side = d.rot.rotate(side);
		}
		for (Group &g : groups_) {
			g.axis_o = d * g.axis_o;
			g.axis_u = d.rot.rotate(g.axis_u);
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
		for (Track &tr : tracks_) {
			save_track(tr);
		}
		compute_output(0.0f, settings_.step);
		return;
	}

	const double h = settings_.step;
	// per-frame caches: rest lengths (bones do not stretch within a frame), damping, limits
	for (size_t i = 0; i < x_.size(); i++) {
		const ParticleParams &pp = params_[i];
		seg_rest_[i] = particle_index_[i] == 0 ? 0.0f : length(anim_cur_[i] - anim_cur_[i - 1]);
		cos_limit_[i] = pp.angle_limit > 0.0f ? std::cos(pp.angle_limit) : 2.0f;
		damp_[i] = std::exp(-pp.drag * float(h) / float(std::max(1, groups_[chains_[particle_chain_[i]].group].settings.substeps)));
		shape_k_[i] = (kTau * pp.stiffness) * (kTau * pp.stiffness);
	}
	for (size_t i = 0; i < links_.size(); i++) {
		link_rest_[i] = bind_valid_ ? length(bind_[links_[i].a] - bind_[links_[i].b])
								   : length(anim_cur_[links_[i].a] - anim_cur_[links_[i].b]);
	}
	if (dt > 0.0f) {
		const double before = accumulator_; // time the solver is behind the previous frame
		accumulator_ += dt;
		int n = int(std::floor(accumulator_ / h + 1e-4)); // tolerate the rounding of a float step
		if (n > settings_.max_substeps) {
			n = settings_.max_substeps;
			accumulator_ = n * h; // drop the rest: slow motion instead of an explosion
		}
		const Xform ip = root_prev_.inverse();
		const Xform ic = root_cur_.inverse();
		for (size_t i = 0; i < x_.size(); i++) {
			anim_prev_l_[i] = ip * anim_prev_[i];
			anim_cur_l_[i] = ic * anim_cur_[i];
		}
		for (Collider &c : colliders_) {
			c.prev_l = ip * c.prev;
			c.cur_l = ic * c.cur;
		}
		build_cloth_contacts(dt);
		if (tracks_.empty() || (tracks_.size() == 1 && tracks_[0].rate == 1)) {
			float s_prev = 0.0f;
			for (int k = 1; k <= n; k++) {
				const double t_end = -before + k * h; // relative to the previous frame
				const float s = float(std::min(1.0, std::max(0.0, t_end / dt)));
				substep(s_prev, s, float(h));
				s_prev = s;
			}
		} else {
			// groups stepped at different rates: each step, the groups of each rate in turn take
			// `rate` steps of h / rate, the others held where they are
			for (int k = 1; k <= n; k++) {
				for (Track &tr : tracks_) {
					load_track(tr);
					for (size_t gi = 0; gi < groups_.size(); gi++) {
						group_on_[gi] = std::max(1, groups_[gi].settings.substeps) == tr.rate ? 1 : 0;
					}
					for (int j = 1; j <= tr.rate; j++) {
						const double t_end = -before + (k - 1) * h + j * h / tr.rate;
						const float s = float(std::min(1.0, std::max(0.0, t_end / dt)));
						substep(0.0f, s, float(h / tr.rate));
					}
					save_track(tr);
				}
			}
			std::fill(group_on_.begin(), group_on_.end(), uint8_t(1));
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
	AF_PROF(4);
	// inputs are interpolated in the root's frame and carried by the interpolated root, so a turning
	// character sweeps its pose along arcs, not chords
	const Xform ip = root_prev_.inverse();
	const Xform ic = root_cur_.inverse();
	const size_t n = x_.size();
	for (size_t i = 0; i < n; i++) {
		anim_step_[i] = c1 * lerp(anim_prev_l_[i], anim_cur_l_[i], s1);
	}
	for (Collider &c : colliders_) {
		c.step0 = c.last;
		c.step1 = c1 * interpolate(c.prev_l, c.cur_l, s1);
		prepare_collider(c);
	}

	for (Group &g : groups_) {
		g.backstop_step = c1 * interpolate(ip * g.backstop_prev, ic * g.backstop_cur, s1);
		g.axis_o = g.backstop_step.pos;
		g.axis_u = g.backstop_step.rot.rotate(Vec3(0, 1, 0));
		if (g.settings.kind == GroupKind::Ring && g.chain_count >= 3) {
			Vec3 o, u;
			for (int k = 0; k < g.chain_count; k++) {
				const Chain &c = chains_[g.first_chain + k];
				o += anim_step_[c.first_particle];
				if (c.count >= 2 && g.cloth < 0) {
					u += anim_step_[c.first_particle + 1] - anim_step_[c.first_particle];
				}
			}
			g.axis_o = o / float(g.chain_count);
			if (g.cloth >= 0) {
				// a cloth mesh: the normal of its fixed top ring (the waistband turns with the pelvis
				// only; the columns below follow the legs, and a front pulled up by a raised thigh
				// tipped their mean toward it, so the body's push sent the back through the crotch)
				for (int k = 0; k < g.chain_count; k++) {
					const Vec3 &a = anim_step_[chains_[g.first_chain + k].first_particle];
					const Vec3 &b = anim_step_[chains_[g.first_chain + (k + 1) % g.chain_count].first_particle];
					u += cross(a - g.axis_o, b - g.axis_o);
				}
				u = normalized(u, g.axis_u);
				if (dot(u, g.axis_u) > 0.0f) {
					u = -u; // down the skirt, as the columns point
				}
				g.axis_u = u;
				hang_reference(g);
			} else {
				g.axis_u = normalized(u, g.axis_u);
			}
		}
	}
	{
		AF_PROF(0);
		apply_inertia(c0, c1, h);
		predict(h);
		carry_pinched();
	}
	// soft constraints, then the hard ones with the collisions on both sides, so the step ends with
	// every particle outside the shapes on the cloth's side: collide -> stretch -> links -> collide.
	// Cloth meshes solve their own constraints and their contacts together (solve_cloth_group)
	const int iters = std::max(1, settings_.iterations);
	for (Cloth &cl : cloths_) {
		cl.begin_step();
	}
	for (ClothContact &c : contacts_) {
		c.lambda = 0.0f;
	}
	begin_push_cap(h);
	for (int it = 0; it < iters; it++) {
		{
			AF_PROF(1);
			solve_soft(h);
		}
		solve_self_collisions();
		{
			AF_PROF(2);
			collide_capped(false);
		}
		{
			AF_PROF(6);
			solve_stretch();
			solve_tether_backstop(false);
			solve_links(h);
		}
		{
			AF_PROF(2);
			collide_capped(it == iters - 1);
		}
		for (int gi = 0; gi < int(groups_.size()); gi++) {
			if (groups_[size_t(gi)].cloth >= 0 && group_on_[size_t(gi)]) {
				AF_PROF(6);
				solve_cloth_group(gi, h, it == iters - 1);
			}
		}
		collide_layers();
	}
	AF_PROF(3);
	update_velocities(h);
	for (Collider &c : colliders_) {
		c.last = c.step1;
	}
	prev_step_root_ = c0;
	last_step_root_ = c1;
	sim_time_ += h;
	step_count_++;
}

// The animated lattice of a cloth ring turned to hang from its waistband (hang_reference): each
// column about its root by the turn that takes the ring's axis (down the skirt) to the gravity's
// direction; the waistband row stays where it is animated.
void System::hang_reference(const Group &g) {
	const float k = clampf(g.settings.hang_reference, 0.0f, 1.0f);
	const float gl = length(settings_.gravity);
	if (k <= 0.0f || gl < 1e-6f) {
		return;
	}
	const Quat q = slerp(Quat(), rotation_between(g.axis_u, settings_.gravity / gl), k);
	for (int c = 0; c < g.chain_count; c++) {
		const Chain &ch = chains_[g.first_chain + c];
		const Vec3 root = anim_step_[ch.first_particle];
		for (int j = 1; j < ch.count; j++) {
			Vec3 &a = anim_step_[ch.first_particle + j];
			a = root + q.rotate(a - root);
		}
	}
}

void System::apply_inertia(const Xform &c0, const Xform &c1, float h) {
	const Vec3 dp = c1.pos - c0.pos;
	const Quat dq = normalized(c1.rot * c0.rot.inverse());
	const float theta = dq.angle();
	const Vec3 axis = dq.axis();
	for (int gi = 0; gi < int(groups_.size()); gi++) {
		const Group &g = groups_[size_t(gi)];
		if (!group_on_[size_t(gi)]) {
			continue;
		}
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
			if (w_[p] <= 0.0f && pinch_col_[p] < 0) {
				x_[p] = anim_step_[p];
				felt_velocity_[p] = Vec3();
				continue;
			}
			if (pinch_col_[p] >= 0) {
				felt_velocity_[p] = Vec3(); // carried by its shapes (carry_pinched), the root's motion with them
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
		if (!particle_on(i)) {
			continue;
		}
		x_prev_[i] = x_[i];
		contact_push_[i] = 0.0f;
		point_contact_[i] = 0;
		if (w_[i] <= 0.0f) {
			continue;
		}
		const ParticleParams &pp = params_[i];
		Vec3 g = settings_.gravity * pp.gravity_scale;
		const float falloff = groups_[chains_[particle_chain_[i]].group].settings.gravity_falloff;
		shape_scale_[i] = 1.0f;
		if (falloff > 0.0f && particle_index_[i] > 0) {
			const Vec3 seg = anim_step_[i] - anim_step_[i - 1];
			const float gl = length(settings_.gravity);
			const float sl = length(seg);
			if (gl > 1e-6f && sl > 1e-6f) {
				const Vec3 dir = seg / sl;
				const float down = std::max(0.0f, dot(dir, settings_.gravity / gl));
				g -= (g - dir * dot(g, dir)) * (falloff * down * down);
				shape_scale_[i] = 1.0f - falloff * (1.0f - down * down);
			}
		}
		Vec3 a = g + external_;
		if (pp.wind_scale != 0.0f) {
			a += wind_at(wind_, x_[i], sim_time_) * pp.wind_scale;
		}
		v_[i] += a * h;
		x_[i] += v_[i] * h;
	}
}

static constexpr float kLiftedLimit = 2.0944f; // 120 degrees

// Chain segments, root to tip (Gauss-Seidel): the length (stretch_compliance, near rigid) and a hard
// upper limit.
void System::solve_stretch() {
	for (const Chain &c : chains_) {
		const GroupSettings &gs = groups_[c.group].settings;
		if (groups_[c.group].cloth >= 0 || !group_on_[size_t(c.group)]) {
			continue;
		}
		const float hg = settings_.step / float(std::max(1, gs.substeps));
		const float alpha = gs.stretch_compliance / (hg * hg);
		float from_root = 0.0f;
		for (int j = 1; j < c.count; j++) {
			const int a = c.first_particle + j - 1;
			const int b = c.first_particle + j;
			const float rest = seg_rest_[b];
			const bool loose = from_root < gs.top_length && gs.top_max_stretch > gs.max_stretch;
			from_root += rest;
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
			if (loose) {
				// the band under the waist: free between its rest length and top_max_stretch, so a
				// thigh lifted against the waist can take the cloth with it instead of through it
				const float hi = rest * (1.0f + gs.top_max_stretch);
				const float C = len > hi ? len - hi : (len < rest ? len - rest : 0.0f);
				if (C != 0.0f) {
					const float dl = -C / (wsum + (C < 0.0f ? alpha : 0.0f));
					x_[a] += nrm * (w_[a] * dl);
					x_[b] -= nrm * (w_[b] * dl);
				}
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
}

void System::solve_soft(float h) {
	const float inv_h2 = 1.0f / (h * h);
	// shape: each segment springs back to its animated offset (parent to child, world space), pulling
	// on both ends so the spring is conservative. A target turned with the parent's present direction
	// instead pushes the child without a reaction (a follower force) and makes a chain flutter.
	for (const Chain &c : chains_) {
		if (!group_on_[size_t(c.group)]) {
			continue;
		}
		for (int j = 1; j < c.count; j++) {
			const int p = c.first_particle + j;
			const int pa = p - 1;
			const ParticleParams &pp = params_[p];
			if (w_[p] <= 0.0f || (pp.stiffness <= 0.0f && pp.angle_limit <= 0.0f)) {
				continue;
			}
			const Vec3 anim_off = anim_step_[p] - anim_step_[pa];
			if (pp.stiffness > 0.0f) {
				const Vec3 d = x_[p] - x_[pa] - anim_off;
				const float C = length(d);
				if (C > 1e-9f) {
					const float alpha = inv_h2 / (shape_k_[p] * std::max(shape_scale_[p], 1e-3f));
					const float dl = -C / (w_[p] + w_[pa] + alpha);
					const Vec3 n = d / C;
					x_[p] += n * (w_[p] * dl);
					x_[pa] -= n * (w_[pa] * dl);
				}
			}
			if (pp.angle_limit > 0.0f) {
				const Vec3 seg = x_[p] - x_[pa];
				const float len = length(seg);
				if (len > 1e-9f) {
					const Vec3 dir = seg / len;
					const Vec3 want = normalized(anim_off);
					const float c = clampf(dot(dir, want), -1.0f, 1.0f);
					// a segment the pose lifts (gravity_falloff) may hang further from it
					const float lifted = 1.0f - shape_scale_[p];
					// (to 120 degrees at most: hair of a lowered head may fall forward, not flip over
					// its root into a spike)
					const float limit = lifted > 1e-3f ? std::max(pp.angle_limit, std::min(kLiftedLimit, pp.angle_limit + lifted * 0.5f * kPi)) : pp.angle_limit;
					const float cos_limit = lifted > 1e-3f ? std::cos(limit) : cos_limit_[p];
					if (c < cos_limit) {
						const float ang = std::acos(c);
						const Quat back = Quat::from_axis_angle(normalized(cross(dir, want), any_perpendicular(dir)), ang - limit);
						x_[p] = x_[pa] + back.rotate(dir) * len;
					}
				}
			}
		}
	}
	solve_bending(h);
}

static constexpr int kLinkPasses = 4;

// Bending of the cloth surface: on every inner edge of the chain lattice the signed angle between its
// two triangles returns to the angle it has in the animated pose (XPBD, bend_compliance).
void System::solve_bending(float h) {
	const float inv_h2 = 1.0f / (h * h);
	for (const Hinge &hg : hinges_) {
		const GroupSettings &gs = groups_[hg.group].settings;
		if (gs.bend_compliance < 0.0f) {
			continue;
		}
		float th0, th;
		Vec3 g1, g2, g3, g4;
		if (!dihedral_angle(anim_step_[hg.w1], anim_step_[hg.w2], anim_step_[hg.e0], anim_step_[hg.e1], th0, g1, g2, g3, g4)) {
			continue;
		}
		if (!dihedral_angle(x_[hg.w1], x_[hg.w2], x_[hg.e0], x_[hg.e1], th, g1, g2, g3, g4)) {
			continue;
		}
		float C = th - th0;
		if (C > kPi) {
			C -= kTau;
		} else if (C < -kPi) {
			C += kTau;
		}
		const float wsum = w_[hg.w1] * length_sq(g1) + w_[hg.w2] * length_sq(g2) + w_[hg.e0] * length_sq(g3) +
				w_[hg.e1] * length_sq(g4);
		const float denom = wsum + gs.bend_compliance * inv_h2;
		if (denom <= 1e-12f) {
			continue;
		}
		const float dl = -C / denom;
		x_[hg.w1] += g1 * (w_[hg.w1] * dl);
		x_[hg.w2] += g2 * (w_[hg.w2] * dl);
		x_[hg.e0] += g3 * (w_[hg.e0] * dl);
		x_[hg.e1] += g4 * (w_[hg.e1] * dl);
	}
}

// The side of a round shape the cloth belongs on (unit, square to a capsule's axis; zero = none): the
// side of the chain's root, which the cloth hangs from (a thigh inside a skirt is wrapped on its outer
// side, a thigh lifted through the front on its top), or, where the animated pose is outside the shape
// on that same side, the animated point's own direction from the shape (it moves smoothly with the
// pose, so a small change in the input does not make the cloth slide round the other way).
Vec3 System::cloth_side(int gi, const Vec3 &root, const Vec3 &anim, const Vec3 &cur, const Collider &col, bool roots_only) const {
	if (col.desc.cloth_side == ClothSide::Nearest && !roots_only) {
		return Vec3();
	}
	// square to a capsule's axis beside its side; round the end caps it is a sphere
	const bool capsule = col.desc.shape == ColliderShape::Capsule;
	const Vec3 axis = capsule ? normalized(col.b1 - col.a1, Vec3(0, 1, 0)) : Vec3();
	const float tc = closest_t_on_segment(col.a1, col.b1, cur);
	const bool beside = capsule && tc > 0.0f && tc < 1.0f;
	auto square = [&](const Vec3 &v) { return beside ? v - axis * dot(v, axis) : v; };
	const Vec3 qc = lerp(col.a1, col.b1, tc);
	const Group &g = groups_[gi];
	Vec3 side;
	if (roots_only) {
		side = square(root - qc);
		const float ta = closest_t_on_segment(col.a1, col.b1, anim);
		const Vec3 qa = lerp(col.a1, col.b1, ta);
		const float ra = col.desc.radius_a + (col.rb - col.desc.radius_a) * ta;
		const Vec3 aside = square(anim - qa);
		if (length_sq(anim - qa) >= ra * ra && dot(aside, side) > 0.0f) {
			side = aside;
		}
	} else if (col.desc.cloth_side == ClothSide::Radial) {
		const Vec3 r = cur - g.axis_o;
		side = square(r - g.axis_u * dot(r, g.axis_u));
	} else {
		// a limb that hangs along the cloth (a leg in a walk) pushes it out from the cloth's axis, the
		// same way for neighbouring chains; a limb lifted across it (a thigh raised into the skirt)
		// toward the roots, over its top. Blended by the limb's slant, so nothing switches.
		Vec3 r = cur - g.axis_o;
		const Vec3 radial = square(r - g.axis_u * dot(r, g.axis_u));
		Vec3 rooted = square(root - qc);
		const float ta = closest_t_on_segment(col.a1, col.b1, anim);
		const Vec3 qa = lerp(col.a1, col.b1, ta);
		const float ra = col.desc.radius_a + (col.rb - col.desc.radius_a) * ta;
		const Vec3 aside = square(anim - qa);
		if (length_sq(anim - qa) >= ra * ra && dot(aside, rooted) > 0.0f) {
			rooted = aside;
		}
		const float along = capsule ? std::fabs(dot(axis, g.axis_u)) : 1.0f;
		const float k = clampf((along - 0.5f) / 0.37f, 0.0f, 1.0f); // 60 degrees -> 30 degrees from the cloth's axis
		const float kk = k * k * (3.0f - 2.0f * k);
		side = normalized(radial, Vec3()) * kk + normalized(rooted, Vec3()) * (1.0f - kk);
	}
	if (length_sq(side) < 1e-10f) {
		const Vec3 r = cur - g.axis_o;
		side = square(r - g.axis_u * dot(r, g.axis_u));
	}
	return length_sq(side) < 1e-10f ? Vec3() : normalized(side);
}

// One-sided point collision with a round shape: the particle ends outside on the given side, however
// deep it was (up to the far side of the shape plus kSidedReach).
void System::collide_point_sided(int p, const Collider &col, const Vec3 &side, bool record) {
	constexpr float kSidedReach = 0.12f;
	AF_COUNT(0);
	const Vec3 &x = x_[p];
	if (col.bounded && (x.x < col.lo.x || x.y < col.lo.y || x.z < col.lo.z || x.x > col.hi.x || x.y > col.hi.y || x.z > col.hi.z)) {
		return;
	}
	stats_.point_tests++;
	const float t = closest_t_on_segment(col.a1, col.b1, x);
	const Vec3 q = lerp(col.a1, col.b1, t);
	const float R = col.desc.radius_a + (col.rb - col.desc.radius_a) * t + params_[p].radius;
	const Vec3 d = x - q;
	const float along = dot(d, side);
	if (along < -(R + kSidedReach)) {
		return;
	}
	const float side2 = std::max(0.0f, length_sq(d) - along * along);
	if (side2 >= R * R) {
		return;
	}
	const float need = std::sqrt(R * R - side2);
	if (along >= need) {
		return;
	}
	const float push = need - along;
	x_[p] += side * push;
	contact_push_[p] += push;
	point_contact_[p] = 1;
	contact_normal_[p] = side;
	if (record) {
		stats_.contacts++;
	}
}

// Links between neighbouring chains (the edges of the lattice's triangles): stretching past
// link_max_stretch is a hard inequality (compliance 0), shrinking below link_max_compress is soft
// (cloth folds).
void System::solve_links(float h) {
	const float inv_h2 = 1.0f / (h * h);
	// several Gauss-Seidel passes: one leaves a hard limit far from met where a ring is pulled from
	// many sides at once (a thigh lifted through a skirt)
	for (int pass = 0; pass < kLinkPasses; pass++)
	for (size_t li = 0; li < links_.size(); li++) {
		const Link &l = links_[li];
		if (groups_[l.group].cloth >= 0 || !group_on_[size_t(l.group)]) {
			continue;
		}
		const GroupSettings &gs = groups_[l.group].settings;
		const float rest = link_rest_[li];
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
		const float alpha = C > 0.0f ? 0.0f : (l.diagonal ? gs.diagonal_compliance : gs.link_compliance) * inv_h2;
		const float dl = -C / (wsum + alpha);
		const Vec3 nrm = d / len;
		x_[l.a] += nrm * (w_[l.a] * dl);
		x_[l.b] -= nrm * (w_[l.b] * dl);
	}
}

// Small steps (Macklin et al. 2019, eq. 10): in one step the shapes move a particle of a group with
// max_push_speed > 0 at most that speed times the step beyond the fastest shape's own motion, so a
// particle caught on the wrong side is not flung across the body (and its velocity, taken from the
// motion, gets no more than that).
void System::begin_push_cap(float h) {
	push_cap_on_ = false;
	float move = 0.0f;
	for (const Collider &c : colliders_) {
		move = std::max(move, c.move);
	}
	for (const Group &g : groups_) {
		push_cap_on_ = push_cap_on_ || g.settings.max_push_speed > 0.0f;
	}
	if (!push_cap_on_) {
		return;
	}
	push_acc_.assign(x_.size(), Vec3());
	push_cap_.assign(x_.size(), -1.0f);
	for (size_t i = 0; i < x_.size(); i++) {
		const float v = groups_[size_t(chains_[size_t(particle_chain_[i])].group)].settings.max_push_speed;
		push_cap_[i] = v > 0.0f ? v * h + move : -1.0f;
	}
}

void System::collide_capped(bool record) {
	if (!push_cap_on_) {
		solve_collisions(record);
		return;
	}
	push_before_ = x_;
	solve_collisions(record);
	for (size_t i = 0; i < x_.size(); i++) {
		if (push_cap_[i] < 0.0f) {
			continue;
		}
		const Vec3 total = push_acc_[i] + (x_[i] - push_before_[i]);
		const float l = length(total);
		const Vec3 kept = l > push_cap_[i] ? total * (push_cap_[i] / l) : total;
		x_[i] = push_before_[i] + (kept - push_acc_[i]);
		push_acc_[i] = kept;
	}
}

// Distance from x to the nearest round shape the group collides with (< 0: inside one).
float System::reference_clearance(const Group &g, const Vec3 &x) const {
	float best = 1e9f;
	for (const Collider &col : colliders_) {
		if (!col.desc.enabled || (g.settings.collision_mask & col.desc.layer) == 0) {
			continue;
		}
		if (col.desc.shape != ColliderShape::Capsule && col.desc.shape != ColliderShape::Sphere) {
			continue;
		}
		const float t = closest_t_on_segment(col.a1, col.b1, x);
		const float R = col.desc.radius_a + (col.rb - col.desc.radius_a) * t;
		best = std::min(best, length(x - lerp(col.a1, col.b1, t)) - R);
	}
	return best;
}

void System::solve_tether_backstop(bool cloth) {
	for (const Chain &c : chains_) {
		if (!group_on_[size_t(c.group)] || (groups_[c.group].cloth >= 0) != cloth) {
			continue;
		}
		const Group &g = groups_[c.group];
		const Vec3 bo = g.axis_o;
		const Vec3 bu = g.axis_u;
		for (int j = 1; j < c.count; j++) {
			const int p = c.first_particle + j;
			const ParticleParams &pp = params_[p];
			if (w_[p] <= 0.0f) {
				continue;
			}
			// a part the pose lifts (gravity_falloff) is let fall: further from its animated place,
			// and onto the body (the colliders keep it out) without the backstop
			const float scale = shape_scale_[p];
			if (pp.tether > 0.0f) {
				// a cloth's animated place inside a limb (a lattice that follows the thighs only in part,
				// a raised thigh through it) is no place to hold the cloth to: the limit eases off from
				// 2 cm outside the shape to none at its surface
				const float fade = g.cloth >= 0 ? clampf(reference_clearance(g, anim_step_[p]) / 0.02f, 0.0f, 1.0f) : 1.0f;
				if (fade > 0.0f) {
					const float tether = pp.tether / (std::max(scale, 0.25f) * fade * fade * (3.0f - 2.0f * fade));
					const Vec3 d = x_[p] - anim_step_[p];
					const float len = length(d);
					if (len > tether) {
						Vec3 move = d * (tether / len - 1.0f);
						if (g.cloth >= 0) {
							// never into a shape the particle lies on: along its contact planes only
							// (the max distance would pull it through a raised thigh to a place beneath
							// it, and the contact push it back out, every pass)
							contact_slide(p, move);
						}
						x_[p] += move;
					}
				}
			}
			// fades out between scale 0.8 and 0.5: a switch here made a slanted cape buzz as the
			// breathing pose crossed it
			const float bk = clampf((scale - 0.5f) / 0.3f, 0.0f, 1.0f);
			if (g.settings.backstop_enabled && pp.backstop >= 0.0f && bk > 0.0f) {
				const Vec3 r = anim_step_[p] - bo;
				const Vec3 radial = r - bu * dot(r, bu);
				const float rl = length(radial);
				if (rl > 1e-6f) {
					const Vec3 out = radial / rl;
					const float depth = dot(x_[p] - anim_step_[p], out);
					if (depth < -pp.backstop) {
						x_[p] += out * ((-pp.backstop - depth) * bk * bk * (3.0f - 2.0f * bk));
					}
				}
			}
		}
	}
}

static inline bool outside(const Vec3 &p, const Vec3 &lo, const Vec3 &hi) {
	return p.x < lo.x || p.y < lo.y || p.z < lo.z || p.x > hi.x || p.y > hi.y || p.z > hi.z;
}

// World-space geometry of a collider for this step (both poses), and its bounds.
void System::prepare_collider(Collider &col) const {
	const ColliderDesc &d = col.desc;
	const bool round = d.shape == ColliderShape::Capsule || d.shape == ColliderShape::Sphere;
	if (round) {
		const float hh = d.shape == ColliderShape::Capsule ? d.half_height : 0.0f;
		col.rb = d.shape == ColliderShape::Capsule ? d.radius_b : d.radius_a;
		col.a0 = col.step0 * Vec3(0, -hh, 0);
		col.b0 = col.step0 * Vec3(0, hh, 0);
		col.a1 = col.step1 * Vec3(0, -hh, 0);
		col.b1 = col.step1 * Vec3(0, hh, 0);
		col.move = std::sqrt(std::max(length_sq(col.a1 - col.a0), length_sq(col.b1 - col.b0)));
		col.swing0 = Quat();
		col.swing1 = Quat();
		if (d.shape == ColliderShape::Capsule && length_sq(col.fb - col.fa) > 1e-12f) {
			const Vec3 u = normalized(col.fb - col.fa);
			col.swing0 = rotation_between(u, normalized(col.b0 - col.a0, u));
			col.swing1 = rotation_between(u, normalized(col.b1 - col.a1, u));
		}
		const float m = std::max(d.radius_a, col.rb) + margin_ + 1e-3f;
		col.lo = Vec3(std::min(std::min(col.a0.x, col.b0.x), std::min(col.a1.x, col.b1.x)) - m,
				std::min(std::min(col.a0.y, col.b0.y), std::min(col.a1.y, col.b1.y)) - m,
				std::min(std::min(col.a0.z, col.b0.z), std::min(col.a1.z, col.b1.z)) - m);
		col.hi = Vec3(std::max(std::max(col.a0.x, col.b0.x), std::max(col.a1.x, col.b1.x)) + m,
				std::max(std::max(col.a0.y, col.b0.y), std::max(col.a1.y, col.b1.y)) + m,
				std::max(std::max(col.a0.z, col.b0.z), std::max(col.a1.z, col.b1.z)) + m);
		col.bounded = true;
	} else if (d.shape == ColliderShape::Box) {
		col.inv1 = col.step1.inverse();
		const Vec3 ex = col.step1.rot.rotate(Vec3(d.half_extents.x, 0, 0));
		const Vec3 ey = col.step1.rot.rotate(Vec3(0, d.half_extents.y, 0));
		const Vec3 ez = col.step1.rot.rotate(Vec3(0, 0, d.half_extents.z));
		const Vec3 e(std::fabs(ex.x) + std::fabs(ey.x) + std::fabs(ez.x) + margin_ + 1e-3f,
				std::fabs(ex.y) + std::fabs(ey.y) + std::fabs(ez.y) + margin_ + 1e-3f,
				std::fabs(ex.z) + std::fabs(ey.z) + std::fabs(ez.z) + margin_ + 1e-3f);
		col.lo = col.step1.pos - e;
		col.hi = col.step1.pos + e;
		col.bounded = true;
	} else {
		col.normal = col.step1.rot.rotate(Vec3(0, 1, 0));
		col.bounded = false;
	}
}

// Penetration of a sphere of radius r at x into the collider at its step1 pose, with x_prev and the
// step0 pose used to catch a particle that went through a fast sphere or capsule. Returns the push
// length (0 = none) and the push vector. Needs prepare_collider() for this step.
float System::collision_push(const Vec3 &x, const Vec3 &x_prev, const Collider &col, float r, Vec3 &out_push) const {
	const ColliderDesc &d = col.desc;
	if (col.bounded && outside(x, col.lo, col.hi) && outside(x_prev, col.lo, col.hi)) {
		return 0.0f;
	}
	AF_COUNT(1);
	const_cast<Stats &>(stats_).point_tests++;
	switch (d.shape) {
		case ColliderShape::Sphere:
		case ColliderShape::Capsule: {
			const float t1 = closest_t_on_segment(col.a1, col.b1, x);
			const Vec3 q1 = lerp(col.a1, col.b1, t1);
			const float R1 = d.radius_a + (col.rb - d.radius_a) * t1 + r;
			const Vec3 dv = x - q1;
			const float dist2 = length_sq(dv);
			if (dist2 >= R1 * R1) {
				// outside now; it can only have gone through if the shape and the particle moved
				// together further than the radius during the step
				const float travel = col.move + length(x - x_prev);
				if (travel < R1 * 0.9f) {
					return 0.0f;
				}
			}
			// went through? compare with the side the particle was on at the start of the step
			const float t0 = closest_t_on_segment(col.a0, col.b0, x_prev);
			const Vec3 n0 = x_prev - lerp(col.a0, col.b0, t0);
			const float R0 = d.radius_a + (col.rb - d.radius_a) * t0 + r;
			const float n0len2 = length_sq(n0);
			if (n0len2 >= R0 * R0 * 0.96f && dot(dv, n0) < 0.0f) {
				// relative path from n0 to dv passes within R of the axis?
				const float tt = closest_t_on_segment(n0, dv, Vec3());
				if (length_sq(lerp(n0, dv, tt)) < R1 * R1) {
					const Vec3 dir = n0 / std::sqrt(n0len2);
					const Vec3 target = q1 + dir * R1;
					out_push = target - x;
					return length(out_push);
				}
			}
			if (dist2 < R1 * R1) {
				const float dist = std::sqrt(dist2);
				Vec3 dir;
				if (dist > 1e-7f) {
					dir = dv / dist;
				} else {
					dir = n0len2 > 1e-14f ? n0 / std::sqrt(n0len2) : any_perpendicular(normalized(col.b1 - col.a1));
				}
				out_push = dir * (R1 - dist);
				return R1 - dist;
			}
			return 0.0f;
		}
		case ColliderShape::Box: {
			const Vec3 p = col.inv1 * x;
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
			out_push = col.step1.rot.rotate(local);
			return length(out_push);
		}
		case ColliderShape::Plane: {
			const float dist = dot(x - col.step1.pos, col.normal);
			if (dist < r) {
				out_push = col.normal * (r - dist);
				return r - dist;
			}
			return 0.0f;
		}
	}
	return 0.0f;
}

void System::collide_point(int p, const Collider &col, bool record) {
	AF_COUNT(0);
	Vec3 push;
	const float len = collision_push(x_[p], x_prev_[p], col, params_[p].radius, push);
	if (len > 0.0f) {
		x_[p] += push;
		contact_push_[p] += len;
		point_contact_[p] = 1;
		contact_normal_[p] = push / len;
		if (record) {
			stats_.contacts++;
		}
	}
}

void System::carry_pinched() {
	if (cloths_.empty()) {
		return;
	}
	for (size_t i = 0; i < x_.size(); i++) {
		const int ca = pinch_col_[i], cb = pinch_col2_[i];
		if (ca < 0 || !particle_on(i)) {
			continue;
		}
		// Baraff et al. 2003, 4.2, eq. 2: the mean of the goals g_k = W_k(t1) W_k(t0)^-1 p(t0), made anew
		// each step from where the particle is (no history); shapes moving as one carry it with them, one
		// shape closing on a still one carries it by half its motion, so it lies between the two. (Carried
		// with the limb alone, it took all of a raised thigh's motion and pulled its edges to the free
		// neighbours with it)
		const Collider &a = colliders_[size_t(ca)], &b = colliders_[size_t(cb)];
		const Vec3 &p0 = x_prev_[i];
		x_[i] = (a.step1 * (a.step0.inverse() * p0) + b.step1 * (b.step0.inverse() * p0)) * 0.5f;
		w_[i] = 0.0f;
	}
}

void System::update_pinched() {
	stats_.pinched = 0;
	// pinched: inside two shapes whose normals oppose each other where the cloth's constraints put it
	// before the last contact pass, the two closing on it with no short way out of both (the constraints
	// could not take it out of both; a step that ends on the contacts pushes it out of the last one into
	// the other, so the end of a step never shows it). A pinched particle is carried by the two
	// (carry_pinched), kept out of the contacts and not moved by the constraints (w = 0) until the two no
	// longer close on it inside both
	constexpr float kMargin = -0.002f;
	constexpr float kHold = -0.002f;
	constexpr float kOpposed = -0.3f; // normals at least this far apart
	constexpr float kClosing = 1e-5f; // m per step
	for (size_t gi = 0; gi < groups_.size(); gi++) {
		const Group &g = groups_[gi];
		if (g.cloth < 0 || !group_on_[gi]) {
			continue;
		}
		for (int k = 0; k < g.chain_count; k++) {
			const Chain &c = chains_[g.first_chain + k];
			for (int j = 1; j < c.count; j++) {
				const int p = c.first_particle + j;
				const bool was = pinch_col_[p] >= 0;
				const float margin = was ? kHold : kMargin;
				const Vec3 &x = x_[p];
				int nc = 0;
				int cols[4];
				Vec3 nrm[4];
				for (size_t ci = 0; ci < colliders_.size() && nc < 4; ci++) {
					const Collider &col = colliders_[ci];
					if (!col.desc.enabled || (g.settings.collision_mask & col.desc.layer) == 0) {
						continue;
					}
					if (col.desc.shape != ColliderShape::Capsule && col.desc.shape != ColliderShape::Sphere) {
						continue;
					}
					if (col.bounded && (x.x < col.lo.x - margin || x.y < col.lo.y - margin || x.z < col.lo.z - margin ||
											   x.x > col.hi.x + margin || x.y > col.hi.y + margin || x.z > col.hi.z + margin)) {
						continue;
					}
					const float t = closest_t_on_segment(col.a1, col.b1, x);
					const Vec3 d = x - lerp(col.a1, col.b1, t);
					const float R = col.desc.radius_a + (col.rb - col.desc.radius_a) * t + params_[p].radius;
					const float dist = length(d);
					if (dist > R + margin || dist < 1e-6f) {
						continue;
					}
					cols[nc] = int(ci);
					nrm[nc] = d / dist;
					nc++;
				}
				// a squeeze: the two shapes close on the particle in this step (the depths in both, at
				// its place, grow). Shapes that only overlap where the body bends (a thigh and the hips at
				// the crease, with the particle's radius) hold a particle in both with opposed normals for
				// as long as the pose stays; held there, it was carried with the thigh to the end of the
				// course (a column stretched to 2.06 for 6 s)
				auto depth_at = [&](int u, bool start) {
					const Collider &cu = colliders_[size_t(cols[u])];
					const Vec3 &ea = start ? cu.a0 : cu.a1;
					const Vec3 &eb = start ? cu.b0 : cu.b1;
					const float t = closest_t_on_segment(ea, eb, x);
					return cu.desc.radius_a + (cu.rb - cu.desc.radius_a) * t + params_[p].radius - length(x - lerp(ea, eb, t));
				};
				auto closing = [&](int u, int v) { return depth_at(u, false) + depth_at(v, false) > depth_at(u, true) + depth_at(v, true) + kClosing; };
				// a groove, not jaws: the shortest move that takes the particle out of both (the least m with
				// n_u . m >= d_u and n_v . m >= d_v, c = n_u . n_v) is under its radius. Two shapes that meet
				// at a crease (a raised thigh and the hips, normals some 110 degrees apart) let a particle a
				// few mm inside both out through the opening; taken for pinched, it was carried with the
				// thigh into the hips. Jaws closing face to face (c -> -1) leave no such way out
				auto way_out = [&](int u, int v) {
					const float c = dot(nrm[u], nrm[v]);
					const float du = std::max(0.0f, depth_at(u, false)), dv = std::max(0.0f, depth_at(v, false));
					if (du - c * dv <= 0.0f) {
						return dv; // out of v along its normal leaves u too
					}
					if (dv - c * du <= 0.0f) {
						return du;
					}
					// both bind: |m|^2 = (du^2 + dv^2 - 2 c du dv) / (1 - c^2), no way out at c = -1
					return std::sqrt((du * du + dv * dv - 2.0f * c * du * dv) / std::max(1e-12f, 1.0f - c * c));
				};
				int a = -1, b = -1;
				float best = kOpposed;
				for (int u = 0; u < nc; u++) {
					for (int v = u + 1; v < nc; v++) {
						const float dd = dot(nrm[u], nrm[v]);
						if (dd < best && closing(u, v) && way_out(u, v) >= params_[p].radius) {
							best = dd;
							a = u;
							b = v;
						}
					}
				}
				if (a < 0) {
					if (was) {
						pinch_col_[p] = -1;
						pinch_col2_[p] = -1;
						w_[p] = params_[p].inv_mass;
					}
					continue;
				}
				stats_.pinched++;
				pinch_col_[p] = cols[a];
				pinch_col2_[p] = cols[b];
			}
		}
	}
}

bool System::remembered_side(int p, int ci, Vec3 &side) const {
	const size_t k = size_t(p) * colliders_.size() + size_t(ci);
	if (k >= side_frame_.size() || side_frame_[k] < frame_count_ - 1) {
		return false;
	}
	side = side_mem_[k];
	return length_sq(side) > 1e-10f;
}

// The cheap tests of an edge against a round shape: false when it cannot touch it.
bool System::edge_may_touch(int a, int b, const Collider &col) const {
	const ColliderDesc &d = col.desc;
	if (d.shape != ColliderShape::Capsule && d.shape != ColliderShape::Sphere) {
		return false;
	}
	AF_COUNT(2);
	const Vec3 &xa = x_[a];
	const Vec3 &xb = x_[b];
	if (std::max(xa.x, xb.x) < col.lo.x || std::max(xa.y, xb.y) < col.lo.y || std::max(xa.z, xb.z) < col.lo.z ||
			std::min(xa.x, xb.x) > col.hi.x || std::min(xa.y, xb.y) > col.hi.y || std::min(xa.z, xb.z) > col.hi.z) {
		return false;
	}
	const float rb = col.rb;
	const float l2 = length_sq(xb - xa);
	{
		// an edge too short to let the shape through: with both ends outside (radius R + r), its middle
		// stays outside the shape itself (radius R) when (R + r)^2 - (L / 2)^2 >= R^2
		const float R = std::min(d.radius_a, rb);
		const float r = std::min(params_[a].radius, params_[b].radius);
		if (4.0f * (2.0f * R * r + r * r) >= l2) {
			return false;
		}
	}
	// bounding sphere of the edge against the axis: most edges stop here
	const Vec3 mid = (xa + xb) * 0.5f;
	const float half = 0.5f * std::sqrt(l2);
	const float tm = closest_t_on_segment(col.a1, col.b1, mid);
	const float reach = half + std::max(d.radius_a, rb) + std::max(params_[a].radius, params_[b].radius);
	AF_COUNT(3);
	return length_sq(mid - lerp(col.a1, col.b1, tm)) <= reach * reach;
}

// outward (optional, unit): the side the edge belongs on, for the links of a skirt or a cape. A link
// that a leg went through is pushed out on that side (around the front of the leg), not along the
// shortest way, which would leave the leg between the two chains.
void System::collide_edge(int a, int b, const Collider &col, const Vec3 *outward) {
	const ColliderDesc &d = col.desc;
	const float rb = col.rb;
	const Vec3 &ca = col.a1;
	const Vec3 &cb = col.b1;
	AF_COUNT(4);
	stats_.edge_tests++;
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
	if (dist >= R) {
		return;
	}
	// an end the solve does not move (a chain's root) inside the shape: the edge beside it is about as
	// deep as that end, and taking it out with the other end alone moves the other end by the depth over
	// s, without bound as s nears the fixed end (a cape column's root that lies on the upper arm flung
	// its first joint 4.6 m in a step, and the stretch limit set it back on the far side of the root: a
	// 7 cm jump in a still pose). With the fixed end outside, the push stays below the edge's length
	for (const int e : { a, b }) {
		if (w_[size_t(e)] > 0.0f) {
			continue;
		}
		const float te = closest_t_on_segment(ca, cb, x_[size_t(e)]);
		const float Re = d.radius_a + (rb - d.radius_a) * te + params_[size_t(e)].radius;
		if (length_sq(x_[size_t(e)] - lerp(ca, cb, te)) < Re * Re) {
			return;
		}
	}
	Vec3 nrm;
	float C;
	if (outward != nullptr) {
		// out on the given side, across the shape's axis: from q, the edge point must end at least R
		// along the outward direction (taken square to the axis)
		const Vec3 axis = normalized(cb - ca, Vec3(0, 1, 0));
		// square to a capsule's axis beside it (round its end caps the shape is a sphere)
		const Vec3 sq = *outward - axis * dot(*outward, axis);
		const Vec3 o = (d.shape == ColliderShape::Capsule && t > 0.0f && t < 1.0f && length_sq(sq) > 0.09f) ? normalized(sq) : *outward;
		const float along = dot(dv, o);
		if (along >= R) {
			return;
		}
		nrm = o;
		// the part of dv square to o stays; it adds to the distance, so less push is needed
		const float side2 = std::max(0.0f, dist * dist - along * along);
		const float need = std::sqrt(std::max(0.0f, R * R - side2));
		C = need - along;
		if (C <= 0.0f) {
			return;
		}
	} else {
		if (dist < 1e-7f) {
			return;
		}
		nrm = dv / dist;
		C = R - dist;
	}
	const float wa = w_[a] * (1.0f - s);
	const float wb = w_[b] * s;
	const float denom = wa * (1.0f - s) + wb * s;
	if (denom <= 1e-9f) {
		return;
	}
	const float k = C / denom;
	edge_pushed_ = true;
	chain_edge_pushed_[particle_chain_[a]] = 1;
	chain_edge_pushed_[particle_chain_[b]] = 1;
	x_[a] += nrm * (wa * k);
	x_[b] += nrm * (wb * k);
	contact_push_[a] += wa * k;
	contact_push_[b] += wb * k;
	contact_normal_[a] = nrm;
	contact_normal_[b] = nrm;
}

static inline bool overlaps(const Vec3 &alo, const Vec3 &ahi, const Vec3 &blo, const Vec3 &bhi) {
	return alo.x <= bhi.x && alo.y <= bhi.y && alo.z <= bhi.z && ahi.x >= blo.x && ahi.y >= blo.y && ahi.z >= blo.z;
}

// Bounds of each chain of a group (with the particle radii) and of the whole group.
void System::chain_bounds(int gi, Vec3 &group_lo, Vec3 &group_hi) {
	const Group &g = groups_[size_t(gi)];
	for (int k = 0; k < g.chain_count; k++) {
		const int ci = g.first_chain + k;
		const Chain &c = chains_[ci];
		Vec3 lo = x_[c.first_particle], hi = lo;
		float r = 0.0f;
		for (int j = 0; j < c.count; j++) {
			const Vec3 &p = x_[c.first_particle + j];
			lo = Vec3(std::min(lo.x, p.x), std::min(lo.y, p.y), std::min(lo.z, p.z));
			hi = Vec3(std::max(hi.x, p.x), std::max(hi.y, p.y), std::max(hi.z, p.z));
			r = std::max(r, params_[c.first_particle + j].radius);
		}
		chain_lo_[ci] = lo - Vec3(r, r, r);
		chain_hi_[ci] = hi + Vec3(r, r, r);
		group_lo = k == 0 ? chain_lo_[ci] : Vec3(std::min(group_lo.x, chain_lo_[ci].x), std::min(group_lo.y, chain_lo_[ci].y), std::min(group_lo.z, chain_lo_[ci].z));
		group_hi = k == 0 ? chain_hi_[ci] : Vec3(std::max(group_hi.x, chain_hi_[ci].x), std::max(group_hi.y, chain_hi_[ci].y), std::max(group_hi.z, chain_hi_[ci].z));
	}
}

// One group against every collider in its mask: chains are culled by their bounds first; edges
// (segments and links) before points, so the points end outside.
void System::collide_group(int gi, bool points_only, bool record) {
	const Group &g = groups_[gi];
	const GroupSettings &gs = g.settings;
	Vec3 group_lo, group_hi;
	chain_bounds(gi, group_lo, group_hi);
	const bool link_edges = !points_only && gs.edge_collision && g.link_count > 0;
	if (link_edges) {
		// bounds of each link (both chains: a link spans the gap between them), once for all colliders
		for (int li = g.first_link; li < g.first_link + g.link_count; li++) {
			const int ca = particle_chain_[links_[li].a];
			const int cb = particle_chain_[links_[li].b];
			link_lo_[li] = Vec3(std::min(chain_lo_[ca].x, chain_lo_[cb].x), std::min(chain_lo_[ca].y, chain_lo_[cb].y), std::min(chain_lo_[ca].z, chain_lo_[cb].z));
			link_hi_[li] = Vec3(std::max(chain_hi_[ca].x, chain_hi_[cb].x), std::max(chain_hi_[ca].y, chain_hi_[cb].y), std::max(chain_hi_[ca].z, chain_hi_[cb].z));
		}
	}
	for (const Collider &col : colliders_) {
		if (!col.desc.enabled || (gs.collision_mask & col.desc.layer) == 0) {
			continue;
		}
		if (col.bounded && !overlaps(group_lo, group_hi, col.lo, col.hi)) {
			continue;
		}
		for (int k = 0; k < g.chain_count; k++) {
			const int ci = g.first_chain + k;
			if (points_only && !chain_edge_pushed_[ci]) {
				continue;
			}
			if (col.bounded && !overlaps(chain_lo_[ci], chain_hi_[ci], col.lo, col.hi)) {
				continue;
			}
			const Chain &c = chains_[ci];
			// one-sided points and segments for rings (skirts); a sheet (cape) keeps the nearest way out
			// for them and the side of the roots for its links
			const bool sided = gs.kind == GroupKind::Ring && g.cloth < 0 && (col.desc.shape == ColliderShape::Capsule || col.desc.shape == ColliderShape::Sphere);
			const Vec3 &root = anim_step_[c.first_particle];
			if (!points_only && gs.edge_collision) {
				for (int j = 1; j < c.count; j++) {
					const int a = c.first_particle + j - 1, b = a + 1;
					if (edge_may_touch(a, b, col)) {
						if (sided) {
							const Vec3 side = cloth_side(c.group, root, (anim_step_[a] + anim_step_[b]) * 0.5f, (x_[a] + x_[b]) * 0.5f, col);
							if (length_sq(side) > 0.0f) {
								collide_edge(a, b, col, &side);
								continue;
							}
						}
						collide_edge(a, b, col);
					}
				}
			}
			for (int j = 1; j < c.count; j++) {
				const int p = c.first_particle + j;
				if (sided) {
					const Vec3 side = cloth_side(c.group, root, anim_step_[p], x_[p], col);
					if (length_sq(side) > 0.0f) {
						collide_point_sided(p, col, side, record);
						continue;
					}
				}
				collide_point(p, col, record);
			}
		}
		if (link_edges) {
			for (int li = g.first_link; li < g.first_link + g.link_count; li++) {
				const Link &l = links_[li];
				if (l.diagonal) {
					continue;
				}
				if (col.bounded && !overlaps(link_lo_[li], link_hi_[li], col.lo, col.hi)) {
					continue;
				}
				if (!edge_may_touch(l.a, l.b, col)) {
					continue;
				}
				if ((gs.kind == GroupKind::Ring && g.cloth < 0) || (gs.kind == GroupKind::Sheet && col.desc.shape == ColliderShape::Capsule)) {
					const Vec3 roots = (anim_step_[chains_[particle_chain_[l.a]].first_particle] +
										 anim_step_[chains_[particle_chain_[l.b]].first_particle]) * 0.5f;
					const Vec3 side = cloth_side(gi, roots, (anim_step_[l.a] + anim_step_[l.b]) * 0.5f, (x_[l.a] + x_[l.b]) * 0.5f, col, gs.kind == GroupKind::Sheet);
					if (length_sq(side) > 0.0f) {
						collide_edge(l.a, l.b, col, &side);
						continue;
					}
				}
				collide_edge(l.a, l.b, col);
			}
		}
	}
}

void System::solve_collisions(bool record) {
	edge_pushed_ = false;
	std::fill(chain_edge_pushed_.begin(), chain_edge_pushed_.end(), uint8_t(0));
	for (int gi = 0; gi < int(groups_.size()); gi++) {
		if (group_on_[size_t(gi)] && groups_[size_t(gi)].cloth < 0) {
			collide_group(gi, false, record);
		}
	}
	// the points again when an edge moved them, so a pushed edge cannot leave a point inside
	if (edge_pushed_) {
		for (int gi = 0; gi < int(groups_.size()); gi++) {
			if (groups_[gi].settings.edge_collision && group_on_[size_t(gi)] && groups_[gi].cloth < 0) {
				collide_group(gi, true, false);
			}
		}
	}
}

// Layered cloth: the particles of a group stay outside the chain segments of the groups it lies over,
// on the side away from that group's axis (a cape over a skirt that flares out over the hips in a
// crouch). One-sided, so a particle that came in from the outside leaves outward, never through.
// Uses the chain bounds of the last collide_group pass.
void System::collide_layers() {
	constexpr float kMargin = 0.01f; // the points moved a little since the bounds were taken
	constexpr float kReach = 0.15f; // deeper than this behind a segment = the far side, left alone
	constexpr float kGap = 0.005f;
	constexpr float kSoft = 0.25f;
	for (int gi = 0; gi < int(groups_.size()); gi++) {
		const Group &g = groups_[gi];
		const uint32_t mask = g.settings.outside_groups;
		if (mask == 0 || !group_on_[size_t(gi)]) {
			continue;
		}
		for (int hi = 0; hi < int(groups_.size()) && hi < 32; hi++) {
			if (hi == gi || (mask & (1u << hi)) == 0) {
				continue;
			}
			const Group &h = groups_[hi];
			for (int k = 0; k < g.chain_count; k++) {
				const Chain &c = chains_[g.first_chain + k];
				for (int j = 1; j < c.count; j++) {
					const int i = c.first_particle + j;
					if (w_[i] <= 0.0f) {
						continue;
					}
					const float ri = kGap + kMargin;
					for (int m = 0; m < h.chain_count; m++) {
						const int ch = h.first_chain + m;
						const Vec3 &lo = chain_lo_[ch];
						const Vec3 &hi2 = chain_hi_[ch];
						const Vec3 &p = x_[i];
						if (p.x < lo.x - ri || p.y < lo.y - ri || p.z < lo.z - ri || p.x > hi2.x + ri || p.y > hi2.y + ri ||
								p.z > hi2.z + ri) {
							continue;
						}
						const Chain &hc = chains_[ch];
						for (int s = 1; s < hc.count; s++) {
							const int a = hc.first_particle + s - 1;
							const int b = a + 1;
							const float t = closest_t_on_segment(x_[a], x_[b], x_[i]);
							const Vec3 q = lerp(x_[a], x_[b], t);
							// the radius of the cloth underneath and a thin gap: the layer's own radius is
							// for the body; over cloth it would hold the cape a hand's width off the skirt
							const float R = kGap + params_[a].radius + (params_[b].radius - params_[a].radius) * t;
							const Vec3 d = x_[i] - q;
							const float d2 = length_sq(d);
							Vec3 o = q - h.axis_o;
							o = o - h.axis_u * dot(o, h.axis_u);
							const float ol = length(o);
							if (ol < 1e-6f) {
								continue;
							}
							o = o / ol;
							const float along = dot(d, o);
							if (along >= R || along < -kReach) {
								continue;
							}
							const float side2 = std::max(0.0f, d2 - along * along);
							if (side2 >= R * R) {
								continue;
							}
							// never more room than the animated pose leaves there: hair drawn lying on
							// the cape is held where it is drawn, not pushed off against its own spring
							const float ta = closest_t_on_segment(anim_step_[a], anim_step_[b], anim_step_[i]);
							const float along_anim = dot(anim_step_[i] - lerp(anim_step_[a], anim_step_[b], ta), o);
							if (along_anim < -R) {
								continue; // drawn on the inner side here (a lock over the front of the shoulder)
							}
							const float Rq = std::min(R, std::max(along_anim, 0.0f));
							if (side2 >= Rq * Rq && along >= 0.0f) {
								continue;
							}
							const float C = std::sqrt(std::max(0.0f, Rq * Rq - side2)) - along;
							if (C <= 0.0f) {
								continue;
							}
							// soft: a share per step (a hard stop here rattles hair resting on a moving cape)
							const float push = C * kSoft;
							x_[i] += o * push;
							contact_push_[i] += push;
							contact_normal_[i] = o;
						}
					}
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
		if (particle_index_[i] > 0 && (gs.self_collision || gs.mutual_layer != 0) && particle_on(i)) {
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
		if (!particle_on(i)) {
			continue;
		}
		if (w_[i] <= 0.0f && pinch_col_[i] < 0) {
			v_[i] = Vec3();
			continue;
		}
		const ParticleParams &pp = params_[i];
		const GroupSettings &gs = groups_[chains_[particle_chain_[i]].group].settings;
		Vec3 v = (x_[i] - x_prev_[i]) * inv_h;
		v *= damp_[i];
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
	AF_PROF(5);
	const Xform carry = root_cur_ * last_step_root_.inverse();
	const size_t n = x_.size();
	for (size_t i = 0; i < n; i++) {
		if (w_[i] <= 0.0f && pinch_col_[i] < 0) {
			out_x_[i] = anim_cur_[i];
			continue;
		}
		Vec3 p = x_[i];
		if (extra_time > 0.0f) {
			p += (v_[i] - felt_velocity_[i]) * extra_time;
		}
		out_x_[i] = carry * p;
	}
	// bone rotations along each chain (forward kinematics from the animated root)
	for (size_t ci = 0; ci < chains_.size(); ci++) {
		const Chain &c = chains_[ci];
		const Group &g = groups_[c.group];
		if (g.cloth >= 0) {
			continue;
		}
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
		const int nb = (c.count - 1) / c.sub;
		for (int j = 0; j < nb; j++) {
			const int bone = c.first_bone + j;
			const int p0 = c.first_particle + j * c.sub;
			const int p1 = p0 + c.sub;
			const Quat qa = anim_rot_cur_[bone];
			const Vec3 da = anim_cur_[p1] - anim_cur_[p0];
			const Vec3 dan = normalized(da);
			const float wgt = clampf(params_[p1].weight * gs.influence, 0.0f, 1.0f);
			const Vec3 target = out_x_[p1] - head;
			Quat qf;
			Vec3 next;
			{
				const Vec3 tn = normalized(target, dan);
				const Quat swing = rotation_between(dan, tn);
				Quat q = swing * qa;
				if (surface && left != right) {
					const Chain &cl = chains_[left];
					const Chain &cr = chains_[right];
					if ((j + 1) * cl.sub < cl.count && (j + 1) * cr.sub < cr.count) {
						const int pl = cl.first_particle + (j + 1) * cl.sub;
						const int pr = cr.first_particle + (j + 1) * cr.sub;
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
				qf = wgt >= 0.9999f ? normalized(q) : normalized(slerp(qa, q, wgt));
				next = head + (qf * qa.inverse()).rotate(da);
			}
			out_rot_[bone] = qf;
			for (int k = 1; k < c.sub; k++) {
				out_x_[p0 + k] = lerp(out_x_[p0], next, float(k) / float(c.sub));
			}
			head = next;
			out_x_[p1] = head;
		}
	}
	cloth_output();
}

// ---------------------------------------------------------------------------------------------
// cloth meshes: contacts with the round shapes as constraints of the cloth's own solve

static constexpr int kClothPasses = 2;

// A point of the tangent plane, outward normal n, of a round shape (segment a b, radii ra rb) next to x:
// through the surface where the line from the axis point nearest x along n leaves it. (The plane that
// supports the whole of a tapered capsule lies off its surface by the taper away from its widest end:
// 14 mm at a thigh's knee end, and it moved with every frame's new normal: the hem shook at the frame
// rate.)
static Vec3 tangent_point(const Vec3 &a, const Vec3 &b, float ra, float rb, const Vec3 &n, const Vec3 &x) {
	const float t = closest_t_on_segment(a, b, x);
	return lerp(a, b, t) + n * (ra + (rb - ra) * t);
}

// Takes out of a move of particle p the part into the shapes it lies on (its point contacts that are
// touching: within 2 mm of their planes or inside).
void System::contact_slide(int p, Vec3 &move) const {
	constexpr float kTouch = 0.002f;
	const int k0 = contact_first_[size_t(p)], k1 = contact_first_[size_t(p) + 1];
	for (int k = k0; k < k1; k++) {
		const ClothContact &c = contacts_[size_t(contact_index_[size_t(k)])];
		Vec3 n, q;
		contact_plane(c, false, n, q);
		if (dot(n, x_[size_t(p)] - q) - params_[size_t(p)].radius > kTouch) {
			continue;
		}
		const float in = dot(move, n);
		if (in < 0.0f) {
			move -= n * in;
		}
	}
}

// The plane of a contact where its shape is at the start (step0) or the end (step1) of the step: carried
// by the shape's motion up to the shape's own symmetry: with the point t of the axis and the turn of the
// axis (a capsule), with the centre (a sphere). A turn about the axis, or a sphere's turn, moves none of
// the surface; a plane carried by the bone's whole turn swung through the cloth where a calf turned in a
// clip change (the knee sphere's plane, 25 mm into the skirt at 9.55 s: a column stretched to 2-3 for
// two frames)
void System::contact_plane(const ClothContact &c, bool start, Vec3 &n, Vec3 &p) const {
	const Collider &col = colliders_[size_t(c.col)];
	const Quat &q = start ? col.swing0 : col.swing1;
	n = q.rotate(c.n0);
	p = (start ? lerp(col.a0, col.b0, c.t) : lerp(col.a1, col.b1, c.t)) + q.rotate(c.r0);
}

void System::build_cloth_contacts(float dt) {
	contacts_.clear();
	contact_first_.assign(x_.size() + 1, 0);
	contact_index_.clear();
	frame_count_++;
	if (cloths_.empty()) {
		return;
	}
	constexpr float kSlack = 0.01f;
	const size_t ncol = colliders_.size();
	for (int gi = 0; gi < int(groups_.size()); gi++) {
		const Group &g = groups_[size_t(gi)];
		if (g.cloth < 0) {
			continue;
		}
		const Cloth &cl = cloths_[size_t(g.cloth)];
		for (size_t ci = 0; ci < ncol; ci++) {
			Collider &col = colliders_[ci];
			const ColliderDesc &d = col.desc;
			if (!d.enabled || (g.settings.collision_mask & d.layer) == 0) {
				continue;
			}
			if (d.shape != ColliderShape::Capsule && d.shape != ColliderShape::Sphere) {
				continue;
			}
			const bool capsule = d.shape == ColliderShape::Capsule;
			const float hh = capsule ? d.half_height : 0.0f;
			const float ra = d.radius_a, rb = capsule ? d.radius_b : d.radius_a;
			// the shape where the frame starts (the end of the last step) and where it ends
			const Vec3 a0 = col.last * Vec3(0, -hh, 0), b0 = col.last * Vec3(0, hh, 0);
			const Vec3 a1 = col.cur * Vec3(0, -hh, 0), b1 = col.cur * Vec3(0, hh, 0);
			col.fa = a0;
			col.fb = b0;
			const float move = std::sqrt(std::max(length_sq(a1 - a0), length_sq(b1 - b0)));
			const Vec3 axis0 = normalized(b0 - a0, col.last.rot.rotate(Vec3(0, 1, 0)));
			const float m = std::max(ra, rb) + margin_ + kSlack + 0.5f * move;
			const Vec3 lo(std::min(std::min(a0.x, b0.x), std::min(a1.x, b1.x)) - m, std::min(std::min(a0.y, b0.y), std::min(a1.y, b1.y)) - m,
					std::min(std::min(a0.z, b0.z), std::min(a1.z, b1.z)) - m);
			const Vec3 hi(std::max(std::max(a0.x, b0.x), std::max(a1.x, b1.x)) + m, std::max(std::max(a0.y, b0.y), std::max(a1.y, b1.y)) + m,
					std::max(std::max(a0.z, b0.z), std::max(a1.z, b1.z)) + m);
			auto add = [&](int a, int b, float s, const Vec3 &x, const Vec3 &n) {
				ClothContact c;
				c.a = a;
				c.b = b;
				c.s = s;
				c.col = int(ci);
				c.group = gi;
				c.n0 = n;
				c.t = closest_t_on_segment(a0, b0, x);
				c.r0 = tangent_point(a0, b0, ra, rb, n, x) - lerp(a0, b0, c.t);
				contacts_.push_back(c);
			};
			// the side a point x of the cloth (a particle pa, or the point of an edge pa -> pb) inside the
			// shape belongs on: out from the cloth's axis for the body under it (Radial) unless the nearest
			// way out is outward; else the side its particles were last seen outside on, when the nearest
			// way is across the shape from it (the cloth stays on its side of a limb that sweeps into it);
			// an edge whose ends came from different sides straddles the shape: the side the cloth hangs on
			auto inside = [&](const Vec3 &x, const Vec3 &dv, const Vec3 &sq, int pa, int pb, const Vec3 &anim) -> Vec3 {
				const Vec3 nearest = normalized(dv, any_perpendicular(axis0));
				if (d.cloth_side == ClothSide::Radial) {
					const Vec3 r = x - g.axis_o;
					const Vec3 side = normalized(r - g.axis_u * dot(r, g.axis_u), Vec3());
					return length_sq(side) > 0.0f && dot(sq, side) <= 0.0f ? side : nearest;
				}
				Vec3 sa, sb;
				const bool ha = remembered_side(pa, int(ci), sa);
				const bool hb = pb >= 0 && remembered_side(pb, int(ci), sb);
				// keeps its side while it is held inside
				if (ha) {
					side_frame_[size_t(pa) * ncol + ci] = frame_count_;
				}
				if (hb) {
					side_frame_[size_t(pb) * ncol + ci] = frame_count_;
				}
				if (ha && hb && dot(sa, sb) < 0.3f) {
					const Chain &c = chains_[size_t(particle_chain_[size_t(pa)])];
					const Vec3 side = cloth_side(gi, anim_step_[size_t(c.first_particle)], anim, x, col);
					return length_sq(side) > 0.0f ? side : nearest;
				}
				if (!ha && !hb) {
					return nearest;
				}
				const Vec3 side = normalized((ha ? sa : Vec3()) + (hb ? sb : Vec3()), Vec3());
				return length_sq(side) > 0.0f && dot(dv, side) < 0.0f ? side : nearest;
			};
			for (int k = 0; k < g.chain_count; k++) {
				const Chain &c = chains_[g.first_chain + k];
				for (int j = 1; j < c.count; j++) {
					const int p = c.first_particle + j;
					const Vec3 &x = x_[p];
					const float r = params_[p].radius;
					const float vr = length(v_[p]) * dt;
					if (x.x < lo.x - vr || x.y < lo.y - vr || x.z < lo.z - vr || x.x > hi.x + vr || x.y > hi.y + vr || x.z > hi.z + vr) {
						continue;
					}
					stats_.point_tests++;
					const float t0 = closest_t_on_segment(a0, b0, x);
					const Vec3 d0 = x - lerp(a0, b0, t0);
					const float R0 = ra + (rb - ra) * t0 + r;
					const float dist0 = length(d0);
					const float t1 = closest_t_on_segment(a1, b1, x);
					const float gap1 = length(x - lerp(a1, b1, t1)) - (ra + (rb - ra) * t1 + r);
					if (std::min(dist0 - R0, gap1) > vr + kSlack + 0.5f * move) {
						continue;
					}
					const bool beside = capsule && t0 > 0.0f && t0 < 1.0f;
					const Vec3 sq = beside ? d0 - axis0 * dot(d0, axis0) : d0;
					Vec3 n;
					if (dist0 >= R0) {
						n = normalized(d0, any_perpendicular(axis0));
						const size_t key = size_t(p) * ncol + ci;
						side_mem_[key] = normalized(sq, n);
						side_frame_[key] = frame_count_;
					} else {
						n = inside(x, d0, sq, p, -1, anim_step_[size_t(p)]);
					}
					add(p, -1, 0.0f, x, n);
				}
				// the shown end beyond the last particle (the hem below the last row): a point of its own,
				// on the side its particle is on
				if (c.tip > 0.0f && c.count >= 2) {
					const int p = c.first_particle + c.count - 1;
					const Vec3 x = tip_point(x_[p], x_[p - 1], c.tip);
					const float r = params_[p].radius;
					const float vr = length(v_[p]) * dt;
					if (!(x.x < lo.x - vr || x.y < lo.y - vr || x.z < lo.z - vr || x.x > hi.x + vr || x.y > hi.y + vr || x.z > hi.z + vr)) {
						stats_.point_tests++;
						const float t0 = closest_t_on_segment(a0, b0, x);
						const Vec3 d0 = x - lerp(a0, b0, t0);
						const float R0 = ra + (rb - ra) * t0 + r;
						const float dist0 = length(d0);
						const float t1 = closest_t_on_segment(a1, b1, x);
						const float gap1 = length(x - lerp(a1, b1, t1)) - (ra + (rb - ra) * t1 + r);
						if (std::min(dist0 - R0, gap1) <= vr + kSlack + 0.5f * move) {
							const bool beside = capsule && t0 > 0.0f && t0 < 1.0f;
							const Vec3 sq = beside ? d0 - axis0 * dot(d0, axis0) : d0;
							const Vec3 n = dist0 >= R0 ? normalized(d0, any_perpendicular(axis0)) : inside(x, d0, sq, p, -1, anim_step_[size_t(p)]);
							add(p, p - 1, c.tip, x, n);
							contacts_.back().tip = true;
						}
					}
				}
			}
			// lattice edges (down the columns and round the rows) a shape can pass through between their
			// ends: the point of the edge nearest the shape's axis
			for (const Cloth::Edge &e : cl.edges()) {
				if (e.kind == 2) {
					continue;
				}
				const Vec3 &xa = x_[size_t(e.a)];
				const Vec3 &xb = x_[size_t(e.b)];
				const float l2 = length_sq(xb - xa);
				{
					// too short to let the shape through: with both ends outside (radius R + r), its middle
					// stays outside the shape itself (radius R) when (R + r)^2 - (L / 2)^2 >= R^2
					const float R = std::min(ra, rb);
					const float r = std::min(params_[size_t(e.a)].radius, params_[size_t(e.b)].radius);
					if (4.0f * (2.0f * R * r + r * r) >= l2) {
						continue;
					}
				}
				const float vr = std::max(length(v_[size_t(e.a)]), length(v_[size_t(e.b)])) * dt;
				if (std::max(xa.x, xb.x) < lo.x - vr || std::max(xa.y, xb.y) < lo.y - vr || std::max(xa.z, xb.z) < lo.z - vr ||
						std::min(xa.x, xb.x) > hi.x + vr || std::min(xa.y, xb.y) > hi.y + vr || std::min(xa.z, xb.z) > hi.z + vr) {
					continue;
				}
				stats_.edge_tests++;
				float s, t;
				closest_segment_segment(xa, xb, a0, b0, s, t);
				if (s <= 0.0f || s >= 1.0f) {
					continue; // the end points have their own
				}
				const Vec3 pm = lerp(xa, xb, s);
				const float rr = params_[size_t(e.a)].radius + (params_[size_t(e.b)].radius - params_[size_t(e.a)].radius) * s;
				const Vec3 d0 = pm - lerp(a0, b0, t);
				const float R0 = ra + (rb - ra) * t + rr;
				const float dist0 = length(d0);
				float s1, t1;
				closest_segment_segment(xa, xb, a1, b1, s1, t1);
				const float gap1 = length(lerp(xa, xb, s1) - lerp(a1, b1, t1)) - (ra + (rb - ra) * t1 + rr);
				if (std::min(dist0 - R0, gap1) > vr + kSlack + 0.5f * move) {
					continue;
				}
				const bool beside = capsule && t > 0.0f && t < 1.0f;
				const Vec3 sq = beside ? d0 - axis0 * dot(d0, axis0) : d0;
				const Vec3 n = dist0 >= R0 ? normalized(d0, any_perpendicular(axis0))
										   : inside(pm, d0, sq, e.a, e.b, (anim_step_[size_t(e.a)] + anim_step_[size_t(e.b)]) * 0.5f);
				add(e.a, e.b, s, pm, n);
			}
		}
	}
	// the point contacts of each particle
	contact_first_.assign(x_.size() + 1, 0);
	for (const ClothContact &c : contacts_) {
		if (c.b < 0) {
			contact_first_[size_t(c.a) + 1]++;
		}
	}
	for (size_t i = 0; i < x_.size(); i++) {
		contact_first_[i + 1] += contact_first_[i];
	}
	contact_index_.assign(size_t(contact_first_.back()), 0);
	std::vector<int> fill(contact_first_.begin(), contact_first_.end() - 1);
	for (size_t k = 0; k < contacts_.size(); k++) {
		if (contacts_[k].b < 0) {
			contact_index_[size_t(fill[size_t(contacts_[k].a)]++)] = int(k);
		}
	}
}

// One pass over the contacts of a group (projected Gauss-Seidel: each multiplier stays >= 0, so a
// contact gives back what it pushed when the cloth has since moved the particle out). Pinched
// particles are left to their limb.
void System::solve_cloth_contacts(int gi) {
	for (ClothContact &c : contacts_) {
		if (c.group != gi) {
			continue;
		}
		Vec3 n, p;
		contact_plane(c, false, n, p);
		if (c.b < 0 || c.tip) {
			const float w = pinch_col_[size_t(c.a)] >= 0 ? 0.0f : w_[size_t(c.a)];
			if (w <= 0.0f) {
				continue;
			}
			const Vec3 xa = c.tip ? tip_point(x_[size_t(c.a)], x_[size_t(c.b)], c.s) : x_[size_t(c.a)];
			const float C = dot(n, xa - p) - params_[size_t(c.a)].radius;
			const float lambda = std::max(0.0f, c.lambda - C / w);
			x_[size_t(c.a)] += n * (w * (lambda - c.lambda));
			c.lambda = lambda;
			continue;
		}
		const float wa = (pinch_col_[size_t(c.a)] >= 0 ? 0.0f : w_[size_t(c.a)]) * (1.0f - c.s);
		const float wb = (pinch_col_[size_t(c.b)] >= 0 ? 0.0f : w_[size_t(c.b)]) * c.s;
		const float denom = wa * (1.0f - c.s) + wb * c.s;
		if (denom <= 1e-9f) {
			continue;
		}
		// an end that does not move (the waistband row, a pinched particle) inside the plane: the edge
		// beside it is about as deep, and the other end alone would have to move by that over s (collide_edge)
		if ((wa <= 0.0f && dot(n, x_[size_t(c.a)] - p) < params_[size_t(c.a)].radius) ||
				(wb <= 0.0f && dot(n, x_[size_t(c.b)] - p) < params_[size_t(c.b)].radius)) {
			continue;
		}
		const float r = params_[size_t(c.a)].radius + (params_[size_t(c.b)].radius - params_[size_t(c.a)].radius) * c.s;
		const float C = dot(n, lerp(x_[size_t(c.a)], x_[size_t(c.b)], c.s) - p) - r;
		const float lambda = std::max(0.0f, c.lambda - C / denom);
		const float dl = lambda - c.lambda;
		x_[size_t(c.a)] += n * (wa * dl);
		x_[size_t(c.b)] += n * (wb * dl);
		c.lambda = lambda;
	}
}

// A cloth mesh's step: its max distance, its constraints and its contacts, kClothPasses times in turn
// (the contacts last, so the step ends outside the shapes); pinched particles are found before the
// last contacts (inside two shapes where the constraints put them).
void System::solve_cloth_group(int gi, float h, bool last) {
	{
		// pre-stabilisation (M. Macklin, M. Mueller, N. Chentanez, T.-Y. Kim, "Unified Particle Physics for
		// Real-Time Applications", SIGGRAPH 2014, 4.4): a particle that starts the step inside a contact
		// plane where the shape was at the step's start leaves it with both its start and its predicted
		// position, so leaving it gives it no speed (a push out of a plane made anew each frame, or out of
		// a penetration the cloth's own constraints left, bounced the cloth off the hips at 10 Hz)
		for (const ClothContact &c : contacts_) {
			if (c.group != gi || (c.b >= 0 && !c.tip) || w_[size_t(c.a)] <= 0.0f || pinch_col_[size_t(c.a)] >= 0) {
				continue;
			}
			Vec3 n, p;
			contact_plane(c, true, n, p);
			const Vec3 xa = c.tip ? tip_point(x_prev_[size_t(c.a)], x_prev_[size_t(c.b)], c.s) : x_prev_[size_t(c.a)];
			const float C = dot(n, xa - p) - params_[size_t(c.a)].radius;
			if (C < 0.0f) {
				x_prev_[size_t(c.a)] -= n * C;
				x_[size_t(c.a)] -= n * C;
			}
		}
	}
	for (int pass = 0; pass < kClothPasses; pass++) {
		solve_tether_backstop(true);
		solve_cloth(gi, h);
		if (last && pass == kClothPasses - 1) {
			update_pinched();
		}
		solve_cloth_contacts(gi);
	}
	// friction (update_velocities): the normal correction each particle got
	for (const ClothContact &c : contacts_) {
		if (c.group != gi || c.lambda <= 0.0f) {
			continue;
		}
		Vec3 n, p;
		contact_plane(c, false, n, p);
		if (c.b < 0 || c.tip) {
			contact_push_[size_t(c.a)] += c.lambda * w_[size_t(c.a)];
			contact_normal_[size_t(c.a)] = n;
		} else {
			contact_push_[size_t(c.a)] += c.lambda * w_[size_t(c.a)] * (1.0f - c.s);
			contact_push_[size_t(c.b)] += c.lambda * w_[size_t(c.b)] * c.s;
			contact_normal_[size_t(c.a)] = n;
			contact_normal_[size_t(c.b)] = n;
		}
		if (last) {
			stats_.contacts++;
		}
	}
	Vec3 lo, hi;
	chain_bounds(gi, lo, hi); // for the groups over it (collide_layers)
}

void System::solve_cloth(int gi, float h) {
	const Group &g = groups_[size_t(gi)];
	const GroupSettings &gs = g.settings;
	ClothParams p;
	p.stretch_compliance = gs.stretch_compliance;
	p.compress_compliance = gs.compress_compliance;
	p.bend_compliance = gs.bend_compliance;
	p.tether_slack = gs.tether_slack;
	p.passes = gs.cloth_passes;
	p.hoop_stretch = gs.hoop_stretch;
	p.shear_range = gs.shear_range;
	p.shear_compliance = gs.compress_compliance;
	p.top_length = gs.top_length;
	p.top_stretch = gs.top_max_stretch;
	p.damping = gs.cloth_damping;
	Cloth &cl = cloths_[size_t(g.cloth)];
	cl.solve_edges(x_, x_prev_, w_, h, p);
	cl.solve_bending(x_, x_prev_, w_, anim_step_, h, p);
	cl.solve_tethers(x_, w_, p);
}

// Cloth meshes: every bone sits on its particle (influence blends toward the animated place) and turns
// with the surface: the rotation that takes the animated surface frame to the shown one, applied to the
// animated bone rotation.
void System::cloth_output() {
	for (const Group &g : groups_) {
		if (g.cloth < 0) {
			continue;
		}
		const Cloth &cl = cloths_[size_t(g.cloth)];
		const float inf = clampf(g.settings.influence, 0.0f, 1.0f);
		if (inf < 1.0f) {
			for (int k = 0; k < g.chain_count; k++) {
				const Chain &c = chains_[g.first_chain + k];
				for (int j = 1; j < c.count; j++) {
					const int p = c.first_particle + j;
					out_x_[p] = lerp(anim_cur_[p], out_x_[p], inf);
				}
			}
		}
		for (int k = 0; k < g.chain_count; k++) {
			const Chain &c = chains_[g.first_chain + k];
			for (int j = 0; j < c.count; j++) {
				const int bone = c.first_bone + j;
				if (j >= cl.rows()) {
					out_rot_[bone] = anim_rot_cur_[bone];
					continue;
				}
				const Quat fo = cl.frame(out_x_, k, j);
				const Quat fa = cl.frame(anim_cur_, k, j);
				out_rot_[bone] = normalized(fo * fa.inverse() * anim_rot_cur_[bone]);
			}
		}
	}
}

} // namespace af
