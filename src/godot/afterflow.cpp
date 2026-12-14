#include "afterflow.h"
#include "afterflow_server.h"

#include "af_wind.h"

#include <godot_cpp/classes/camera3d.hpp>
#include <godot_cpp/classes/reg_ex.hpp>
#include <godot_cpp/classes/viewport.hpp>
#include <godot_cpp/classes/reg_ex_match.hpp>
#include <godot_cpp/classes/scene_tree.hpp>
#include <godot_cpp/core/class_db.hpp>
#include <godot_cpp/variant/utility_functions.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>

namespace godot {

namespace {

inline af::Vec3 to_sm(const Vector3 &v) { return { float(v.x), float(v.y), float(v.z) }; }
inline Vector3 to_gd(const af::Vec3 &v) { return Vector3(v.x, v.y, v.z); }
inline af::Quat to_sm(const Quaternion &q) { return { float(q.x), float(q.y), float(q.z), float(q.w) }; }
inline Quaternion to_gd(const af::Quat &q) { return Quaternion(q.x, q.y, q.z, q.w); }
inline af::Xform to_sm(const Transform3D &t) {
	return { to_sm(t.basis.orthonormalized().get_quaternion()), to_sm(t.origin) };
}
inline double now_usec() {
	return double(std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch()).count()) * 1e-3;
}
inline float lerpf(float a, float b, float t) { return a + (b - a) * t; }

af::ParticleParams lerp_params(const af::ParticleParams &a, const af::ParticleParams &b, float t) {
	af::ParticleParams r;
	r.inv_mass = lerpf(a.inv_mass, b.inv_mass, t);
	r.radius = lerpf(a.radius, b.radius, t);
	r.drag = lerpf(a.drag, b.drag, t);
	r.stiffness = lerpf(a.stiffness, b.stiffness, t);
	r.angle_limit = (a.angle_limit > 0.0f && b.angle_limit > 0.0f) ? lerpf(a.angle_limit, b.angle_limit, t) : (t < 0.5f ? a.angle_limit : b.angle_limit);
	r.tether = (a.tether > 0.0f && b.tether > 0.0f) ? lerpf(a.tether, b.tether, t) : (t < 0.5f ? a.tether : b.tether);
	r.gravity_scale = lerpf(a.gravity_scale, b.gravity_scale, t);
	r.wind_scale = lerpf(a.wind_scale, b.wind_scale, t);
	r.friction = lerpf(a.friction, b.friction, t);
	r.backstop = (a.backstop >= 0.0f && b.backstop >= 0.0f) ? lerpf(a.backstop, b.backstop, t) : (t < 0.5f ? a.backstop : b.backstop);
	r.weight = lerpf(a.weight, b.weight, t);
	return r;
}

void lerp_dynamics(af::GroupSettings &r, const af::GroupSettings &a, const af::GroupSettings &b, float t) {
	r.stretch_compliance = lerpf(a.stretch_compliance, b.stretch_compliance, t);
	r.max_stretch = lerpf(a.max_stretch, b.max_stretch, t);
	r.link_compliance = lerpf(a.link_compliance, b.link_compliance, t);
	r.link_max_stretch = lerpf(a.link_max_stretch, b.link_max_stretch, t);
	r.link_max_compress = lerpf(a.link_max_compress, b.link_max_compress, t);
	r.diagonal_compliance = lerpf(a.diagonal_compliance, b.diagonal_compliance, t);
	r.bend_compliance = lerpf(a.bend_compliance, b.bend_compliance, t);
	r.compress_compliance = lerpf(a.compress_compliance, b.compress_compliance, t);
	r.tether_slack = lerpf(a.tether_slack, b.tether_slack, t);
	r.hoop_stretch = lerpf(a.hoop_stretch, b.hoop_stretch, t);
	r.shear_range = lerpf(a.shear_range, b.shear_range, t);
	r.cloth_damping = lerpf(a.cloth_damping, b.cloth_damping, t);
	r.hang_reference = lerpf(a.hang_reference, b.hang_reference, t);
	r.top_length = lerpf(a.top_length, b.top_length, t);
	r.top_max_stretch = lerpf(a.top_max_stretch, b.top_max_stretch, t);
	r.gravity_falloff = lerpf(a.gravity_falloff, b.gravity_falloff, t);
	r.follow_move = lerpf(a.follow_move, b.follow_move, t);
	r.follow_rotate = lerpf(a.follow_rotate, b.follow_rotate, t);
	r.max_move_speed = lerpf(a.max_move_speed, b.max_move_speed, t);
	r.max_rotate_speed = lerpf(a.max_rotate_speed, b.max_rotate_speed, t);
	r.max_particle_speed = lerpf(a.max_particle_speed, b.max_particle_speed, t);
	r.twist_to_surface = lerpf(a.twist_to_surface, b.twist_to_surface, t);
}

} // namespace

Afterflow::Afterflow() {}

Afterflow::~Afterflow() {
	if (registered_ && AfterflowServer::get_singleton() != nullptr) {
		AfterflowServer::get_singleton()->unregister_node(this);
	}
}

void Afterflow::set_use_server(bool p_v) {
	use_server = p_v;
	if (is_inside_tree()) {
		_notification(p_v ? NOTIFICATION_ENTER_TREE : NOTIFICATION_EXIT_TREE);
	}
}

void Afterflow::_bind_methods() {
	ClassDB::bind_method(D_METHOD("set_groups", "groups"), &Afterflow::set_groups);
	ClassDB::bind_method(D_METHOD("get_groups"), &Afterflow::get_groups);
	ClassDB::bind_method(D_METHOD("set_colliders", "colliders"), &Afterflow::set_colliders);
	ClassDB::bind_method(D_METHOD("get_colliders"), &Afterflow::get_colliders);
	ClassDB::bind_method(D_METHOD("set_substep_hz", "hz"), &Afterflow::set_substep_hz);
	ClassDB::bind_method(D_METHOD("get_substep_hz"), &Afterflow::get_substep_hz);
	ClassDB::bind_method(D_METHOD("set_max_substeps", "count"), &Afterflow::set_max_substeps);
	ClassDB::bind_method(D_METHOD("get_max_substeps"), &Afterflow::get_max_substeps);
	ClassDB::bind_method(D_METHOD("set_iterations", "count"), &Afterflow::set_iterations);
	ClassDB::bind_method(D_METHOD("get_iterations"), &Afterflow::get_iterations);
	ClassDB::bind_method(D_METHOD("set_gravity", "gravity"), &Afterflow::set_gravity);
	ClassDB::bind_method(D_METHOD("get_gravity"), &Afterflow::get_gravity);
	ClassDB::bind_method(D_METHOD("set_teleport_distance", "metres"), &Afterflow::set_teleport_distance);
	ClassDB::bind_method(D_METHOD("get_teleport_distance"), &Afterflow::get_teleport_distance);
	ClassDB::bind_method(D_METHOD("set_teleport_angle_degrees", "degrees"), &Afterflow::set_teleport_angle_degrees);
	ClassDB::bind_method(D_METHOD("get_teleport_angle_degrees"), &Afterflow::get_teleport_angle_degrees);
	ClassDB::bind_method(D_METHOD("set_teleport_mode", "mode"), &Afterflow::set_teleport_mode);
	ClassDB::bind_method(D_METHOD("get_teleport_mode"), &Afterflow::get_teleport_mode);
	ClassDB::bind_method(D_METHOD("set_extrapolate", "enabled"), &Afterflow::set_extrapolate);
	ClassDB::bind_method(D_METHOD("get_extrapolate"), &Afterflow::get_extrapolate);
	ClassDB::bind_method(D_METHOD("set_center_bone", "bone"), &Afterflow::set_center_bone);
	ClassDB::bind_method(D_METHOD("get_center_bone"), &Afterflow::get_center_bone);
	ClassDB::bind_method(D_METHOD("set_external_force", "acceleration"), &Afterflow::set_external_force);
	ClassDB::bind_method(D_METHOD("get_external_force"), &Afterflow::get_external_force);
	ClassDB::bind_method(D_METHOD("set_wind_velocity", "acceleration"), &Afterflow::set_wind_velocity);
	ClassDB::bind_method(D_METHOD("get_wind_velocity"), &Afterflow::get_wind_velocity);
	ClassDB::bind_method(D_METHOD("set_wind_turbulence", "value"), &Afterflow::set_wind_turbulence);
	ClassDB::bind_method(D_METHOD("get_wind_turbulence"), &Afterflow::get_wind_turbulence);
	ClassDB::bind_method(D_METHOD("set_wind_frequency", "hz"), &Afterflow::set_wind_frequency);
	ClassDB::bind_method(D_METHOD("get_wind_frequency"), &Afterflow::get_wind_frequency);
	ClassDB::bind_method(D_METHOD("set_use_wind_nodes", "enabled"), &Afterflow::set_use_wind_nodes);
	ClassDB::bind_method(D_METHOD("get_use_wind_nodes"), &Afterflow::get_use_wind_nodes);
	ClassDB::bind_method(D_METHOD("set_use_server", "enabled"), &Afterflow::set_use_server);
	ClassDB::bind_method(D_METHOD("get_use_server"), &Afterflow::get_use_server);
	ClassDB::bind_method(D_METHOD("set_lod_distance", "metres"), &Afterflow::set_lod_distance);
	ClassDB::bind_method(D_METHOD("get_lod_distance"), &Afterflow::get_lod_distance);
	ClassDB::bind_method(D_METHOD("set_sleep_distance", "metres"), &Afterflow::set_sleep_distance);
	ClassDB::bind_method(D_METHOD("get_sleep_distance"), &Afterflow::get_sleep_distance);
	ClassDB::bind_method(D_METHOD("set_sleep_off_screen", "enabled"), &Afterflow::set_sleep_off_screen);
	ClassDB::bind_method(D_METHOD("get_sleep_off_screen"), &Afterflow::get_sleep_off_screen);
	ClassDB::bind_method(D_METHOD("set_visibility_radius", "metres"), &Afterflow::set_visibility_radius);
	ClassDB::bind_method(D_METHOD("get_visibility_radius"), &Afterflow::get_visibility_radius);
	ClassDB::bind_method(D_METHOD("is_sleeping"), &Afterflow::is_sleeping);

	ClassDB::bind_method(D_METHOD("reset"), &Afterflow::reset);
	ClassDB::bind_method(D_METHOD("rebuild"), &Afterflow::rebuild);
	ClassDB::bind_method(D_METHOD("add_impulse", "velocity"), &Afterflow::add_impulse);
	ClassDB::bind_method(D_METHOD("transition_to", "preset", "seconds"), &Afterflow::transition_to, DEFVAL(0.3));
	ClassDB::bind_method(D_METHOD("set_group_influence", "group", "influence"), &Afterflow::set_group_influence);
	ClassDB::bind_method(D_METHOD("find_group", "name"), &Afterflow::find_group);
	ClassDB::bind_method(D_METHOD("get_chain_points"), &Afterflow::get_chain_points);
	ClassDB::bind_method(D_METHOD("get_chain_sim_points"), &Afterflow::get_chain_sim_points);
	ClassDB::bind_method(D_METHOD("get_chain_anim_points"), &Afterflow::get_chain_anim_points);
	ClassDB::bind_method(D_METHOD("get_chain_bone_names"), &Afterflow::get_chain_bone_names);
	ClassDB::bind_method(D_METHOD("get_chain_group_names"), &Afterflow::get_chain_group_names);
	ClassDB::bind_method(D_METHOD("get_debug_data"), &Afterflow::get_debug_data);
	ClassDB::bind_method(D_METHOD("get_stats"), &Afterflow::get_stats);

	ADD_PROPERTY(PropertyInfo(Variant::ARRAY, "groups", PROPERTY_HINT_TYPE_STRING, String::num_int64(Variant::OBJECT) + "/" + String::num_int64(PROPERTY_HINT_RESOURCE_TYPE) + ":AFGroup"), "set_groups", "get_groups");
	ADD_PROPERTY(PropertyInfo(Variant::ARRAY, "colliders", PROPERTY_HINT_TYPE_STRING, String::num_int64(Variant::OBJECT) + "/" + String::num_int64(PROPERTY_HINT_RESOURCE_TYPE) + ":AFCollider"), "set_colliders", "get_colliders");
	ADD_GROUP("Time", "");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "substep_hz", PROPERTY_HINT_RANGE, "30,1000,1,suffix:Hz"), "set_substep_hz", "get_substep_hz");
	ADD_PROPERTY(PropertyInfo(Variant::INT, "max_substeps", PROPERTY_HINT_RANGE, "1,64,1"), "set_max_substeps", "get_max_substeps");
	ADD_PROPERTY(PropertyInfo(Variant::INT, "iterations", PROPERTY_HINT_RANGE, "1,16,1"), "set_iterations", "get_iterations");
	ADD_PROPERTY(PropertyInfo(Variant::BOOL, "extrapolate"), "set_extrapolate", "get_extrapolate");
	ADD_GROUP("Forces", "");
	ADD_PROPERTY(PropertyInfo(Variant::VECTOR3, "gravity", PROPERTY_HINT_NONE, "suffix:m/s²"), "set_gravity", "get_gravity");
	ADD_PROPERTY(PropertyInfo(Variant::VECTOR3, "external_force", PROPERTY_HINT_NONE, "suffix:m/s²"), "set_external_force", "get_external_force");
	ADD_PROPERTY(PropertyInfo(Variant::VECTOR3, "wind_velocity", PROPERTY_HINT_NONE, "suffix:m/s²"), "set_wind_velocity", "get_wind_velocity");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "wind_turbulence", PROPERTY_HINT_RANGE, "0,1,0.01"), "set_wind_turbulence", "get_wind_turbulence");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "wind_frequency", PROPERTY_HINT_RANGE, "0,10,0.01,suffix:Hz"), "set_wind_frequency", "get_wind_frequency");
	ADD_PROPERTY(PropertyInfo(Variant::BOOL, "use_wind_nodes"), "set_use_wind_nodes", "get_use_wind_nodes");
	ADD_GROUP("Performance", "");
	ADD_PROPERTY(PropertyInfo(Variant::BOOL, "use_server"), "set_use_server", "get_use_server");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "lod_distance", PROPERTY_HINT_RANGE, "0,200,0.1,or_greater,suffix:m"), "set_lod_distance", "get_lod_distance");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "sleep_distance", PROPERTY_HINT_RANGE, "0,500,0.1,or_greater,suffix:m"), "set_sleep_distance", "get_sleep_distance");
	ADD_PROPERTY(PropertyInfo(Variant::BOOL, "sleep_off_screen"), "set_sleep_off_screen", "get_sleep_off_screen");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "visibility_radius", PROPERTY_HINT_RANGE, "0,10,0.01,or_greater,suffix:m"), "set_visibility_radius", "get_visibility_radius");
	ADD_GROUP("Root", "");
	ADD_PROPERTY(PropertyInfo(Variant::STRING, "center_bone"), "set_center_bone", "get_center_bone");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "teleport_distance", PROPERTY_HINT_RANGE, "0,100,0.01,or_greater,suffix:m"), "set_teleport_distance", "get_teleport_distance");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "teleport_angle_degrees", PROPERTY_HINT_RANGE, "0,180,0.1,suffix:deg"), "set_teleport_angle_degrees", "get_teleport_angle_degrees");
	ADD_PROPERTY(PropertyInfo(Variant::INT, "teleport_mode", PROPERTY_HINT_ENUM, "Reset,Keep"), "set_teleport_mode", "get_teleport_mode");

	BIND_ENUM_CONSTANT(TELEPORT_RESET);
	BIND_ENUM_CONSTANT(TELEPORT_KEEP);
	ADD_SIGNAL(MethodInfo("rebuilt"));
	ADD_SIGNAL(MethodInfo("teleported"));
}

void Afterflow::_notification(int p_what) {
	AfterflowServer *server = AfterflowServer::get_singleton();
	if (server == nullptr) {
		return;
	}
	if (p_what == NOTIFICATION_ENTER_TREE && use_server && !registered_) {
		server->register_node(this);
		registered_ = true;
	} else if (p_what == NOTIFICATION_EXIT_TREE && registered_) {
		server->unregister_node(this);
		registered_ = false;
	}
}

void Afterflow::_skeleton_changed(Skeleton3D *p_old, Skeleton3D *p_new) {
	(void)p_old;
	(void)p_new;
	dirty_ = true;
}

void Afterflow::set_groups(const TypedArray<AFGroup> &p_groups) {
	groups = p_groups;
	dirty_ = true;
}

void Afterflow::set_colliders(const TypedArray<AFCollider> &p_colliders) {
	colliders = p_colliders;
	dirty_ = true;
}

void Afterflow::set_substep_hz(float p_v) {
	substep_hz = std::max(1.0f, p_v);
}

void Afterflow::set_center_bone(const String &p_v) {
	center_bone = p_v;
	dirty_ = true;
}

void Afterflow::reset() {
	reset_requested_ = true;
	sys_.reset();
}

void Afterflow::rebuild() {
	dirty_ = true;
	_ensure_built();
}

void Afterflow::add_impulse(const Vector3 &p_velocity) {
	pending_impulse_ += p_velocity;
}

Ref<AFGroup> Afterflow::find_group(const String &p_name) const {
	for (int i = 0; i < groups.size(); i++) {
		const Ref<AFGroup> g = groups[i];
		if (g.is_valid() && g->group_name == p_name) {
			return g;
		}
	}
	return Ref<AFGroup>();
}

void Afterflow::set_group_influence(const String &p_group, float p_influence) {
	const Ref<AFGroup> g = find_group(p_group);
	if (g.is_valid()) {
		g->set_influence(p_influence);
	}
}

// ---------------------------------------------------------------------------------------------
// building

bool Afterflow::_find_chains(Skeleton3D *p_sk, const Ref<AFGroup> &p_group, std::vector<std::vector<int>> &r_chains, int &r_kind) const {
	r_chains.clear();
	const int n = p_sk->get_bone_count();
	Ref<RegEx> root_re;
	Ref<RegEx> member_re;
	if (!p_group->root_pattern.is_empty()) {
		root_re = RegEx::create_from_string(p_group->root_pattern);
		if (root_re.is_null() || !root_re->is_valid()) {
			UtilityFunctions::push_error("Afterflow: bad root_pattern in group ", p_group->group_name);
			return false;
		}
	}
	if (!p_group->member_pattern.is_empty()) {
		member_re = RegEx::create_from_string(p_group->member_pattern);
		if (member_re.is_null() || !member_re->is_valid()) {
			UtilityFunctions::push_error("Afterflow: bad member_pattern in group ", p_group->group_name);
			return false;
		}
	}
	auto matches = [](const Ref<RegEx> &re, const String &s) {
		return re.is_valid() && re->search(s).is_valid();
	};
	std::vector<int> roots;
	if (root_re.is_valid()) {
		for (int b = 0; b < n; b++) {
			if (!matches(root_re, p_sk->get_bone_name(b))) {
				continue;
			}
			const int parent = p_sk->get_bone_parent(b);
			if (parent >= 0) {
				const String pn = p_sk->get_bone_name(parent);
				if (member_re.is_valid() ? matches(member_re, pn) : matches(root_re, pn)) {
					continue;
				}
			}
			roots.push_back(b);
		}
	} else {
		for (int i = 0; i < p_group->root_bones.size(); i++) {
			const int b = p_sk->find_bone(p_group->root_bones[i]);
			if (b >= 0) {
				roots.push_back(b);
			}
		}
	}
	for (int root : roots) {
		std::vector<int> chain{ root };
		int cur = root;
		while (true) {
			const PackedInt32Array kids = p_sk->get_bone_children(cur);
			int next = -1;
			for (int i = 0; i < kids.size(); i++) {
				if (!member_re.is_valid() || matches(member_re, p_sk->get_bone_name(kids[i]))) {
					next = kids[i];
					break;
				}
			}
			if (next < 0) {
				break;
			}
			chain.push_back(next);
			cur = next;
		}
		r_chains.push_back(chain);
	}
	if (r_chains.empty()) {
		return false;
	}
	// order around the centre (azimuth about the skeleton's +Y), relative to the mean direction so an
	// open sheet (a cape behind the body) does not wrap in the middle
	std::vector<Vector3> pos;
	Vector3 centre;
	for (const auto &c : r_chains) {
		pos.push_back(p_sk->get_bone_global_rest(c[0]).origin);
		centre += pos.back();
	}
	centre /= float(pos.size());
	// the centre of a skirt is its anchor bone (the hips) rather than the mean, which a slit would move
	const int anchor = p_sk->get_bone_parent(r_chains[0][0]);
	if (anchor >= 0) {
		const Vector3 a = p_sk->get_bone_global_rest(anchor).origin;
		centre.x = a.x;
		centre.z = a.z;
	}
	Vector3 mean;
	std::vector<float> az(pos.size());
	for (size_t i = 0; i < pos.size(); i++) {
		const Vector3 r = pos[i] - centre;
		az[i] = std::atan2(float(r.x), float(r.z));
		mean += Vector3(r.x, 0, r.z).normalized();
	}
	const bool ringish = mean.length() < 0.35f * float(pos.size());
	const float ref = ringish ? 0.0f : std::atan2(float(mean.x), float(mean.z));
	std::vector<float> key(pos.size());
	for (size_t i = 0; i < pos.size(); i++) {
		float a = az[i] - ref;
		while (a <= -float(Math::PI)) {
			a += float(Math::TAU);
		}
		while (a > float(Math::PI)) {
			a -= float(Math::TAU);
		}
		key[i] = ringish ? (a < -1e-4f ? a + float(Math::TAU) : a) : a;
	}
	std::vector<size_t> order(pos.size());
	for (size_t i = 0; i < order.size(); i++) {
		order[i] = i;
	}
	if (p_group->order_by_angle) {
		std::stable_sort(order.begin(), order.end(), [&](size_t a, size_t b) { return key[a] < key[b]; });
	} else {
		std::stable_sort(order.begin(), order.end(), [&](size_t a, size_t b) {
			return String(p_sk->get_bone_name(r_chains[a][0])) < String(p_sk->get_bone_name(r_chains[b][0]));
		});
	}
	std::vector<std::vector<int>> sorted;
	std::vector<float> sorted_az;
	for (size_t i : order) {
		sorted.push_back(r_chains[i]);
		sorted_az.push_back(az[i]);
	}
	r_chains.swap(sorted);
	// kind
	r_kind = int(p_group->kind);
	if (p_group->kind == AFGroup::KIND_AUTO) {
		if (r_chains.size() < 2) {
			r_kind = AFGroup::KIND_CHAINS;
		} else {
			std::vector<float> s = sorted_az;
			std::sort(s.begin(), s.end());
			float gap = s.front() + float(Math::TAU) - s.back();
			for (size_t i = 1; i < s.size(); i++) {
				gap = std::max(gap, s[i] - s[i - 1]);
			}
			r_kind = gap < float(Math::TAU) / 3.0f ? AFGroup::KIND_RING : AFGroup::KIND_SHEET;
		}
	}
	return true;
}

void Afterflow::_sample_profile(const GroupMap &p_map, const Ref<AFProfile> &p_profile, std::vector<af::ParticleParams> &r_params, af::GroupSettings &r_settings) const {
	Ref<AFProfile> pr = p_profile;
	if (pr.is_null()) {
		pr.instantiate();
	}
	r_params.clear();
	for (int ci : p_map.chains) {
		const ChainMap &cm = chains_[ci];
		const int nb = int(cm.bones.size());
		const int sub = std::max(1, sys_.chain_subdivisions(cm.core_chain));
		const int np = sys_.chain_particle_count(cm.core_chain);
		const bool mesh = np == nb; // cloth mesh: the bone heads only, the last one is the hem
		for (int jj = 0; jj < np; jj++) {
			const float jf = float(jj) / float(sub); // position along the chain in joints
			const float t = mesh ? (np > 1 ? float(jj) / float(np - 1) : 1.0f) : (nb > 1 ? std::max(0.0f, jf - 1.0f) / float(nb - 1) : 1.0f);
			af::ParticleParams pp;
			const float mass = AFProfile::sample(pr->mass_curve, pr->mass, t);
			pp.inv_mass = mass > 1e-6f ? 1.0f / mass : 1.0f;
			pp.radius = AFProfile::sample(pr->radius_curve, pr->radius, t) * scale_;
			pp.drag = AFProfile::sample(pr->drag_curve, pr->drag, t);
			pp.stiffness = AFProfile::sample(pr->stiffness_curve, pr->stiffness, t);
			pp.angle_limit = AFProfile::sample(pr->angle_limit_curve, pr->angle_limit_degrees, t) * float(Math::PI / 180.0);
			pp.tether = AFProfile::sample(pr->tether_curve, pr->tether, t) * scale_;
			pp.backstop = pr->backstop < 0.0f ? -1.0f : AFProfile::sample(pr->backstop_curve, pr->backstop, t) * scale_;
			pp.gravity_scale = AFProfile::sample(pr->gravity_curve, pr->gravity_scale, t);
			pp.wind_scale = AFProfile::sample(pr->wind_curve, pr->wind_scale, t);
			pp.weight = AFProfile::sample(pr->weight_curve, pr->weight, t);
			pp.friction = pr->friction;
			r_params.push_back(pp);
		}
	}
	r_settings.stretch_compliance = pr->stretch_compliance;
	r_settings.max_stretch = pr->max_stretch;
	r_settings.link_compliance = pr->link_compliance;
	r_settings.link_max_stretch = pr->link_max_stretch;
	r_settings.link_max_compress = pr->link_max_compress;
	r_settings.diagonal_compliance = pr->diagonal_compliance;
	r_settings.bend_compliance = pr->bend_compliance;
	r_settings.compress_compliance = pr->compress_compliance;
	r_settings.tether_slack = pr->tether_slack;
	r_settings.hoop_stretch = pr->hoop_stretch;
	r_settings.shear_range = pr->shear_range;
	r_settings.cloth_damping = pr->cloth_damping;
	r_settings.hang_reference = pr->hang_reference;
	r_settings.top_length = pr->top_length;
	r_settings.top_max_stretch = pr->top_max_stretch;
	r_settings.gravity_falloff = pr->gravity_falloff;
	r_settings.follow_move = pr->follow_move;
	r_settings.follow_rotate = pr->follow_rotate;
	r_settings.max_move_speed = pr->max_move_speed * scale_;
	r_settings.max_rotate_speed = pr->max_rotate_speed_degrees * float(Math::PI / 180.0);
	r_settings.max_particle_speed = pr->max_particle_speed * scale_;
	r_settings.twist_to_surface = pr->twist_to_surface;
}

static void push_params(af::System &sys, const std::vector<int> &chains, const std::vector<int> &core_chain_of, const std::vector<af::ParticleParams> &params) {
	size_t k = 0;
	for (int ci : chains) {
		const int cc = core_chain_of[ci];
		const int fp = sys.chain_first_particle(cc);
		const int n = sys.chain_particle_count(cc);
		for (int j = 0; j < n && k < params.size(); j++, k++) {
			sys.params(fp + j) = params[k];
		}
	}
}

void Afterflow::_apply_profile(GroupMap &p_map) {
	std::vector<af::ParticleParams> params;
	af::GroupSettings gs = sys_.group(p_map.core_group);
	_sample_profile(p_map, p_map.active, params, gs);
	std::vector<int> core_of(chains_.size());
	for (size_t i = 0; i < chains_.size(); i++) {
		core_of[i] = chains_[i].core_chain;
	}
	push_params(sys_, p_map.chains, core_of, params);
	lerp_dynamics(sys_.group(p_map.core_group), gs, gs, 0.0f);
	p_map.profile_version = p_map.active.is_valid() ? p_map.active->version : 0;
}

void Afterflow::_ensure_built() {
	Skeleton3D *sk = get_skeleton();
	if (sk == nullptr) {
		built_ = false;
		return;
	}
	if (!dirty_) {
		for (const GroupMap &m : maps_) {
			if (m.group.is_valid() && m.group->structure_version != m.structure_version) {
				dirty_ = true;
				break;
			}
		}
		if (!dirty_) {
			int valid_groups = 0;
			for (int i = 0; i < groups.size(); i++) {
				const Ref<AFGroup> g = groups[i];
				valid_groups += (g.is_valid() && g->enabled) ? 1 : 0;
			}
			int built_groups = 0;
			for (const GroupMap &m : maps_) {
				built_groups += m.group.is_valid() ? 1 : 0;
			}
			if (valid_groups != built_groups) {
				dirty_ = true;
			}
		}
	}
	if (!dirty_) {
		return;
	}
	dirty_ = false;
	built_ = false;
	sys_.clear();
	maps_.clear();
	chains_.clear();
	collider_bones_.clear();
	collider_refs_.clear();
	const Transform3D G = sk->get_global_transform();
	scale_ = 1.0f; // lengths are read in world space; profile lengths are in metres of the skeleton
	scale_ = float(G.basis.get_scale().x);
	if (!(scale_ > 1e-6f)) {
		scale_ = 1.0f;
	}
	center_bone_index_ = center_bone.is_empty() ? -1 : sk->find_bone(center_bone);

	for (int gi = 0; gi < groups.size(); gi++) {
		const Ref<AFGroup> g = groups[gi];
		if (g.is_null() || !g->enabled) {
			continue;
		}
		std::vector<std::vector<int>> found;
		int kind = AFGroup::KIND_CHAINS;
		if (!_find_chains(sk, g, found, kind)) {
			UtilityFunctions::push_warning("Afterflow: group '", g->group_name, "' found no chains");
			GroupMap m;
			m.group = g;
			m.structure_version = g->structure_version;
			maps_.push_back(m);
			continue;
		}
		GroupMap m;
		m.group = g;
		m.active = g->profile;
		m.structure_version = g->structure_version;
		af::GroupSettings gs;
		gs.kind = kind == AFGroup::KIND_RING ? af::GroupKind::Ring : (kind == AFGroup::KIND_SHEET ? af::GroupKind::Sheet : af::GroupKind::Chains);
		gs.link_diagonal = g->link_diagonal;
		gs.edge_collision = g->edge_collision;
		gs.self_collision = g->self_collision;
		gs.collision_mask = g->collision_mask;
		gs.mutual_layer = g->mutual_layer;
		gs.influence = g->influence;
		gs.cloth_mesh = g->cloth_mesh && gs.kind != af::GroupKind::Chains;
		gs.cloth_passes = g->cloth_passes;
		gs.substeps = g->substeps;
		gs.max_push_speed = g->max_push_speed;
		m.core_group = sys_.add_group(gs);
		m.backstop_bone = g->backstop_bone.is_empty() ? sk->get_bone_parent(found[0][0]) : sk->find_bone(g->backstop_bone);
		gs.backstop_enabled = m.backstop_bone >= 0;
		sys_.group(m.core_group).backstop_enabled = gs.backstop_enabled;
		for (const auto &bones : found) {
			ChainMap cm;
			cm.bones = bones;
			cm.parent = sk->get_bone_parent(bones[0]);
			cm.map = int(maps_.size());
			if (g->end_length > 0.0f) {
				cm.end_length = g->end_length;
			} else if (bones.size() >= 2) {
				cm.end_length = float(sk->get_bone_rest(bones.back()).origin.length());
			} else {
				cm.end_length = 0.1f;
			}
			cm.core_chain = sys_.add_chain(m.core_group, int(bones.size()), kind == AFGroup::KIND_CHAINS ? 1 : std::max(1, g->collision_subdivisions));
			if (gs.cloth_mesh) {
				sys_.chain_tip_length(cm.core_chain) = cm.end_length; // the hem beyond the last bone head takes part in the contacts
			}
			m.chains.push_back(int(chains_.size()));
			chains_.push_back(cm);
		}
		_build_sync(sk, m);
		maps_.push_back(m);
	}
	for (int i = 0; i < colliders.size(); i++) {
		const Ref<AFCollider> c = colliders[i];
		if (c.is_null()) {
			continue;
		}
		af::ColliderDesc d;
		sys_.add_collider(d);
		collider_refs_.push_back(c);
		collider_bones_.push_back(c->bone.is_empty() ? -1 : sk->find_bone(c->bone));
	}
	// layering by group name
	for (const GroupMap &m : maps_) {
		if (m.core_group < 0 || m.group->outside_of.is_empty()) {
			continue;
		}
		uint32_t mask = 0;
		for (int k = 0; k < m.group->outside_of.size(); k++) {
			bool found_group = false;
			for (const GroupMap &o : maps_) {
				if (o.core_group >= 0 && o.core_group < 32 && &o != &m && o.group->group_name == m.group->outside_of[k]) {
					mask |= 1u << o.core_group;
					found_group = true;
				}
			}
			if (!found_group) {
				UtilityFunctions::push_warning("Afterflow: group '", m.group->group_name, "' lies over '", m.group->outside_of[k], "', which is not a group with chains");
			}
		}
		sys_.group(m.core_group).outside_groups = mask;
	}
	sys_.finalize();
	// the chain lattice at rest, for the links' rest distances
	{
		const Transform3D G = sk->get_global_transform();
		for (const ChainMap &cm : chains_) {
			Transform3D T;
			for (size_t k = 0; k < cm.bones.size(); k++) {
				T = sk->get_bone_global_rest(cm.bones[k]);
				sys_.bind_position(sys_.chain_joint(cm.core_chain, int(k))) = to_sm(G.xform(T.origin));
			}
			if (sys_.chain_particle_count(cm.core_chain) > int(cm.bones.size())) {
				sys_.bind_position(sys_.chain_joint(cm.core_chain, int(cm.bones.size()))) = to_sm(G.xform(T.xform(Vector3(0, cm.end_length, 0))));
			}
		}
		sys_.set_bind_valid(true);
	}
	for (GroupMap &m : maps_) {
		if (m.core_group >= 0) {
			_apply_profile(m);
		}
	}
	built_ = true;
	emit_signal("rebuilt");
}

// Leg sync weights: per joint, the share of each sync bone's motion its target follows. Around the
// group's centre (mean of the chain roots, rest pose, square to the mean chain direction), a chain
// gets 1 - angle / spread from a bone at that angle; along the chain it grows from 0 at the root to
// 1 at the tip.
void Afterflow::_build_sync(Skeleton3D *p_sk, GroupMap &p_map) {
	p_map.sync_bones.clear();
	p_map.sync_rest_rel.clear();
	const Ref<AFGroup> &g = p_map.group;
	if (g.is_null() || g->sync_bones.is_empty() || p_map.chains.empty()) {
		return;
	}
	p_map.sync_anchor = chains_[p_map.chains[0]].parent;
	if (p_map.sync_anchor < 0) {
		return;
	}
	const Transform3D anchor_rest = p_sk->get_bone_global_rest(p_map.sync_anchor);
	for (int i = 0; i < g->sync_bones.size() && i < 8; i++) {
		const int b = p_sk->find_bone(g->sync_bones[i]);
		if (b < 0) {
			UtilityFunctions::push_warning("Afterflow: sync bone '", g->sync_bones[i], "' not found");
			continue;
		}
		p_map.sync_bones.push_back(b);
		p_map.sync_rest_rel.push_back(anchor_rest.affine_inverse() * p_sk->get_bone_global_rest(b));
	}
	const int ns = int(p_map.sync_bones.size());
	Vector3 centre, down;
	for (int ci : p_map.chains) {
		const ChainMap &cm = chains_[ci];
		const Vector3 r0 = p_sk->get_bone_global_rest(cm.bones[0]).origin;
		centre += r0;
		const Transform3D last = p_sk->get_bone_global_rest(cm.bones.back());
		down += last.xform(Vector3(0, cm.end_length, 0)) - r0;
	}
	centre /= float(p_map.chains.size());
	down = down.length_squared() > 1e-12f ? down.normalized() : Vector3(0, -1, 0);
	auto around = [&](const Vector3 &p) {
		Vector3 d = p - centre;
		d -= down * d.dot(down);
		return d.length_squared() > 1e-12f ? d.normalized() : Vector3();
	};
	const float spread = std::max(1.0f, g->sync_spread_degrees) * float(Math::PI / 180.0);
	for (int ci : p_map.chains) {
		ChainMap &cm = chains_[ci];
		const int nj = int(cm.bones.size()) + 1;
		cm.sync_w.assign(size_t(nj * ns), 0.0f);
		const Vector3 dc = around(p_sk->get_bone_global_rest(cm.bones[0]).origin);
		for (int k = 0; k < ns; k++) {
			const Vector3 db = around(p_sk->get_bone_global_rest(p_map.sync_bones[k]).origin);
			const float ang = (dc.length_squared() > 0.0f && db.length_squared() > 0.0f) ? dc.angle_to(db) : float(Math::PI);
			const float side = std::max(0.0f, 1.0f - ang / spread);
			for (int j = 0; j < nj; j++) {
				cm.sync_w[size_t(j * ns + k)] = side * float(j) / float(nj - 1);
			}
		}
	}
}

// ---------------------------------------------------------------------------------------------
// per frame

af::Xform Afterflow::_root_world(Skeleton3D *p_sk) const {
	const Transform3D G = p_sk->get_global_transform();
	if (center_bone_index_ >= 0) {
		return to_sm(G * p_sk->get_bone_global_pose(center_bone_index_));
	}
	return to_sm(G);
}

void Afterflow::_read_inputs(Skeleton3D *p_sk) {
	const Transform3D G = p_sk->get_global_transform();
	const Quaternion gq = G.basis.orthonormalized().get_quaternion();
	for (const ChainMap &cm : chains_) {
		const int cc = cm.core_chain;
		const int fb = sys_.chain_first_bone(cc);
		Transform3D T;
		for (size_t k = 0; k < cm.bones.size(); k++) {
			T = p_sk->get_bone_global_pose(cm.bones[k]);
			sys_.anim_position(sys_.chain_joint(cc, int(k))) = to_sm(G.xform(T.origin));
			sys_.anim_rotation(fb + int(k)) = to_sm(gq * T.basis.orthonormalized().get_quaternion());
		}
		const bool mesh = sys_.chain_particle_count(cc) == int(cm.bones.size());
		if (!mesh) {
			sys_.anim_position(sys_.chain_joint(cc, int(cm.bones.size()))) = to_sm(G.xform(T.xform(Vector3(0, cm.end_length, 0))));
		}
		const GroupMap &m = maps_[cm.map];
		const int ns = int(m.sync_bones.size());
		const float strength = m.group.is_valid() ? m.group->sync_strength : 0.0f;
		if (ns > 0 && strength > 0.0f) {
			// each sync bone's motion beyond what it would do fixed to the anchor, in world space
			const Transform3D A = p_sk->get_bone_global_pose(m.sync_anchor);
			Transform3D D[8];
			for (int k = 0; k < ns && k < 8; k++) {
				const Transform3D Tk = p_sk->get_bone_global_pose(m.sync_bones[k]);
				D[k] = G * Tk * (A * m.sync_rest_rel[k]).affine_inverse() * G.affine_inverse();
			}
			Vector3 before[64];
			const int nj = std::min(int(cm.bones.size()) + (mesh ? 0 : 1), 64);
			for (int j = 0; j < nj; j++) {
				before[j] = to_gd(sys_.anim_position(sys_.chain_joint(cc, j)));
			}
			// the joints move with the legs; each segment keeps its length (a chain that the sync
			// stretched would carry the stretch into the bones and pull neighbouring chains apart)
			Vector3 prev = before[0];
			for (int j = 1; j < nj; j++) {
				const Vector3 x = before[j];
				Vector3 moved = x;
				for (int k = 0; k < ns && k < 8; k++) {
					const float w = strength * cm.sync_w[size_t(j * ns + k)];
					if (w > 0.0f) {
						moved += (D[k].xform(x) - x) * w;
					}
				}
				const float len = (x - before[j - 1]).length();
				const Vector3 dir = moved - prev;
				if (dir.length_squared() > 1e-12f) {
					moved = prev + dir.normalized() * len;
				}
				sys_.anim_position(sys_.chain_joint(cc, j)) = to_sm(moved);
				prev = moved;
			}
			// each bone turned the least to point at its moved child, so bones and joints agree
			for (int j = 0; j + 1 < nj; j++) {
				const Vector3 a = before[j + 1] - before[j];
				const Vector3 b = to_gd(sys_.anim_position(sys_.chain_joint(cc, j + 1))) - to_gd(sys_.anim_position(sys_.chain_joint(cc, j)));
				if (a.length_squared() < 1e-12f || b.length_squared() < 1e-12f) {
					continue;
				}
				const Quaternion turn(a.normalized(), b.normalized());
				af::Quat &q = sys_.anim_rotation(fb + j);
				q = to_sm((turn * to_gd(q)).normalized());
			}
		}
	}
	for (size_t i = 0; i < collider_refs_.size(); i++) {
		const Ref<AFCollider> &c = collider_refs_[i];
		af::ColliderDesc &d = sys_.collider(int(i));
		const int b = c->bone.is_empty() ? -1 : (collider_bones_[i] >= 0 && String(p_sk->get_bone_name(collider_bones_[i])) == c->bone ? collider_bones_[i] : p_sk->find_bone(c->bone));
		collider_bones_[i] = b;
		d.enabled = c->enabled && (c->bone.is_empty() || b >= 0);
		d.shape = af::ColliderShape(int(c->shape));
		d.radius_a = c->radius * scale_;
		d.radius_b = (c->radius_end >= 0.0f ? c->radius_end : c->radius) * scale_;
		d.half_height = std::max(0.0f, c->height * 0.5f - std::max(c->radius, c->radius_end)) * scale_;
		d.half_extents = to_sm(c->size * 0.5f * scale_);
		d.layer = c->layer;
		d.cloth_side = af::ClothSide(int(c->cloth_side));
		const Transform3D T = b >= 0 ? p_sk->get_bone_global_pose(b) : Transform3D();
		sys_.collider_transform(int(i)) = to_sm(G * T * c->offset);
	}
	for (const GroupMap &m : maps_) {
		if (m.core_group < 0) {
			continue;
		}
		const Transform3D T = m.backstop_bone >= 0 ? p_sk->get_bone_global_pose(m.backstop_bone) : Transform3D();
		sys_.backstop_frame(m.core_group) = to_sm(G * T);
		af::GroupSettings &gs = sys_.group(m.core_group);
		gs.influence = m.group->influence;
		gs.edge_collision = m.group->edge_collision;
		gs.self_collision = m.group->self_collision;
		gs.collision_mask = m.group->collision_mask;
		gs.mutual_layer = m.group->mutual_layer;
	}
	sys_.root_transform() = _root_world(p_sk);
	// wind: own value plus AFWind nodes in range of the skeleton
	Vector3 wind = wind_velocity;
	float turb = wind_turbulence;
	float freq = wind_frequency;
	if (use_wind_nodes && is_inside_tree()) {
		const TypedArray<Node> nodes = get_tree()->get_nodes_in_group(AFWind::kGroup);
		for (int i = 0; i < nodes.size(); i++) {
			const AFWind *w = Object::cast_to<AFWind>(nodes[i]);
			if (w == nullptr) {
				continue;
			}
			const Vector3 v = w->get_wind_at(G.origin);
			if (v.length_squared() > 0.0f) {
				wind += v;
				turb = std::max(turb, w->turbulence);
				freq = w->frequency;
			}
		}
	}
	sys_.wind().velocity = to_sm(wind);
	sys_.wind().turbulence = turb;
	sys_.wind().frequency = freq;
	sys_.external_acceleration() = to_sm(external_force);
	af::SystemSettings &ss = sys_.settings();
	ss.step = 1.0f / substep_hz;
	ss.max_substeps = std::max(1, max_substeps);
	ss.iterations = std::max(1, iterations);
	ss.gravity = to_sm(gravity);
	ss.teleport_distance = teleport_distance;
	ss.teleport_angle = teleport_angle_degrees * float(Math::PI / 180.0);
	ss.teleport_mode = teleport_mode == TELEPORT_KEEP ? af::TeleportMode::Keep : af::TeleportMode::Reset;
	ss.extrapolate = extrapolate;
}

void Afterflow::_write_outputs(Skeleton3D *p_sk) {
	const Transform3D G = p_sk->get_global_transform();
	const Quaternion ginv = G.basis.orthonormalized().get_quaternion().inverse();
	const Transform3D Ginv = G.affine_inverse();
	for (const ChainMap &cm : chains_) {
		const int fb = sys_.chain_first_bone(cm.core_chain);
		if (sys_.chain_particle_count(cm.core_chain) == int(cm.bones.size())) {
			// cloth mesh: every bone on its particle, turned with the surface
			const int fp = sys_.chain_first_particle(cm.core_chain);
			Transform3D parent = cm.parent >= 0 ? p_sk->get_bone_global_pose(cm.parent) : Transform3D();
			for (size_t k = 0; k < cm.bones.size(); k++) {
				const Quaternion q = (ginv * to_gd(sys_.output_rotation(fb + int(k)))).normalized();
				const Transform3D T(Basis(q), Ginv.xform(to_gd(sys_.output_position(fp + int(k)))));
				const Transform3D local = parent.affine_inverse() * T;
				p_sk->set_bone_pose_position(cm.bones[k], local.origin);
				p_sk->set_bone_pose_rotation(cm.bones[k], local.basis.get_rotation_quaternion());
				parent = T;
			}
			continue;
		}
		Quaternion prev = cm.parent >= 0 ? p_sk->get_bone_global_pose(cm.parent).basis.orthonormalized().get_quaternion() : Quaternion();
		for (size_t k = 0; k < cm.bones.size(); k++) {
			const Quaternion q = (ginv * to_gd(sys_.output_rotation(fb + int(k)))).normalized();
			p_sk->set_bone_pose_rotation(cm.bones[k], (prev.inverse() * q).normalized());
			prev = q;
		}
	}
}

void Afterflow::_update_blend(GroupMap &p_map, float p_delta) {
	if (p_map.target.is_null() && p_map.blend_length <= 0.0f) {
		return;
	}
	p_map.blend_time += p_delta;
	const float u = p_map.blend_length > 0.0f ? std::min(1.0f, p_map.blend_time / p_map.blend_length) : 1.0f;
	const float s = u * u * (3.0f - 2.0f * u);
	std::vector<af::ParticleParams> to;
	af::GroupSettings to_settings = sys_.group(p_map.core_group);
	_sample_profile(p_map, p_map.target, to, to_settings);
	std::vector<af::ParticleParams> mixed(to.size());
	for (size_t i = 0; i < to.size(); i++) {
		mixed[i] = i < p_map.from_params.size() ? lerp_params(p_map.from_params[i], to[i], s) : to[i];
	}
	std::vector<int> core_of(chains_.size());
	for (size_t i = 0; i < chains_.size(); i++) {
		core_of[i] = chains_[i].core_chain;
	}
	push_params(sys_, p_map.chains, core_of, mixed);
	lerp_dynamics(sys_.group(p_map.core_group), p_map.from_settings, to_settings, s);
	if (u >= 1.0f) {
		p_map.active = p_map.target;
		p_map.target = Ref<AFProfile>();
		p_map.blend_length = 0.0f;
		p_map.profile_version = p_map.active.is_valid() ? p_map.active->version : 0;
	}
}

void Afterflow::transition_to(const Ref<AFPreset> &p_preset, float p_seconds) {
	_ensure_built();
	for (GroupMap &m : maps_) {
		if (m.core_group < 0) {
			continue;
		}
		Ref<AFProfile> target = p_preset.is_valid() ? p_preset->get_profile(m.group->group_name) : Ref<AFProfile>();
		if (target.is_null()) {
			target = m.group->profile;
		}
		if (target.is_null()) {
			target.instantiate();
		}
		m.from_params.clear();
		for (int ci : m.chains) {
			const int cc = chains_[ci].core_chain;
			const int fp = sys_.chain_first_particle(cc);
			for (int j = 0; j < sys_.chain_particle_count(cc); j++) {
				m.from_params.push_back(sys_.params(fp + j));
			}
		}
		m.from_settings = sys_.group(m.core_group);
		m.target = target;
		m.blend_time = 0.0f;
		m.blend_length = std::max(0.0f, p_seconds);
		if (p_seconds <= 0.0f) {
			m.blend_length = 0.0f;
			_update_blend(m, 0.0f);
		}
	}
}

// Main thread: everything that touches Godot before the solve. Returns false when there is nothing to
// solve this frame (no skeleton, inactive, asleep).
bool Afterflow::_batch_prepare(double p_delta) {
	Skeleton3D *sk = get_skeleton();
	if (sk == nullptr || !is_active() || !is_inside_tree()) {
		return false;
	}
	_ensure_built();
	if (!built_ || sys_.particle_count() == 0) {
		return false;
	}
	// distance and view: sleep (the animation shows) and start again from the animated pose
	float step_scale = 1.0f;
	if (lod_distance > 0.0f || sleep_distance > 0.0f || sleep_off_screen) {
		Viewport *vp = get_viewport();
		Camera3D *cam = vp != nullptr ? vp->get_camera_3d() : nullptr;
		if (cam != nullptr) {
			const Vector3 at = sk->get_global_transform().origin;
			const float dist = cam->get_global_transform().origin.distance_to(at);
			bool asleep = sleep_distance > 0.0f && dist > sleep_distance;
			if (sleep_off_screen && !asleep) {
				// the centre or any corner of a box of visibility_radius around it in view
				bool seen = cam->is_position_in_frustum(at);
				for (int k = 0; k < 8 && !seen; k++) {
					const Vector3 c = at + Vector3(k & 1 ? 1.0f : -1.0f, k & 2 ? 1.0f : -1.0f, k & 4 ? 1.0f : -1.0f) * visibility_radius;
					seen = cam->is_position_in_frustum(c);
				}
				asleep = !seen;
			}
			if (asleep) {
				sleeping_ = true;
				return false;
			}
			if (lod_distance > 0.0f && dist > lod_distance) {
				step_scale = 2.0f;
			}
		}
	}
	if (sleeping_) {
		sleeping_ = false;
		reset_requested_ = true; // back in view: from the animated pose, not from where it fell asleep
	}
	for (GroupMap &m : maps_) {
		if (m.core_group < 0) {
			continue;
		}
		if (m.target.is_valid()) {
			_update_blend(m, float(p_delta));
		} else if (m.active != m.group->profile && m.blend_length <= 0.0f && m.active.is_null()) {
			m.active = m.group->profile;
			_apply_profile(m);
		} else if (m.active.is_valid() && m.active->version != m.profile_version) {
			_apply_profile(m);
		}
	}
	const double t0 = now_usec();
	_read_inputs(sk);
	sys_.settings().step *= step_scale;
	if (pending_impulse_.length_squared() > 0.0f) {
		sys_.add_velocity(to_sm(pending_impulse_));
		pending_impulse_ = Vector3();
	}
	if (reset_requested_) {
		sys_.reset();
		reset_requested_ = false;
	}
	last_read_usec_ = now_usec() - t0;
	pending_delta_ = p_delta;
	return true;
}

// Any thread: the solve itself (core only).
void Afterflow::_batch_solve() {
	const double t0 = now_usec();
	sys_.advance(float(pending_delta_));
	last_solve_usec_ = now_usec() - t0;
}

void Afterflow::_process_modification_with_delta(double p_delta) {
	Skeleton3D *sk = get_skeleton();
	if (sk == nullptr) {
		return;
	}
	AfterflowServer *server = AfterflowServer::get_singleton();
	AfterflowServer::Result r = AfterflowServer::NOT_HANDLED;
	if (server != nullptr && use_server && registered_) {
		r = server->solve_frame(this, p_delta);
	}
	if (r == AfterflowServer::SKIPPED) {
		return;
	}
	if (r == AfterflowServer::NOT_HANDLED) {
		if (!_batch_prepare(p_delta)) {
			return;
		}
		_batch_solve();
	}
	const double t0 = now_usec();
	_write_outputs(sk);
	last_write_usec_ = now_usec() - t0;
	frames_++;
	if (sys_.stats().teleported) {
		emit_signal("teleported");
	}
}

// ---------------------------------------------------------------------------------------------
// queries

Array Afterflow::get_chain_points() const {
	Array out;
	for (const ChainMap &cm : chains_) {
		PackedVector3Array pts;
		const int fp = sys_.chain_first_particle(cm.core_chain);
		for (int j = 0; j < sys_.chain_particle_count(cm.core_chain); j++) {
			pts.push_back(to_gd(sys_.output_position(fp + j)));
		}
		out.push_back(pts);
	}
	return out;
}

Array Afterflow::get_chain_sim_points() const {
	Array out;
	for (const ChainMap &cm : chains_) {
		PackedVector3Array pts;
		const int fp = sys_.chain_first_particle(cm.core_chain);
		for (int j = 0; j < sys_.chain_particle_count(cm.core_chain); j++) {
			pts.push_back(to_gd(sys_.position(fp + j)));
		}
		out.push_back(pts);
	}
	return out;
}

Array Afterflow::get_chain_anim_points() const {
	Array out;
	for (const ChainMap &cm : chains_) {
		PackedVector3Array pts;
		const int fp = sys_.chain_first_particle(cm.core_chain);
		for (int j = 0; j < sys_.chain_particle_count(cm.core_chain); j++) {
			pts.push_back(to_gd(const_cast<af::System &>(sys_).anim_position(fp + j)));
		}
		out.push_back(pts);
	}
	return out;
}

Array Afterflow::get_chain_bone_names() const {
	Array out;
	Skeleton3D *sk = get_skeleton();
	for (const ChainMap &cm : chains_) {
		PackedStringArray names;
		for (int b : cm.bones) {
			names.push_back(sk != nullptr ? sk->get_bone_name(b) : String::num_int64(b));
		}
		out.push_back(names);
	}
	return out;
}

PackedStringArray Afterflow::get_chain_group_names() const {
	PackedStringArray out;
	for (const ChainMap &cm : chains_) {
		out.push_back(maps_[cm.map].group->group_name);
	}
	return out;
}

Dictionary Afterflow::get_debug_data() const {
	Dictionary d;
	PackedVector3Array particles;
	PackedFloat32Array radii;
	PackedInt32Array chains;
	PackedInt32Array chain_kinds; // per chain: 0 chains (hair), 1 ring (skirt), 2 sheet (cape)
	for (const ChainMap &cm : chains_) {
		const int fp = sys_.chain_first_particle(cm.core_chain);
		const int n = sys_.chain_particle_count(cm.core_chain);
		chains.push_back(particles.size());
		chains.push_back(n);
		const af::GroupKind k = const_cast<af::System &>(sys_).group(maps_[cm.map].core_group).kind;
		chain_kinds.push_back(k == af::GroupKind::Ring ? 1 : (k == af::GroupKind::Sheet ? 2 : 0));
		for (int j = 0; j < n; j++) {
			particles.push_back(to_gd(sys_.output_position(fp + j)));
			radii.push_back(const_cast<af::System &>(sys_).params(fp + j).radius);
		}
	}
	PackedInt32Array links;
	PackedByteArray diagonal;
	for (int i = 0; i < sys_.link_count(); i++) {
		int a, b;
		bool diag;
		sys_.link(i, a, b, diag);
		links.push_back(a);
		links.push_back(b);
		diagonal.push_back(diag ? 1 : 0);
	}
	Array cols;
	for (size_t i = 0; i < collider_refs_.size(); i++) {
		const af::Xform x = const_cast<af::System &>(sys_).collider_transform(int(i));
		const af::ColliderDesc &cd = const_cast<af::System &>(sys_).collider(int(i));
		Dictionary c;
		c["shape"] = int(cd.shape);
		c["transform"] = Transform3D(Basis(to_gd(x.rot)), to_gd(x.pos));
		c["radius"] = cd.radius_a;
		c["radius_end"] = cd.radius_b;
		c["half_height"] = cd.half_height;
		c["half_extents"] = to_gd(cd.half_extents);
		c["enabled"] = cd.enabled;
		c["layer"] = int64_t(cd.layer);
		cols.push_back(c);
	}
	d["particles"] = particles;
	d["radii"] = radii;
	d["chains"] = chains;
	d["chain_kinds"] = chain_kinds;
	d["links"] = links;
	d["diagonal"] = diagonal;
	d["colliders"] = cols;
	return d;
}

Dictionary Afterflow::get_stats() const {
	Dictionary d;
	d["built"] = built_;
	d["groups"] = int(maps_.size());
	d["chains"] = int(chains_.size());
	d["particles"] = sys_.particle_count();
	d["bones"] = sys_.bone_count();
	d["links"] = sys_.link_count();
	d["colliders"] = sys_.collider_count();
	d["substeps"] = sys_.stats().substeps;
	d["contacts"] = sys_.stats().contacts;
	d["point_tests"] = sys_.stats().point_tests;
	d["edge_tests"] = sys_.stats().edge_tests;
	d["teleported"] = sys_.stats().teleported;
	d["reset"] = sys_.stats().reset;
	d["pinched"] = sys_.stats().pinched;
	d["read_usec"] = last_read_usec_;
	d["solve_usec"] = last_solve_usec_;
	d["write_usec"] = last_write_usec_;
	d["frames"] = int64_t(frames_);
	return d;
}

} // namespace godot
