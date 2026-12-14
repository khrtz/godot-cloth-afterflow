// Afterflow: a SkeletonModifier3D that runs the XPBD bone-chain solver of src/core on one
// skeleton. It reads the animated pose once per frame, advances the solver with fixed internal steps
// and writes the bone rotations back once.
#pragma once

#include "core/af_solver.h"
#include "af_resources.h"

#include <godot_cpp/classes/skeleton3d.hpp>
#include <godot_cpp/classes/skeleton_modifier3d.hpp>
#include <godot_cpp/variant/typed_array.hpp>

#include <vector>

namespace godot {

class Afterflow : public SkeletonModifier3D {
	GDCLASS(Afterflow, SkeletonModifier3D)

public:
	enum TeleportMode {
		TELEPORT_RESET = 0,
		TELEPORT_KEEP = 1,
	};

protected:
	static void _bind_methods();
	void _notification(int p_what);

public:
	Afterflow();
	~Afterflow();

	void _process_modification_with_delta(double p_delta) override;
	void _skeleton_changed(Skeleton3D *p_old, Skeleton3D *p_new) override;

	// properties
	void set_groups(const TypedArray<AFGroup> &p_groups);
	TypedArray<AFGroup> get_groups() const { return groups; }
	void set_colliders(const TypedArray<AFCollider> &p_colliders);
	TypedArray<AFCollider> get_colliders() const { return colliders; }
	void set_substep_hz(float p_v);
	float get_substep_hz() const { return substep_hz; }
	void set_max_substeps(int p_v) { max_substeps = p_v; }
	int get_max_substeps() const { return max_substeps; }
	void set_iterations(int p_v) { iterations = p_v; }
	int get_iterations() const { return iterations; }
	void set_gravity(const Vector3 &p_v) { gravity = p_v; }
	Vector3 get_gravity() const { return gravity; }
	void set_teleport_distance(float p_v) { teleport_distance = p_v; }
	float get_teleport_distance() const { return teleport_distance; }
	void set_teleport_angle_degrees(float p_v) { teleport_angle_degrees = p_v; }
	float get_teleport_angle_degrees() const { return teleport_angle_degrees; }
	void set_teleport_mode(TeleportMode p_v) { teleport_mode = p_v; }
	TeleportMode get_teleport_mode() const { return teleport_mode; }
	void set_extrapolate(bool p_v) { extrapolate = p_v; }
	bool get_extrapolate() const { return extrapolate; }
	void set_center_bone(const String &p_v);
	String get_center_bone() const { return center_bone; }
	void set_external_force(const Vector3 &p_v) { external_force = p_v; }
	Vector3 get_external_force() const { return external_force; }
	void set_wind_velocity(const Vector3 &p_v) { wind_velocity = p_v; }
	Vector3 get_wind_velocity() const { return wind_velocity; }
	void set_wind_turbulence(float p_v) { wind_turbulence = p_v; }
	float get_wind_turbulence() const { return wind_turbulence; }
	void set_wind_frequency(float p_v) { wind_frequency = p_v; }
	float get_wind_frequency() const { return wind_frequency; }
	void set_use_wind_nodes(bool p_v) { use_wind_nodes = p_v; }
	bool get_use_wind_nodes() const { return use_wind_nodes; }
	void set_use_server(bool p_v);
	bool get_use_server() const { return use_server; }
	void set_lod_distance(float p_v) { lod_distance = p_v; }
	float get_lod_distance() const { return lod_distance; }
	void set_sleep_distance(float p_v) { sleep_distance = p_v; }
	float get_sleep_distance() const { return sleep_distance; }
	void set_sleep_off_screen(bool p_v) { sleep_off_screen = p_v; }
	bool get_sleep_off_screen() const { return sleep_off_screen; }
	void set_visibility_radius(float p_v) { visibility_radius = p_v; }
	float get_visibility_radius() const { return visibility_radius; }
	bool is_sleeping() const { return sleeping_; }

	// AfterflowServer: main thread, then any thread
	bool _batch_prepare(double p_delta);
	void _batch_solve();

	// methods
	void reset();
	void rebuild();
	void add_impulse(const Vector3 &p_velocity);
	void transition_to(const Ref<AFPreset> &p_preset, float p_seconds);
	void set_group_influence(const String &p_group, float p_influence);
	Ref<AFGroup> find_group(const String &p_name) const;
	Array get_chain_sim_points() const; // world, solver state at the last internal step (before the output pass)
	Array get_chain_points() const; // world, shown pose: PackedVector3Array per chain (joints + tip)
	Array get_chain_anim_points() const; // world, animated pose
	Array get_chain_bone_names() const; // PackedStringArray per chain
	PackedStringArray get_chain_group_names() const;
	Dictionary get_debug_data() const;
	Dictionary get_stats() const;

private:
	struct GroupMap {
		Ref<AFGroup> group;
		Ref<AFProfile> active; // the profile in use (the group's own, or one from a preset)
		uint64_t structure_version = 0;
		uint64_t profile_version = 0;
		int core_group = -1;
		int backstop_bone = -1;
		std::vector<int> chains; // indices into chains_
		// leg sync: bones, their rest pose relative to the anchor (parent of the first chain root)
		std::vector<int> sync_bones;
		std::vector<Transform3D> sync_rest_rel; // anchor_rest^-1 * bone_rest
		int sync_anchor = -1;
		// preset transition
		Ref<AFProfile> target;
		std::vector<af::ParticleParams> from_params;
		af::GroupSettings from_settings;
		float blend_time = 0.0f;
		float blend_length = 0.0f;
	};
	struct ChainMap {
		std::vector<int> bones; // skeleton bone indices, root to tip
		int parent = -1; // skeleton parent of the first bone
		int map = 0; // GroupMap index
		int core_chain = -1;
		float end_length = 0.1f;
		std::vector<float> sync_w; // per joint (bones + tip) and sync bone: [joint * nsync + k]
	};

	void _ensure_built();
	bool _find_chains(Skeleton3D *p_sk, const Ref<AFGroup> &p_group, std::vector<std::vector<int>> &r_chains, int &r_kind) const;
	void _sample_profile(const GroupMap &p_map, const Ref<AFProfile> &p_profile, std::vector<af::ParticleParams> &r_params, af::GroupSettings &r_settings) const;
	void _apply_profile(GroupMap &p_map);
	void _update_blend(GroupMap &p_map, float p_delta);
	void _build_sync(Skeleton3D *p_sk, GroupMap &p_map);
	void _read_inputs(Skeleton3D *p_sk);
	void _write_outputs(Skeleton3D *p_sk);
	af::Xform _root_world(Skeleton3D *p_sk) const;

	TypedArray<AFGroup> groups;
	TypedArray<AFCollider> colliders;
	float substep_hz = 240.0f;
	int max_substeps = 8;
	int iterations = 1;
	Vector3 gravity = Vector3(0, -9.8f, 0);
	float teleport_distance = 1.0f;
	float teleport_angle_degrees = 60.0f;
	TeleportMode teleport_mode = TELEPORT_RESET;
	bool extrapolate = true;
	String center_bone;
	Vector3 external_force;
	Vector3 wind_velocity;
	float wind_turbulence = 0.0f;
	float wind_frequency = 0.6f;
	bool use_wind_nodes = true;
	bool use_server = true;
	float lod_distance = 0.0f; // beyond it (m from the camera) half the internal step rate; 0 = off
	float sleep_distance = 0.0f; // beyond it no solving, the animation shows; 0 = off
	bool sleep_off_screen = false; // no solving while the skeleton is outside the camera's view
	float visibility_radius = 1.5f; // m around the skeleton for the view test

	af::System sys_;
	bool sleeping_ = false;
	bool registered_ = false;
	double pending_delta_ = 0.0;
	std::vector<GroupMap> maps_;
	std::vector<ChainMap> chains_;
	std::vector<int> collider_bones_;
	std::vector<Ref<AFCollider>> collider_refs_;
	int center_bone_index_ = -1;
	float scale_ = 1.0f;
	bool dirty_ = true;
	bool built_ = false;
	Vector3 pending_impulse_;
	bool reset_requested_ = false;
	uint64_t frames_ = 0;
	double last_read_usec_ = 0.0, last_solve_usec_ = 0.0, last_write_usec_ = 0.0;
	String build_message_;
};

} // namespace godot

VARIANT_ENUM_CAST(Afterflow::TeleportMode);
