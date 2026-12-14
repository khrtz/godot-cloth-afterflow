// Resources of the Godot layer: AFProfile (tunable values with root-to-tip curves), AFGroup (which
// bones form the chains and how they are linked), AFCollider (a shape on a bone) and AFPreset (one
// profile per group, for switching states such as idle / combat / swimming).
#pragma once

#include <godot_cpp/classes/curve.hpp>
#include <godot_cpp/classes/resource.hpp>
#include <godot_cpp/variant/dictionary.hpp>
#include <godot_cpp/variant/packed_string_array.hpp>
#include <godot_cpp/variant/transform3d.hpp>

#include <cstdint>

namespace godot {

// A float property with a setter that bumps the resource's version (read by Afterflow every
// frame, so a value changed at run time is applied without a reset).
#define AF_FLOAT(name, def)                                     \
	float name = def;                                           \
	void set_##name(float p_value) {                            \
		name = p_value;                                         \
		version++;                                              \
		emit_changed();                                         \
	}                                                           \
	float get_##name() const { return name; }

#define AF_CURVE(name)                                          \
	Ref<Curve> name;                                            \
	void set_##name(const Ref<Curve> &p_curve) {                \
		name = p_curve;                                         \
		version++;                                              \
		emit_changed();                                         \
	}                                                           \
	Ref<Curve> get_##name() const { return name; }

class AFProfile : public Resource {
	GDCLASS(AFProfile, Resource)

protected:
	static void _bind_methods();

public:
	uint64_t version = 1;

	// per particle: base value times the curve sampled at t = (joint index) / (bones) from root to tip
	AF_FLOAT(stiffness, 2.0f) // Hz of the spring back to the animated shape
	AF_CURVE(stiffness_curve)
	AF_FLOAT(drag, 1.5f) // 1/s
	AF_CURVE(drag_curve)
	AF_FLOAT(gravity_scale, 1.0f)
	AF_CURVE(gravity_curve)
	AF_FLOAT(radius, 0.02f) // m
	AF_CURVE(radius_curve)
	AF_FLOAT(angle_limit_degrees, 0.0f) // 0 = off
	AF_CURVE(angle_limit_curve)
	AF_FLOAT(tether, 0.0f) // m, 0 = off
	AF_CURVE(tether_curve)
	AF_FLOAT(backstop, -1.0f) // m, < 0 = off
	AF_CURVE(backstop_curve)
	AF_FLOAT(wind_scale, 1.0f)
	AF_CURVE(wind_curve)
	AF_FLOAT(weight, 1.0f) // physics weight per bone
	AF_CURVE(weight_curve)
	AF_FLOAT(mass, 1.0f)
	AF_CURVE(mass_curve)
	AF_FLOAT(friction, 0.3f)

	// per group
	AF_FLOAT(stretch_compliance, 0.0f)
	AF_FLOAT(max_stretch, 0.05f)
	AF_FLOAT(link_compliance, 1e-5f)
	AF_FLOAT(link_max_stretch, 0.10f)
	AF_FLOAT(link_max_compress, 0.6f)
	AF_FLOAT(diagonal_compliance, 1e-4f)
	AF_FLOAT(top_length, 0.0f) // m below each root where the segments may stretch up to top_max_stretch
	AF_FLOAT(top_max_stretch, 0.10f)
	AF_FLOAT(bend_compliance, 0.1f) // surface bending of Ring / Sheet groups (rad per unit force; < 0 = off)
	AF_FLOAT(compress_compliance, 1e-4f) // cloth mesh: triangle edges shorter than at rest (soft: folds)
	AF_FLOAT(tether_slack, 0.1f) // cloth mesh: room over the geodesic rest distance from the fixed row; < 0 = off
	AF_FLOAT(hoop_stretch, 0.0f) // cloth mesh: edges across the rows are free up to this fraction over their rest length (pleats opening)
	AF_FLOAT(shear_range, 0.0f) // cloth mesh: diagonals are free within this fraction of their rest length
	AF_FLOAT(cloth_damping, 0.0f) // cloth mesh: damping time (s) of its soft constraints (XPBD eq. 26)
	AF_FLOAT(hang_reference, 0.0f) // cloth mesh (ring): 0 = the animated lattice as the reference, 1 = hung from its waistband by gravity
	AF_FLOAT(gravity_falloff, 0.0f)
	AF_FLOAT(follow_move, 0.6f)
	AF_FLOAT(follow_rotate, 0.6f)
	AF_FLOAT(max_move_speed, 4.0f) // m/s
	AF_FLOAT(max_rotate_speed_degrees, 360.0f) // deg/s
	AF_FLOAT(max_particle_speed, 8.0f) // m/s
	AF_FLOAT(twist_to_surface, 1.0f)

	// Base value times curve at t (curve missing = 1).
	static float sample(const Ref<Curve> &p_curve, float p_base, float p_t);
	Dictionary to_dict() const;
	void from_dict(const Dictionary &p_dict);
};

class AFGroup : public Resource {
	GDCLASS(AFGroup, Resource)

public:
	enum Kind {
		KIND_AUTO = 0, // RING when the chains go all around their centre, else SHEET; one chain = CHAINS
		KIND_CHAINS = 1,
		KIND_RING = 2,
		KIND_SHEET = 3,
	};

protected:
	static void _bind_methods();

public:
	uint64_t structure_version = 1;

	String group_name = "group";
	String root_pattern; // regex: chain roots (bones that match and whose parent does not match member_pattern)
	String member_pattern; // regex: bones that belong to chains (empty = same as root_pattern's chains: any child)
	PackedStringArray root_bones; // explicit chain roots (used when root_pattern is empty)
	Kind kind = KIND_AUTO;
	bool order_by_angle = true; // sort chains around their centre (else by bone name)
	float end_length = 0.0f; // tip beyond the last bone (m); 0 = the length of the previous bone
	String backstop_bone; // bone whose +Y axis is the backstop axis (empty = parent of the first root)
	// leg sync (KawaiiPhysics' SyncBone): the animated pose the chains return to follows these bones
	// (thighs) by sync_strength, most at the tips of the chains nearest to them; only the targets move,
	// the mesh stays weighted to the chain bones alone
	PackedStringArray sync_bones;
	float sync_strength = 0.0f;
	float sync_spread_degrees = 110.0f; // chains further round the group's centre from a bone are not moved
	int collision_subdivisions = 1; // Ring / Sheet: particles per bone (collision particles between the joints, no extra bones)
	// Ring / Sheet: solve the lattice as a cloth mesh (one particle per bone, the bones are placed on
	// the particles, so the mesh skinned to them shows stretch); for skirts
	bool cloth_mesh = false;
	int cloth_passes = 2; // cloth mesh: passes over the triangle edges per step
	int substeps = 1; // steps of this group per solver step (a cloth mesh: 2, the chains keep 1)
	float max_push_speed = 0.0f; // m/s the colliders may move a particle per step beyond their own motion; 0 = off
	bool link_diagonal = true;
	bool edge_collision = true;
	bool self_collision = false;
	uint32_t collision_mask = 0xFFFFFFFFu;
	uint32_t mutual_layer = 0;
	// layered cloth: names of the groups this one lies over (a cape over a skirt); its particles stay
	// on their outer side
	PackedStringArray outside_of;
	float influence = 1.0f;
	bool enabled = true;
	Ref<AFProfile> profile;

	void bump() {
		structure_version++;
		emit_changed();
	}
	void set_group_name(const String &p_v) { group_name = p_v; bump(); }
	String get_group_name() const { return group_name; }
	void set_root_pattern(const String &p_v) { root_pattern = p_v; bump(); }
	String get_root_pattern() const { return root_pattern; }
	void set_member_pattern(const String &p_v) { member_pattern = p_v; bump(); }
	String get_member_pattern() const { return member_pattern; }
	void set_root_bones(const PackedStringArray &p_v) { root_bones = p_v; bump(); }
	PackedStringArray get_root_bones() const { return root_bones; }
	void set_kind(Kind p_v) { kind = p_v; bump(); }
	Kind get_kind() const { return kind; }
	void set_order_by_angle(bool p_v) { order_by_angle = p_v; bump(); }
	bool get_order_by_angle() const { return order_by_angle; }
	void set_end_length(float p_v) { end_length = p_v; bump(); }
	float get_end_length() const { return end_length; }
	void set_backstop_bone(const String &p_v) { backstop_bone = p_v; bump(); }
	String get_backstop_bone() const { return backstop_bone; }
	void set_sync_bones(const PackedStringArray &p_v) { sync_bones = p_v; bump(); }
	PackedStringArray get_sync_bones() const { return sync_bones; }
	void set_sync_strength(float p_v) { sync_strength = p_v; emit_changed(); }
	float get_sync_strength() const { return sync_strength; }
	void set_sync_spread_degrees(float p_v) { sync_spread_degrees = p_v; bump(); }
	float get_sync_spread_degrees() const { return sync_spread_degrees; }
	void set_link_diagonal(bool p_v) { link_diagonal = p_v; bump(); }
	bool get_link_diagonal() const { return link_diagonal; }
	void set_edge_collision(bool p_v) { edge_collision = p_v; emit_changed(); }
	bool get_edge_collision() const { return edge_collision; }
	void set_self_collision(bool p_v) { self_collision = p_v; emit_changed(); }
	bool get_self_collision() const { return self_collision; }
	void set_collision_mask(uint32_t p_v) { collision_mask = p_v; emit_changed(); }
	uint32_t get_collision_mask() const { return collision_mask; }
	void set_cloth_mesh(bool p_v) { cloth_mesh = p_v; bump(); }
	bool get_cloth_mesh() const { return cloth_mesh; }
	void set_cloth_passes(int p_v) { cloth_passes = p_v < 1 ? 1 : p_v; emit_changed(); }
	int get_cloth_passes() const { return cloth_passes; }
	void set_substeps(int p_v) { substeps = p_v < 1 ? 1 : (p_v > 8 ? 8 : p_v); emit_changed(); }
	int get_substeps() const { return substeps; }
	void set_max_push_speed(float p_v) { max_push_speed = p_v < 0.0f ? 0.0f : p_v; emit_changed(); }
	float get_max_push_speed() const { return max_push_speed; }
	void set_collision_subdivisions(int p_v) { collision_subdivisions = p_v < 1 ? 1 : p_v; bump(); }
	int get_collision_subdivisions() const { return collision_subdivisions; }
	void set_outside_of(const PackedStringArray &p_v) { outside_of = p_v; bump(); }
	PackedStringArray get_outside_of() const { return outside_of; }
	void set_mutual_layer(uint32_t p_v) { mutual_layer = p_v; emit_changed(); }
	uint32_t get_mutual_layer() const { return mutual_layer; }
	void set_influence(float p_v) { influence = p_v; emit_changed(); }
	float get_influence() const { return influence; }
	void set_enabled(bool p_v) { enabled = p_v; bump(); }
	bool get_enabled() const { return enabled; }
	void set_profile(const Ref<AFProfile> &p_v) { profile = p_v; bump(); }
	Ref<AFProfile> get_profile() const { return profile; }

	Dictionary to_dict() const;
	void from_dict(const Dictionary &p_dict);
};

class AFCollider : public Resource {
	GDCLASS(AFCollider, Resource)

public:
	enum Shape {
		SHAPE_SPHERE = 0,
		SHAPE_CAPSULE = 1, // along the local +Y axis of the offset
		SHAPE_BOX = 2,
		SHAPE_PLANE = 3, // normal = local +Y of the offset
	};
	// the side of this shape a skirt's or a cape's cloth belongs on (one-sided collision)
	enum ClothSide {
		CLOTH_SIDE_ROOT = 0, // the side the cloth hangs from (limbs)
		CLOTH_SIDE_RADIAL = 1, // away from the group's axis (the body under the cloth)
		CLOTH_SIDE_NEAREST = 2, // the nearest way out
	};

protected:
	static void _bind_methods();

public:
	String collider_name = "collider";
	String bone; // empty = the skeleton's own frame
	Shape shape = SHAPE_CAPSULE;
	float radius = 0.05f;
	float radius_end = -1.0f; // capsule radius at the +Y end; < 0 = same as radius (tapered capsule)
	float height = 0.3f; // capsule: end to end including the caps
	Vector3 size = Vector3(0.2f, 0.2f, 0.2f); // box
	Transform3D offset; // in the bone's frame
	uint32_t layer = 1;
	ClothSide cloth_side = CLOTH_SIDE_ROOT;
	bool enabled = true;

	void set_cloth_side(ClothSide p_v) { cloth_side = p_v; emit_changed(); }
	ClothSide get_cloth_side() const { return cloth_side; }
	void set_collider_name(const String &p_v) { collider_name = p_v; emit_changed(); }
	String get_collider_name() const { return collider_name; }
	void set_bone(const String &p_v) { bone = p_v; emit_changed(); }
	String get_bone() const { return bone; }
	void set_shape(Shape p_v) { shape = p_v; emit_changed(); }
	Shape get_shape() const { return shape; }
	void set_radius(float p_v) { radius = p_v; emit_changed(); }
	float get_radius() const { return radius; }
	void set_radius_end(float p_v) { radius_end = p_v; emit_changed(); }
	float get_radius_end() const { return radius_end; }
	void set_height(float p_v) { height = p_v; emit_changed(); }
	float get_height() const { return height; }
	void set_size(const Vector3 &p_v) { size = p_v; emit_changed(); }
	Vector3 get_size() const { return size; }
	void set_offset(const Transform3D &p_v) { offset = p_v; emit_changed(); }
	Transform3D get_offset() const { return offset; }
	void set_layer(uint32_t p_v) { layer = p_v; emit_changed(); }
	uint32_t get_layer() const { return layer; }
	void set_enabled(bool p_v) { enabled = p_v; emit_changed(); }
	bool get_enabled() const { return enabled; }

	Dictionary to_dict() const;
	void from_dict(const Dictionary &p_dict);
};

class AFPreset : public Resource {
	GDCLASS(AFPreset, Resource)

protected:
	static void _bind_methods();

public:
	Dictionary profiles; // group name -> AFProfile
	void set_profiles(const Dictionary &p_v) { profiles = p_v; emit_changed(); }
	Dictionary get_profiles() const { return profiles; }
	void set_profile(const String &p_group, const Ref<AFProfile> &p_profile) { profiles[p_group] = p_profile; emit_changed(); }
	Ref<AFProfile> get_profile(const String &p_group) const;
};

} // namespace godot

VARIANT_ENUM_CAST(AFGroup::Kind);
VARIANT_ENUM_CAST(AFCollider::Shape);
VARIANT_ENUM_CAST(AFCollider::ClothSide);
