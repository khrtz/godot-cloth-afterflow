// Resources of the Godot layer: SMProfile (tunable values with root-to-tip curves), SMGroup (which
// bones form the chains and how they are linked), SMCollider (a shape on a bone) and SMPreset (one
// profile per group, for switching states such as idle / combat / swimming).
#pragma once

#include <godot_cpp/classes/curve.hpp>
#include <godot_cpp/classes/resource.hpp>
#include <godot_cpp/variant/dictionary.hpp>
#include <godot_cpp/variant/packed_string_array.hpp>
#include <godot_cpp/variant/transform3d.hpp>

#include <cstdint>

namespace godot {

// A float property with a setter that bumps the resource's version (read by SecondaryMotion every
// frame, so a value changed at run time is applied without a reset).
#define SM_FLOAT(name, def)                                     \
	float name = def;                                           \
	void set_##name(float p_value) {                            \
		name = p_value;                                         \
		version++;                                              \
		emit_changed();                                         \
	}                                                           \
	float get_##name() const { return name; }

#define SM_CURVE(name)                                          \
	Ref<Curve> name;                                            \
	void set_##name(const Ref<Curve> &p_curve) {                \
		name = p_curve;                                         \
		version++;                                              \
		emit_changed();                                         \
	}                                                           \
	Ref<Curve> get_##name() const { return name; }

class SMProfile : public Resource {
	GDCLASS(SMProfile, Resource)

protected:
	static void _bind_methods();

public:
	uint64_t version = 1;

	// per particle: base value times the curve sampled at t = (joint index) / (bones) from root to tip
	SM_FLOAT(stiffness, 2.0f) // Hz of the spring back to the animated shape
	SM_CURVE(stiffness_curve)
	SM_FLOAT(drag, 1.5f) // 1/s
	SM_CURVE(drag_curve)
	SM_FLOAT(gravity_scale, 1.0f)
	SM_CURVE(gravity_curve)
	SM_FLOAT(radius, 0.02f) // m
	SM_CURVE(radius_curve)
	SM_FLOAT(angle_limit_degrees, 0.0f) // 0 = off
	SM_CURVE(angle_limit_curve)
	SM_FLOAT(tether, 0.0f) // m, 0 = off
	SM_CURVE(tether_curve)
	SM_FLOAT(backstop, -1.0f) // m, < 0 = off
	SM_CURVE(backstop_curve)
	SM_FLOAT(wind_scale, 1.0f)
	SM_CURVE(wind_curve)
	SM_FLOAT(weight, 1.0f) // physics weight per bone
	SM_CURVE(weight_curve)
	SM_FLOAT(mass, 1.0f)
	SM_CURVE(mass_curve)
	SM_FLOAT(friction, 0.3f)

	// per group
	SM_FLOAT(stretch_compliance, 0.0f)
	SM_FLOAT(max_stretch, 0.05f)
	SM_FLOAT(link_compliance, 1e-5f)
	SM_FLOAT(link_max_stretch, 0.10f)
	SM_FLOAT(link_max_compress, 0.6f)
	SM_FLOAT(diagonal_compliance, 1e-4f)
	SM_FLOAT(follow_move, 0.6f)
	SM_FLOAT(follow_rotate, 0.6f)
	SM_FLOAT(max_move_speed, 4.0f) // m/s
	SM_FLOAT(max_rotate_speed_degrees, 360.0f) // deg/s
	SM_FLOAT(max_particle_speed, 8.0f) // m/s
	SM_FLOAT(twist_to_surface, 1.0f)

	// Base value times curve at t (curve missing = 1).
	static float sample(const Ref<Curve> &p_curve, float p_base, float p_t);
	Dictionary to_dict() const;
	void from_dict(const Dictionary &p_dict);
};

class SMGroup : public Resource {
	GDCLASS(SMGroup, Resource)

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
	bool link_diagonal = true;
	bool edge_collision = true;
	bool self_collision = false;
	uint32_t collision_mask = 0xFFFFFFFFu;
	uint32_t mutual_layer = 0;
	float influence = 1.0f;
	bool enabled = true;
	Ref<SMProfile> profile;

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
	void set_link_diagonal(bool p_v) { link_diagonal = p_v; bump(); }
	bool get_link_diagonal() const { return link_diagonal; }
	void set_edge_collision(bool p_v) { edge_collision = p_v; emit_changed(); }
	bool get_edge_collision() const { return edge_collision; }
	void set_self_collision(bool p_v) { self_collision = p_v; emit_changed(); }
	bool get_self_collision() const { return self_collision; }
	void set_collision_mask(uint32_t p_v) { collision_mask = p_v; emit_changed(); }
	uint32_t get_collision_mask() const { return collision_mask; }
	void set_mutual_layer(uint32_t p_v) { mutual_layer = p_v; emit_changed(); }
	uint32_t get_mutual_layer() const { return mutual_layer; }
	void set_influence(float p_v) { influence = p_v; emit_changed(); }
	float get_influence() const { return influence; }
	void set_enabled(bool p_v) { enabled = p_v; bump(); }
	bool get_enabled() const { return enabled; }
	void set_profile(const Ref<SMProfile> &p_v) { profile = p_v; bump(); }
	Ref<SMProfile> get_profile() const { return profile; }

	Dictionary to_dict() const;
	void from_dict(const Dictionary &p_dict);
};

class SMCollider : public Resource {
	GDCLASS(SMCollider, Resource)

public:
	enum Shape {
		SHAPE_SPHERE = 0,
		SHAPE_CAPSULE = 1, // along the local +Y axis of the offset
		SHAPE_BOX = 2,
		SHAPE_PLANE = 3, // normal = local +Y of the offset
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
	bool enabled = true;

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

class SMPreset : public Resource {
	GDCLASS(SMPreset, Resource)

protected:
	static void _bind_methods();

public:
	Dictionary profiles; // group name -> SMProfile
	void set_profiles(const Dictionary &p_v) { profiles = p_v; emit_changed(); }
	Dictionary get_profiles() const { return profiles; }
	void set_profile(const String &p_group, const Ref<SMProfile> &p_profile) { profiles[p_group] = p_profile; emit_changed(); }
	Ref<SMProfile> get_profile(const String &p_group) const;
};

} // namespace godot

VARIANT_ENUM_CAST(SMGroup::Kind);
VARIANT_ENUM_CAST(SMCollider::Shape);
