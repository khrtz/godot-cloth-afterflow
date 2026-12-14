#include "af_resources.h"

#include <algorithm>

#include <godot_cpp/core/class_db.hpp>

namespace godot {

#define AF_BIND_FLOAT(cls, name, hint)                                                                       \
	ClassDB::bind_method(D_METHOD("set_" #name, "value"), &cls::set_##name);                                 \
	ClassDB::bind_method(D_METHOD("get_" #name), &cls::get_##name);                                          \
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, #name, PROPERTY_HINT_RANGE, hint), "set_" #name, "get_" #name);

#define AF_BIND_CURVE(cls, name)                                                                             \
	ClassDB::bind_method(D_METHOD("set_" #name, "curve"), &cls::set_##name);                                 \
	ClassDB::bind_method(D_METHOD("get_" #name), &cls::get_##name);                                          \
	ADD_PROPERTY(PropertyInfo(Variant::OBJECT, #name, PROPERTY_HINT_RESOURCE_TYPE, "Curve"), "set_" #name, "get_" #name);

// ---------------------------------------------------------------------------------------------
// AFProfile

float AFProfile::sample(const Ref<Curve> &p_curve, float p_base, float p_t) {
	if (p_curve.is_null()) {
		return p_base;
	}
	return p_base * float(p_curve->sample_baked(p_t));
}

void AFProfile::_bind_methods() {
	ADD_GROUP("Per Joint (root to tip)", "");
	AF_BIND_FLOAT(AFProfile, stiffness, "0,20,0.01,or_greater,suffix:Hz")
	AF_BIND_CURVE(AFProfile, stiffness_curve)
	AF_BIND_FLOAT(AFProfile, drag, "0,20,0.01,or_greater,suffix:1/s")
	AF_BIND_CURVE(AFProfile, drag_curve)
	AF_BIND_FLOAT(AFProfile, gravity_scale, "-2,4,0.01,or_greater,or_less")
	AF_BIND_CURVE(AFProfile, gravity_curve)
	AF_BIND_FLOAT(AFProfile, radius, "0,0.3,0.001,or_greater,suffix:m")
	AF_BIND_CURVE(AFProfile, radius_curve)
	AF_BIND_FLOAT(AFProfile, angle_limit_degrees, "0,180,0.1,suffix:deg")
	AF_BIND_CURVE(AFProfile, angle_limit_curve)
	AF_BIND_FLOAT(AFProfile, tether, "0,2,0.001,or_greater,suffix:m")
	AF_BIND_CURVE(AFProfile, tether_curve)
	AF_BIND_FLOAT(AFProfile, backstop, "-1,0.5,0.001,or_greater,suffix:m")
	AF_BIND_CURVE(AFProfile, backstop_curve)
	AF_BIND_FLOAT(AFProfile, wind_scale, "0,4,0.01,or_greater")
	AF_BIND_CURVE(AFProfile, wind_curve)
	AF_BIND_FLOAT(AFProfile, weight, "0,1,0.01")
	AF_BIND_CURVE(AFProfile, weight_curve)
	AF_BIND_FLOAT(AFProfile, mass, "0.01,10,0.01,or_greater")
	AF_BIND_CURVE(AFProfile, mass_curve)
	AF_BIND_FLOAT(AFProfile, friction, "0,1,0.01")
	ADD_GROUP("Constraints", "");
	AF_BIND_FLOAT(AFProfile, stretch_compliance, "0,0.01,0.000001,or_greater")
	AF_BIND_FLOAT(AFProfile, max_stretch, "0,1,0.001")
	AF_BIND_FLOAT(AFProfile, link_compliance, "0,0.01,0.000001,or_greater")
	AF_BIND_FLOAT(AFProfile, link_max_stretch, "0,1,0.001")
	AF_BIND_FLOAT(AFProfile, link_max_compress, "0,1,0.001")
	AF_BIND_FLOAT(AFProfile, diagonal_compliance, "0,0.01,0.000001,or_greater")
	AF_BIND_FLOAT(AFProfile, bend_compliance, "-1,1,0.0001,or_greater")
	AF_BIND_FLOAT(AFProfile, compress_compliance, "0,0.01,0.000001,or_greater")
	AF_BIND_FLOAT(AFProfile, tether_slack, "-1,1,0.01")
	AF_BIND_FLOAT(AFProfile, hoop_stretch, "0,2,0.01")
	AF_BIND_FLOAT(AFProfile, shear_range, "0,1,0.01")
	AF_BIND_FLOAT(AFProfile, cloth_damping, "0,0.2,0.001,suffix:s")
	AF_BIND_FLOAT(AFProfile, hang_reference, "0,1,0.01")
	AF_BIND_FLOAT(AFProfile, top_length, "0,1,0.001,or_greater,suffix:m")
	AF_BIND_FLOAT(AFProfile, top_max_stretch, "0,1,0.01")
	AF_BIND_FLOAT(AFProfile, twist_to_surface, "0,1,0.01")
	AF_BIND_FLOAT(AFProfile, gravity_falloff, "0,1,0.01")
	ADD_GROUP("Inertia", "");
	AF_BIND_FLOAT(AFProfile, follow_move, "0,1,0.01")
	AF_BIND_FLOAT(AFProfile, follow_rotate, "0,1,0.01")
	AF_BIND_FLOAT(AFProfile, max_move_speed, "0,20,0.01,or_greater,suffix:m/s")
	AF_BIND_FLOAT(AFProfile, max_rotate_speed_degrees, "0,2000,1,or_greater,suffix:deg/s")
	AF_BIND_FLOAT(AFProfile, max_particle_speed, "0,50,0.01,or_greater,suffix:m/s")
	ClassDB::bind_method(D_METHOD("to_dict"), &AFProfile::to_dict);
	ClassDB::bind_method(D_METHOD("from_dict", "dict"), &AFProfile::from_dict);
}

static const char *kProfileFloats[] = {
	"stiffness", "drag", "gravity_scale", "radius", "angle_limit_degrees", "tether", "backstop", "wind_scale",
	"weight", "mass", "friction", "stretch_compliance", "max_stretch", "link_compliance", "link_max_stretch",
	"link_max_compress", "diagonal_compliance", "bend_compliance", "compress_compliance", "tether_slack", "hoop_stretch", "shear_range", "cloth_damping", "hang_reference", "top_length", "top_max_stretch", "gravity_falloff", "follow_move", "follow_rotate", "max_move_speed",
	"max_rotate_speed_degrees", "max_particle_speed", "twist_to_surface"
};
static const char *kProfileCurves[] = {
	"stiffness_curve", "drag_curve", "gravity_curve", "radius_curve", "angle_limit_curve", "tether_curve",
	"backstop_curve", "wind_curve", "weight_curve", "mass_curve"
};

// Curves are stored as a list of [x, y] points (linear between them in the JSON sense; Godot's
// tangents are set to linear).
static Array curve_to_array(const Ref<Curve> &p_curve) {
	Array a;
	for (int i = 0; i < p_curve->get_point_count(); i++) {
		const Vector2 p = p_curve->get_point_position(i);
		Array pt;
		pt.push_back(p.x);
		pt.push_back(p.y);
		a.push_back(pt);
	}
	return a;
}

static Ref<Curve> curve_from_array(const Array &p_points) {
	Ref<Curve> c;
	c.instantiate();
	float lo = 0.0f, hi = 1.0f;
	for (int i = 0; i < p_points.size(); i++) {
		const Array pt = p_points[i];
		if (pt.size() >= 2) {
			lo = std::min(lo, float(pt[1]));
			hi = std::max(hi, float(pt[1]));
		}
	}
	c->set_min_value(lo);
	c->set_max_value(hi);
	for (int i = 0; i < p_points.size(); i++) {
		const Array pt = p_points[i];
		if (pt.size() >= 2) {
			c->add_point(Vector2(float(pt[0]), float(pt[1])), 0, 0, Curve::TANGENT_LINEAR, Curve::TANGENT_LINEAR);
		}
	}
	return c;
}

Dictionary AFProfile::to_dict() const {
	Dictionary d;
	for (const char *k : kProfileFloats) {
		d[k] = get(k);
	}
	for (const char *k : kProfileCurves) {
		const Ref<Curve> c = get(k);
		if (c.is_valid()) {
			d[k] = curve_to_array(c);
		}
	}
	return d;
}

void AFProfile::from_dict(const Dictionary &p_dict) {
	for (const char *k : kProfileFloats) {
		if (p_dict.has(k)) {
			set(k, float(p_dict[k]));
		}
	}
	for (const char *k : kProfileCurves) {
		if (p_dict.has(k)) {
			set(k, curve_from_array(p_dict[k]));
		}
	}
	version++;
	emit_changed();
}

// ---------------------------------------------------------------------------------------------
// AFGroup

void AFGroup::_bind_methods() {
	ClassDB::bind_method(D_METHOD("set_group_name", "value"), &AFGroup::set_group_name);
	ClassDB::bind_method(D_METHOD("get_group_name"), &AFGroup::get_group_name);
	ClassDB::bind_method(D_METHOD("set_root_pattern", "value"), &AFGroup::set_root_pattern);
	ClassDB::bind_method(D_METHOD("get_root_pattern"), &AFGroup::get_root_pattern);
	ClassDB::bind_method(D_METHOD("set_member_pattern", "value"), &AFGroup::set_member_pattern);
	ClassDB::bind_method(D_METHOD("get_member_pattern"), &AFGroup::get_member_pattern);
	ClassDB::bind_method(D_METHOD("set_root_bones", "value"), &AFGroup::set_root_bones);
	ClassDB::bind_method(D_METHOD("get_root_bones"), &AFGroup::get_root_bones);
	ClassDB::bind_method(D_METHOD("set_kind", "value"), &AFGroup::set_kind);
	ClassDB::bind_method(D_METHOD("get_kind"), &AFGroup::get_kind);
	ClassDB::bind_method(D_METHOD("set_order_by_angle", "value"), &AFGroup::set_order_by_angle);
	ClassDB::bind_method(D_METHOD("get_order_by_angle"), &AFGroup::get_order_by_angle);
	ClassDB::bind_method(D_METHOD("set_end_length", "value"), &AFGroup::set_end_length);
	ClassDB::bind_method(D_METHOD("get_end_length"), &AFGroup::get_end_length);
	ClassDB::bind_method(D_METHOD("set_backstop_bone", "value"), &AFGroup::set_backstop_bone);
	ClassDB::bind_method(D_METHOD("get_backstop_bone"), &AFGroup::get_backstop_bone);
	ClassDB::bind_method(D_METHOD("set_sync_bones", "value"), &AFGroup::set_sync_bones);
	ClassDB::bind_method(D_METHOD("get_sync_bones"), &AFGroup::get_sync_bones);
	ClassDB::bind_method(D_METHOD("set_sync_strength", "value"), &AFGroup::set_sync_strength);
	ClassDB::bind_method(D_METHOD("get_sync_strength"), &AFGroup::get_sync_strength);
	ClassDB::bind_method(D_METHOD("set_sync_spread_degrees", "value"), &AFGroup::set_sync_spread_degrees);
	ClassDB::bind_method(D_METHOD("get_sync_spread_degrees"), &AFGroup::get_sync_spread_degrees);
	ClassDB::bind_method(D_METHOD("set_link_diagonal", "value"), &AFGroup::set_link_diagonal);
	ClassDB::bind_method(D_METHOD("get_link_diagonal"), &AFGroup::get_link_diagonal);
	ClassDB::bind_method(D_METHOD("set_edge_collision", "value"), &AFGroup::set_edge_collision);
	ClassDB::bind_method(D_METHOD("get_edge_collision"), &AFGroup::get_edge_collision);
	ClassDB::bind_method(D_METHOD("set_self_collision", "value"), &AFGroup::set_self_collision);
	ClassDB::bind_method(D_METHOD("get_self_collision"), &AFGroup::get_self_collision);
	ClassDB::bind_method(D_METHOD("set_collision_mask", "value"), &AFGroup::set_collision_mask);
	ClassDB::bind_method(D_METHOD("get_collision_mask"), &AFGroup::get_collision_mask);
	ClassDB::bind_method(D_METHOD("set_cloth_mesh", "value"), &AFGroup::set_cloth_mesh);
	ClassDB::bind_method(D_METHOD("get_cloth_mesh"), &AFGroup::get_cloth_mesh);
	ClassDB::bind_method(D_METHOD("set_cloth_passes", "value"), &AFGroup::set_cloth_passes);
	ClassDB::bind_method(D_METHOD("get_cloth_passes"), &AFGroup::get_cloth_passes);
	ClassDB::bind_method(D_METHOD("set_substeps", "value"), &AFGroup::set_substeps);
	ClassDB::bind_method(D_METHOD("get_substeps"), &AFGroup::get_substeps);
	ClassDB::bind_method(D_METHOD("set_max_push_speed", "value"), &AFGroup::set_max_push_speed);
	ClassDB::bind_method(D_METHOD("get_max_push_speed"), &AFGroup::get_max_push_speed);
	ClassDB::bind_method(D_METHOD("set_collision_subdivisions", "value"), &AFGroup::set_collision_subdivisions);
	ClassDB::bind_method(D_METHOD("get_collision_subdivisions"), &AFGroup::get_collision_subdivisions);
	ClassDB::bind_method(D_METHOD("set_outside_of", "value"), &AFGroup::set_outside_of);
	ClassDB::bind_method(D_METHOD("get_outside_of"), &AFGroup::get_outside_of);
	ClassDB::bind_method(D_METHOD("set_mutual_layer", "value"), &AFGroup::set_mutual_layer);
	ClassDB::bind_method(D_METHOD("get_mutual_layer"), &AFGroup::get_mutual_layer);
	ClassDB::bind_method(D_METHOD("set_influence", "value"), &AFGroup::set_influence);
	ClassDB::bind_method(D_METHOD("get_influence"), &AFGroup::get_influence);
	ClassDB::bind_method(D_METHOD("set_enabled", "value"), &AFGroup::set_enabled);
	ClassDB::bind_method(D_METHOD("get_enabled"), &AFGroup::get_enabled);
	ClassDB::bind_method(D_METHOD("set_profile", "value"), &AFGroup::set_profile);
	ClassDB::bind_method(D_METHOD("get_profile"), &AFGroup::get_profile);
	ClassDB::bind_method(D_METHOD("to_dict"), &AFGroup::to_dict);
	ClassDB::bind_method(D_METHOD("from_dict", "dict"), &AFGroup::from_dict);

	ADD_PROPERTY(PropertyInfo(Variant::STRING, "group_name"), "set_group_name", "get_group_name");
	ADD_PROPERTY(PropertyInfo(Variant::BOOL, "enabled"), "set_enabled", "get_enabled");
	ADD_GROUP("Bones", "");
	ADD_PROPERTY(PropertyInfo(Variant::STRING, "root_pattern"), "set_root_pattern", "get_root_pattern");
	ADD_PROPERTY(PropertyInfo(Variant::STRING, "member_pattern"), "set_member_pattern", "get_member_pattern");
	ADD_PROPERTY(PropertyInfo(Variant::PACKED_STRING_ARRAY, "root_bones"), "set_root_bones", "get_root_bones");
	ADD_PROPERTY(PropertyInfo(Variant::INT, "kind", PROPERTY_HINT_ENUM, "Auto,Chains,Ring,Sheet"), "set_kind", "get_kind");
	ADD_PROPERTY(PropertyInfo(Variant::BOOL, "order_by_angle"), "set_order_by_angle", "get_order_by_angle");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "end_length", PROPERTY_HINT_RANGE, "0,1,0.001,or_greater,suffix:m"), "set_end_length", "get_end_length");
	ADD_PROPERTY(PropertyInfo(Variant::STRING, "backstop_bone"), "set_backstop_bone", "get_backstop_bone");
	ADD_GROUP("Leg Sync", "sync_");
	ADD_PROPERTY(PropertyInfo(Variant::PACKED_STRING_ARRAY, "sync_bones"), "set_sync_bones", "get_sync_bones");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "sync_strength", PROPERTY_HINT_RANGE, "0,1,0.01"), "set_sync_strength", "get_sync_strength");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "sync_spread_degrees", PROPERTY_HINT_RANGE, "10,180,1,suffix:deg"), "set_sync_spread_degrees", "get_sync_spread_degrees");
	ADD_GROUP("Constraints", "");
	ADD_PROPERTY(PropertyInfo(Variant::INT, "collision_subdivisions", PROPERTY_HINT_RANGE, "1,4,1"), "set_collision_subdivisions", "get_collision_subdivisions");
	ADD_PROPERTY(PropertyInfo(Variant::BOOL, "cloth_mesh"), "set_cloth_mesh", "get_cloth_mesh");
	ADD_PROPERTY(PropertyInfo(Variant::INT, "cloth_passes", PROPERTY_HINT_RANGE, "1,16,1"), "set_cloth_passes", "get_cloth_passes");
	ADD_PROPERTY(PropertyInfo(Variant::INT, "substeps", PROPERTY_HINT_RANGE, "1,8,1"), "set_substeps", "get_substeps");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "max_push_speed", PROPERTY_HINT_RANGE, "0,20,0.1,suffix:m/s"), "set_max_push_speed", "get_max_push_speed");
	ADD_PROPERTY(PropertyInfo(Variant::BOOL, "link_diagonal"), "set_link_diagonal", "get_link_diagonal");
	ADD_PROPERTY(PropertyInfo(Variant::BOOL, "edge_collision"), "set_edge_collision", "get_edge_collision");
	ADD_PROPERTY(PropertyInfo(Variant::BOOL, "self_collision"), "set_self_collision", "get_self_collision");
	ADD_PROPERTY(PropertyInfo(Variant::INT, "collision_mask", PROPERTY_HINT_LAYERS_3D_PHYSICS), "set_collision_mask", "get_collision_mask");
	ADD_PROPERTY(PropertyInfo(Variant::INT, "mutual_layer", PROPERTY_HINT_LAYERS_3D_PHYSICS), "set_mutual_layer", "get_mutual_layer");
	ADD_PROPERTY(PropertyInfo(Variant::PACKED_STRING_ARRAY, "outside_of"), "set_outside_of", "get_outside_of");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "influence", PROPERTY_HINT_RANGE, "0,1,0.01"), "set_influence", "get_influence");
	ADD_PROPERTY(PropertyInfo(Variant::OBJECT, "profile", PROPERTY_HINT_RESOURCE_TYPE, "AFProfile"), "set_profile", "get_profile");

	BIND_ENUM_CONSTANT(KIND_AUTO);
	BIND_ENUM_CONSTANT(KIND_CHAINS);
	BIND_ENUM_CONSTANT(KIND_RING);
	BIND_ENUM_CONSTANT(KIND_SHEET);
}

static const char *kKindNames[] = { "auto", "chains", "ring", "sheet" };

Dictionary AFGroup::to_dict() const {
	Dictionary d;
	d["name"] = group_name;
	d["root"] = root_pattern;
	d["member"] = member_pattern;
	if (!root_bones.is_empty()) {
		d["root_bones"] = root_bones;
	}
	d["kind"] = kKindNames[int(kind)];
	d["order_by_angle"] = order_by_angle;
	d["end_length"] = end_length;
	if (!backstop_bone.is_empty()) {
		d["backstop_bone"] = backstop_bone;
	}
	if (!sync_bones.is_empty()) {
		d["sync_bones"] = sync_bones;
		d["sync_strength"] = sync_strength;
		d["sync_spread_degrees"] = sync_spread_degrees;
	}
	if (collision_subdivisions > 1) {
		d["collision_subdivisions"] = collision_subdivisions;
	}
	if (substeps > 1) {
		d["substeps"] = substeps;
	}
	if (max_push_speed > 0.0f) {
		d["max_push_speed"] = max_push_speed;
	}
	if (cloth_mesh) {
		d["cloth_mesh"] = true;
		d["cloth_passes"] = cloth_passes;
	}
	d["link_diagonal"] = link_diagonal;
	d["edge_collision"] = edge_collision;
	d["self_collision"] = self_collision;
	d["collision_mask"] = int64_t(collision_mask);
	d["mutual_layer"] = int64_t(mutual_layer);
	if (!outside_of.is_empty()) {
		d["outside_of"] = outside_of;
	}
	d["influence"] = influence;
	d["enabled"] = enabled;
	if (profile.is_valid()) {
		d["profile"] = profile->to_dict();
	}
	return d;
}

void AFGroup::from_dict(const Dictionary &p_dict) {
	group_name = p_dict.get("name", group_name);
	root_pattern = p_dict.get("root", root_pattern);
	member_pattern = p_dict.get("member", member_pattern);
	if (p_dict.has("root_bones")) {
		root_bones = PackedStringArray(p_dict["root_bones"]);
	}
	if (p_dict.has("kind")) {
		const String k = String(p_dict["kind"]).to_lower();
		for (int i = 0; i < 4; i++) {
			if (k == kKindNames[i]) {
				kind = Kind(i);
			}
		}
	}
	order_by_angle = p_dict.get("order_by_angle", order_by_angle);
	end_length = p_dict.get("end_length", end_length);
	backstop_bone = p_dict.get("backstop_bone", backstop_bone);
	if (p_dict.has("sync_bones")) {
		sync_bones = PackedStringArray(p_dict["sync_bones"]);
	}
	sync_strength = p_dict.get("sync_strength", sync_strength);
	sync_spread_degrees = p_dict.get("sync_spread_degrees", sync_spread_degrees);
	collision_subdivisions = std::max(1, int(int64_t(p_dict.get("collision_subdivisions", int64_t(collision_subdivisions)))));
	cloth_mesh = p_dict.get("cloth_mesh", cloth_mesh);
	cloth_passes = std::max(1, int(int64_t(p_dict.get("cloth_passes", int64_t(cloth_passes)))));
	substeps = std::clamp(int(int64_t(p_dict.get("substeps", int64_t(substeps)))), 1, 8);
	max_push_speed = std::max(0.0f, float(double(p_dict.get("max_push_speed", double(max_push_speed)))));
	link_diagonal = p_dict.get("link_diagonal", link_diagonal);
	edge_collision = p_dict.get("edge_collision", edge_collision);
	self_collision = p_dict.get("self_collision", self_collision);
	collision_mask = uint32_t(int64_t(p_dict.get("collision_mask", int64_t(collision_mask))));
	mutual_layer = uint32_t(int64_t(p_dict.get("mutual_layer", int64_t(mutual_layer))));
	if (p_dict.has("outside_of")) {
		outside_of = PackedStringArray(p_dict["outside_of"]);
	}
	influence = p_dict.get("influence", influence);
	enabled = p_dict.get("enabled", enabled);
	if (p_dict.has("profile")) {
		if (profile.is_null()) {
			profile.instantiate();
		}
		profile->from_dict(p_dict["profile"]);
	}
	bump();
}

// ---------------------------------------------------------------------------------------------
// AFCollider

void AFCollider::_bind_methods() {
	ClassDB::bind_method(D_METHOD("set_collider_name", "value"), &AFCollider::set_collider_name);
	ClassDB::bind_method(D_METHOD("get_collider_name"), &AFCollider::get_collider_name);
	ClassDB::bind_method(D_METHOD("set_bone", "value"), &AFCollider::set_bone);
	ClassDB::bind_method(D_METHOD("get_bone"), &AFCollider::get_bone);
	ClassDB::bind_method(D_METHOD("set_shape", "value"), &AFCollider::set_shape);
	ClassDB::bind_method(D_METHOD("get_shape"), &AFCollider::get_shape);
	ClassDB::bind_method(D_METHOD("set_radius", "value"), &AFCollider::set_radius);
	ClassDB::bind_method(D_METHOD("get_radius"), &AFCollider::get_radius);
	ClassDB::bind_method(D_METHOD("set_radius_end", "value"), &AFCollider::set_radius_end);
	ClassDB::bind_method(D_METHOD("get_radius_end"), &AFCollider::get_radius_end);
	ClassDB::bind_method(D_METHOD("set_height", "value"), &AFCollider::set_height);
	ClassDB::bind_method(D_METHOD("get_height"), &AFCollider::get_height);
	ClassDB::bind_method(D_METHOD("set_size", "value"), &AFCollider::set_size);
	ClassDB::bind_method(D_METHOD("get_size"), &AFCollider::get_size);
	ClassDB::bind_method(D_METHOD("set_offset", "value"), &AFCollider::set_offset);
	ClassDB::bind_method(D_METHOD("get_offset"), &AFCollider::get_offset);
	ClassDB::bind_method(D_METHOD("set_cloth_side", "value"), &AFCollider::set_cloth_side);
	ClassDB::bind_method(D_METHOD("get_cloth_side"), &AFCollider::get_cloth_side);
	ClassDB::bind_method(D_METHOD("set_layer", "value"), &AFCollider::set_layer);
	ClassDB::bind_method(D_METHOD("get_layer"), &AFCollider::get_layer);
	ClassDB::bind_method(D_METHOD("set_enabled", "value"), &AFCollider::set_enabled);
	ClassDB::bind_method(D_METHOD("get_enabled"), &AFCollider::get_enabled);
	ClassDB::bind_method(D_METHOD("to_dict"), &AFCollider::to_dict);
	ClassDB::bind_method(D_METHOD("from_dict", "dict"), &AFCollider::from_dict);

	ADD_PROPERTY(PropertyInfo(Variant::STRING, "collider_name"), "set_collider_name", "get_collider_name");
	ADD_PROPERTY(PropertyInfo(Variant::BOOL, "enabled"), "set_enabled", "get_enabled");
	ADD_PROPERTY(PropertyInfo(Variant::STRING, "bone"), "set_bone", "get_bone");
	ADD_PROPERTY(PropertyInfo(Variant::INT, "shape", PROPERTY_HINT_ENUM, "Sphere,Capsule,Box,Plane"), "set_shape", "get_shape");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "radius", PROPERTY_HINT_RANGE, "0,1,0.001,or_greater,suffix:m"), "set_radius", "get_radius");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "radius_end", PROPERTY_HINT_RANGE, "-1,1,0.001,or_greater,suffix:m"), "set_radius_end", "get_radius_end");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "height", PROPERTY_HINT_RANGE, "0,4,0.001,or_greater,suffix:m"), "set_height", "get_height");
	ADD_PROPERTY(PropertyInfo(Variant::VECTOR3, "size", PROPERTY_HINT_NONE, "suffix:m"), "set_size", "get_size");
	ADD_PROPERTY(PropertyInfo(Variant::TRANSFORM3D, "offset"), "set_offset", "get_offset");
	ADD_PROPERTY(PropertyInfo(Variant::INT, "layer", PROPERTY_HINT_LAYERS_3D_PHYSICS), "set_layer", "get_layer");
	ADD_PROPERTY(PropertyInfo(Variant::INT, "cloth_side", PROPERTY_HINT_ENUM, "Root,Radial,Nearest"), "set_cloth_side", "get_cloth_side");

	BIND_ENUM_CONSTANT(CLOTH_SIDE_ROOT);
	BIND_ENUM_CONSTANT(CLOTH_SIDE_RADIAL);
	BIND_ENUM_CONSTANT(CLOTH_SIDE_NEAREST);
	BIND_ENUM_CONSTANT(SHAPE_SPHERE);
	BIND_ENUM_CONSTANT(SHAPE_CAPSULE);
	BIND_ENUM_CONSTANT(SHAPE_BOX);
	BIND_ENUM_CONSTANT(SHAPE_PLANE);
}

static const char *kShapeNames[] = { "sphere", "capsule", "box", "plane" };

static Array vec_to_array(const Vector3 &v) {
	Array a;
	a.push_back(v.x);
	a.push_back(v.y);
	a.push_back(v.z);
	return a;
}

static Vector3 array_to_vec(const Variant &v, const Vector3 &def) {
	if (v.get_type() == Variant::VECTOR3) {
		return v;
	}
	const Array a = v;
	if (a.size() < 3) {
		return def;
	}
	return Vector3(float(a[0]), float(a[1]), float(a[2]));
}

Dictionary AFCollider::to_dict() const {
	Dictionary d;
	d["name"] = collider_name;
	d["bone"] = bone;
	d["shape"] = kShapeNames[int(shape)];
	d["radius"] = radius;
	if (radius_end >= 0.0f) {
		d["radius_end"] = radius_end;
	}
	d["height"] = height;
	d["size"] = vec_to_array(size);
	d["offset"] = vec_to_array(offset.origin);
	d["rotation_degrees"] = vec_to_array(offset.basis.get_euler() * (180.0 / Math::PI));
	d["layer"] = int64_t(layer);
	d["cloth_side"] = int64_t(cloth_side);
	d["enabled"] = enabled;
	return d;
}

void AFCollider::from_dict(const Dictionary &p_dict) {
	collider_name = p_dict.get("name", collider_name);
	bone = p_dict.get("bone", bone);
	if (p_dict.has("shape")) {
		const String s = String(p_dict["shape"]).to_lower();
		for (int i = 0; i < 4; i++) {
			if (s == kShapeNames[i]) {
				shape = Shape(i);
			}
		}
	}
	radius = p_dict.get("radius", radius);
	radius_end = p_dict.get("radius_end", radius_end);
	height = p_dict.get("height", height);
	if (p_dict.has("size")) {
		size = array_to_vec(p_dict["size"], size);
	}
	Vector3 euler;
	if (p_dict.has("rotation_degrees")) {
		euler = array_to_vec(p_dict["rotation_degrees"], Vector3()) * (Math::PI / 180.0);
	}
	offset = Transform3D(Basis::from_euler(euler), p_dict.has("offset") ? array_to_vec(p_dict["offset"], Vector3()) : Vector3());
	layer = uint32_t(int64_t(p_dict.get("layer", int64_t(layer))));
	cloth_side = ClothSide(int(int64_t(p_dict.get("cloth_side", int64_t(cloth_side)))));
	enabled = p_dict.get("enabled", enabled);
	emit_changed();
}

// ---------------------------------------------------------------------------------------------
// AFPreset

Ref<AFProfile> AFPreset::get_profile(const String &p_group) const {
	if (!profiles.has(p_group)) {
		return Ref<AFProfile>();
	}
	return profiles[p_group];
}

void AFPreset::_bind_methods() {
	ClassDB::bind_method(D_METHOD("set_profiles", "value"), &AFPreset::set_profiles);
	ClassDB::bind_method(D_METHOD("get_profiles"), &AFPreset::get_profiles);
	ClassDB::bind_method(D_METHOD("set_profile", "group", "profile"), &AFPreset::set_profile);
	ClassDB::bind_method(D_METHOD("get_profile", "group"), &AFPreset::get_profile);
	ADD_PROPERTY(PropertyInfo(Variant::DICTIONARY, "profiles"), "set_profiles", "get_profiles");
}

} // namespace godot
