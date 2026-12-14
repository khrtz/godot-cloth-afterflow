#include "sm_wind.h"

#include <godot_cpp/core/class_db.hpp>

namespace godot {

void SMWind::_bind_methods() {
	ClassDB::bind_method(D_METHOD("set_strength", "value"), &SMWind::set_strength);
	ClassDB::bind_method(D_METHOD("get_strength"), &SMWind::get_strength);
	ClassDB::bind_method(D_METHOD("set_turbulence", "value"), &SMWind::set_turbulence);
	ClassDB::bind_method(D_METHOD("get_turbulence"), &SMWind::get_turbulence);
	ClassDB::bind_method(D_METHOD("set_frequency", "value"), &SMWind::set_frequency);
	ClassDB::bind_method(D_METHOD("get_frequency"), &SMWind::get_frequency);
	ClassDB::bind_method(D_METHOD("set_radius", "value"), &SMWind::set_radius);
	ClassDB::bind_method(D_METHOD("get_radius"), &SMWind::get_radius);
	ClassDB::bind_method(D_METHOD("set_enabled", "value"), &SMWind::set_enabled);
	ClassDB::bind_method(D_METHOD("get_enabled"), &SMWind::get_enabled);
	ClassDB::bind_method(D_METHOD("get_wind_at", "world_position"), &SMWind::get_wind_at);
	ADD_PROPERTY(PropertyInfo(Variant::BOOL, "enabled"), "set_enabled", "get_enabled");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "strength", PROPERTY_HINT_RANGE, "0,50,0.01,or_greater,suffix:m/s²"), "set_strength", "get_strength");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "turbulence", PROPERTY_HINT_RANGE, "0,1,0.01"), "set_turbulence", "get_turbulence");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "frequency", PROPERTY_HINT_RANGE, "0,10,0.01,or_greater,suffix:Hz"), "set_frequency", "get_frequency");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "radius", PROPERTY_HINT_RANGE, "0,100,0.01,or_greater,suffix:m"), "set_radius", "get_radius");
}

void SMWind::_notification(int p_what) {
	if (p_what == NOTIFICATION_ENTER_TREE) {
		add_to_group(kGroup);
	} else if (p_what == NOTIFICATION_EXIT_TREE) {
		remove_from_group(kGroup);
	}
}

Vector3 SMWind::get_wind_at(const Vector3 &p_world) const {
	if (!enabled || strength <= 0.0f) {
		return Vector3();
	}
	const Transform3D g = get_global_transform();
	float k = 1.0f;
	if (radius > 0.0f) {
		const float d = g.origin.distance_to(p_world);
		if (d >= radius) {
			return Vector3();
		}
		const float edge = radius * 0.8f;
		if (d > edge) {
			k = 1.0f - (d - edge) / (radius - edge);
		}
	}
	return -g.basis.get_column(2).normalized() * (strength * k);
}

} // namespace godot
