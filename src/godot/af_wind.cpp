#include "af_wind.h"

#include <godot_cpp/core/class_db.hpp>

namespace godot {

void AFWind::_bind_methods() {
	ClassDB::bind_method(D_METHOD("set_strength", "value"), &AFWind::set_strength);
	ClassDB::bind_method(D_METHOD("get_strength"), &AFWind::get_strength);
	ClassDB::bind_method(D_METHOD("set_turbulence", "value"), &AFWind::set_turbulence);
	ClassDB::bind_method(D_METHOD("get_turbulence"), &AFWind::get_turbulence);
	ClassDB::bind_method(D_METHOD("set_frequency", "value"), &AFWind::set_frequency);
	ClassDB::bind_method(D_METHOD("get_frequency"), &AFWind::get_frequency);
	ClassDB::bind_method(D_METHOD("set_radius", "value"), &AFWind::set_radius);
	ClassDB::bind_method(D_METHOD("get_radius"), &AFWind::get_radius);
	ClassDB::bind_method(D_METHOD("set_enabled", "value"), &AFWind::set_enabled);
	ClassDB::bind_method(D_METHOD("get_enabled"), &AFWind::get_enabled);
	ClassDB::bind_method(D_METHOD("get_wind_at", "world_position"), &AFWind::get_wind_at);
	ADD_PROPERTY(PropertyInfo(Variant::BOOL, "enabled"), "set_enabled", "get_enabled");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "strength", PROPERTY_HINT_RANGE, "0,50,0.01,or_greater,suffix:m/s²"), "set_strength", "get_strength");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "turbulence", PROPERTY_HINT_RANGE, "0,1,0.01"), "set_turbulence", "get_turbulence");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "frequency", PROPERTY_HINT_RANGE, "0,10,0.01,or_greater,suffix:Hz"), "set_frequency", "get_frequency");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "radius", PROPERTY_HINT_RANGE, "0,100,0.01,or_greater,suffix:m"), "set_radius", "get_radius");
}

void AFWind::_notification(int p_what) {
	if (p_what == NOTIFICATION_ENTER_TREE) {
		add_to_group(kGroup);
	} else if (p_what == NOTIFICATION_EXIT_TREE) {
		remove_from_group(kGroup);
	}
}

Vector3 AFWind::get_wind_at(const Vector3 &p_world) const {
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
