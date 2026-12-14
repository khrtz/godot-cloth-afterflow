// SMWind: a wind source. Blows along its -Z axis (the way a Node3D looks). Every SecondaryMotion in
// range adds it; radius 0 = everywhere.
#pragma once

#include <godot_cpp/classes/node3d.hpp>

namespace godot {

class SMWind : public Node3D {
	GDCLASS(SMWind, Node3D)

protected:
	static void _bind_methods();
	void _notification(int p_what);

public:
	static constexpr const char *kGroup = "secondary_motion_wind";

	float strength = 3.0f; // m/s^2 on particles with wind_scale 1
	float turbulence = 0.4f;
	float frequency = 0.6f; // Hz
	float radius = 0.0f; // m; 0 = everywhere
	bool enabled = true;

	void set_strength(float p_v) { strength = p_v; }
	float get_strength() const { return strength; }
	void set_turbulence(float p_v) { turbulence = p_v; }
	float get_turbulence() const { return turbulence; }
	void set_frequency(float p_v) { frequency = p_v; }
	float get_frequency() const { return frequency; }
	void set_radius(float p_v) { radius = p_v; }
	float get_radius() const { return radius; }
	void set_enabled(bool p_v) { enabled = p_v; }
	bool get_enabled() const { return enabled; }

	// Wind acceleration at a world position (0 outside the radius, fading over the last 20 %).
	Vector3 get_wind_at(const Vector3 &p_world) const;
};

} // namespace godot
