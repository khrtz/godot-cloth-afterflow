extends SceneTree
## Writes the shipped group presets to addons/afterflow/presets/<name>.tres (AFGroup resources with
## their AFProfile). The values for the pleated skirt, the long hair and the cape are the ones measured
## on the bench figure (bench/afterflow_rig.json); the others are derived from them.
##
##   godot --headless --path . -s bench/make_presets.gd
##
## The bone name patterns are examples: set root_pattern / member_pattern (or root_bones) for your rig.

const OUT := "res://addons/afterflow/presets/"

# profile values shared by all presets unless a preset changes them
const BASE := {
	"radius": 0.02, "friction": 0.3, "max_stretch": 0.03, "gravity_falloff": 0.9,
	"follow_move": 0.6, "follow_rotate": 0.6, "max_move_speed": 2.5, "max_rotate_speed_degrees": 240,
	"max_particle_speed": 6.0,
}

const PRESETS := {
	"skirt_pleated": {
		"group": {"name": "skirt", "root": "^skirt_c\\d+_1$", "member": "^skirt_c\\d+_\\d+$", "kind": "ring",
			"link_diagonal": true, "edge_collision": true, "collision_mask": 1,
			"sync_bones": ["thigh_l", "thigh_r"], "sync_strength": 0.5, "sync_spread_degrees": 110},
		"profile": {"stiffness": 6.0, "stiffness_curve": [[0, 1.0], [1, 0.5]], "drag": 3.0,
			"angle_limit_degrees": 75, "tether": 0.25, "tether_curve": [[0, 0.3], [1, 1.0]], "backstop": 0.03,
			"link_compliance": 0.00001, "link_max_stretch": 0.12, "link_max_compress": 0.7, "diagonal_compliance": 0.0001,
			"follow_move": 0.7, "follow_rotate": 0.7},
	},
	"skirt_long": {
		"group": {"name": "skirt", "root": "^skirt_c\\d+_1$", "member": "^skirt_c\\d+_\\d+$", "kind": "ring",
			"link_diagonal": true, "edge_collision": true, "collision_mask": 1,
			"sync_bones": ["thigh_l", "thigh_r"], "sync_strength": 0.5, "sync_spread_degrees": 110},
		"profile": {"stiffness": 4.0, "stiffness_curve": [[0, 1.0], [1, 0.35]], "drag": 2.5,
			"angle_limit_degrees": 70, "tether": 0.35, "tether_curve": [[0, 0.25], [1, 1.0]], "backstop": 0.03,
			"radius": 0.025, "link_compliance": 0.00001, "link_max_stretch": 0.10, "link_max_compress": 0.75,
			"diagonal_compliance": 0.0001, "follow_move": 0.65, "follow_rotate": 0.65},
	},
	"skirt_short": {
		"group": {"name": "skirt", "root": "^skirt_c\\d+_1$", "member": "^skirt_c\\d+_\\d+$", "kind": "ring",
			"link_diagonal": true, "edge_collision": true, "collision_mask": 1,
			"sync_bones": ["thigh_l", "thigh_r"], "sync_strength": 0.5, "sync_spread_degrees": 110},
		"profile": {"stiffness": 8.0, "stiffness_curve": [[0, 1.0], [1, 0.6]], "drag": 3.5,
			"angle_limit_degrees": 80, "tether": 0.15, "tether_curve": [[0, 0.3], [1, 1.0]], "backstop": 0.02,
			"radius": 0.018, "link_compliance": 0.00001, "link_max_stretch": 0.12, "link_max_compress": 0.6,
			"diagonal_compliance": 0.0001, "follow_move": 0.75, "follow_rotate": 0.75},
	},
	"hair_long": {
		"group": {"name": "hair", "root": "^hair_c\\d+_1$", "member": "^hair_c\\d+_\\d+$", "kind": "chains",
			"edge_collision": true, "collision_mask": 6},
		"profile": {"stiffness": 5.0, "stiffness_curve": [[0, 1.0], [1, 0.45]], "drag": 2.5, "radius": 0.022,
			"angle_limit_degrees": 80, "tether": 0.3, "tether_curve": [[0, 0.2], [1, 1.0]], "friction": 0.2},
	},
	"hair_short": {
		"group": {"name": "hair", "root": "^hair_c\\d+_1$", "member": "^hair_c\\d+_\\d+$", "kind": "chains",
			"edge_collision": false, "collision_mask": 2},
		"profile": {"stiffness": 9.0, "stiffness_curve": [[0, 1.0], [1, 0.7]], "drag": 4.0, "radius": 0.015,
			"angle_limit_degrees": 35, "tether": 0.06, "friction": 0.2, "follow_move": 0.8, "follow_rotate": 0.8},
	},
	"ponytail": {
		"group": {"name": "ponytail", "root": "^ponytail_1$", "member": "^ponytail_\\d+$", "kind": "chains",
			"edge_collision": true, "collision_mask": 6},
		"profile": {"stiffness": 3.5, "stiffness_curve": [[0, 1.0], [1, 0.4]], "drag": 1.6, "radius": 0.03,
			"angle_limit_degrees": 100, "tether": 0.35, "tether_curve": [[0, 0.2], [1, 1.0]], "friction": 0.2,
			"gravity_falloff": 0.6, "follow_move": 0.5, "follow_rotate": 0.5},
	},
	"cape": {
		"group": {"name": "cape", "root": "^cape_c\\d+_1$", "member": "^cape_c\\d+_\\d+$", "kind": "sheet",
			"link_diagonal": true, "edge_collision": true, "collision_mask": 7},
		"profile": {"stiffness": 4.0, "stiffness_curve": [[0, 1.0], [1, 0.45]], "drag": 2.0, "radius": 0.025,
			"angle_limit_degrees": 80, "tether": 0.35, "tether_curve": [[0, 0.2], [1, 1.0]], "backstop": 0.02,
			"link_compliance": 0.00001, "link_max_stretch": 0.10, "link_max_compress": 0.6, "diagonal_compliance": 0.0001,
			"follow_move": 0.55},
	},
	"ribbon": {
		"group": {"name": "ribbon", "root": "^ribbon_\\w+_1$", "member": "^ribbon_\\w+_\\d+$", "kind": "chains",
			"edge_collision": true, "collision_mask": 7},
		"profile": {"stiffness": 1.8, "stiffness_curve": [[0, 1.0], [1, 0.3]], "drag": 1.2, "radius": 0.012,
			"angle_limit_degrees": 120, "tether": 0.4, "tether_curve": [[0, 0.2], [1, 1.0]], "wind_scale": 1.6,
			"gravity_falloff": 0.5, "follow_move": 0.45, "follow_rotate": 0.45},
	},
	"accessory": {
		"group": {"name": "accessory", "root": "^acc_\\w+_1$", "member": "^acc_\\w+_\\d+$", "kind": "chains",
			"edge_collision": false, "collision_mask": 7},
		"profile": {"stiffness": 4.0, "drag": 2.0, "radius": 0.01, "angle_limit_degrees": 60, "tether": 0.05,
			"gravity_falloff": 0.0, "wind_scale": 0.5, "follow_move": 0.6, "follow_rotate": 0.6},
	},
}


func _initialize() -> void:
	DirAccess.make_dir_recursive_absolute(ProjectSettings.globalize_path(OUT))
	var failed := false
	for name in PRESETS:
		var spec: Dictionary = PRESETS[name]
		var gd: Dictionary = spec["group"].duplicate(true)
		var prof := BASE.duplicate(true)
		prof.merge(spec["profile"], true)
		gd["profile"] = prof
		var g = ClassDB.instantiate("AFGroup")
		g.from_dict(gd)
		g.resource_name = name
		var path: String = OUT + name + ".tres"
		var err := ResourceSaver.save(g, path)
		if err != OK:
			push_error("could not save %s (%d)" % [path, err])
			failed = true
		else:
			print("wrote ", path)
	quit(1 if failed else 0)
