@tool
class_name SpringRigConfig
extends Resource
## The whole spring setup of one figure: chain groups and colliders. Build it in the inspector, or
## load it from JSON with [method from_json_file] / [method from_json_string] / [method from_dict].
##
## JSON form (every key but "root" is optional; lengths in model units):
## [codeblock]
## {
##   "chains": [{
##     "name": "skirt", "root": "^skirt_c\\d+_1$", "member": "^skirt_c\\d+_\\d+$", "min_len": 2,
##     "stiffness": [2.0, 0.9], "drag": 0.6, "gravity": 0.4, "gravity_dir": [0, -1, 0],
##     "radius": 0.015, "end_length": 0.1, "center": "node", "axis": "all",
##     "inertia": 0.05, "inertia_max": 0.6,
##     "colliders": ["thigh_l", "thigh_r", "floor"],
##     "overrides": { "^skirt_c00_1$": { "stiffness": [2.4, 1.2] } },
##     "rows": [{ "stiffness": 4.0, "drag": 0.6, "gravity": 0.05, "radius": 0.0 }, ...],
##     "stiffness_mul": 1.0
##   }],
##   "colliders": [
##     { "name": "thigh_l", "bone": "LeftUpLeg", "shape": "capsule", "radius": 0.06, "height": 0.45, "offset": [0, 0.22, 0] },
##     { "name": "knee_l", "bone": "LeftLeg", "shape": "sphere", "radius": 0.06 },
##     { "name": "floor", "shape": "plane", "offset": [0, 0.01, 0] }
##   ]
## }
## [/codeblock]
## "center" is "world", "node" or a bone name. "colliders" missing or "*" = all colliders; [] = none.
## "axis" is "all", "x", "y" or "z". "rot_deg" on a collider = Euler degrees (YXZ) in the bone frame.

@export var groups: Array[SpringChainGroup] = []
@export var colliders: Array[SpringColliderDef] = []

const _AXES := {"x": SkeletonModifier3D.ROTATION_AXIS_X, "y": SkeletonModifier3D.ROTATION_AXIS_Y,
	"z": SkeletonModifier3D.ROTATION_AXIS_Z, "all": SkeletonModifier3D.ROTATION_AXIS_ALL}


## Reads a JSON file (res://, user:// or an absolute path). Returns null and pushes an error on failure.
static func from_json_file(path: String) -> SpringRigConfig:
	if not FileAccess.file_exists(path):
		push_error("SpringRigConfig: no file at " + path)
		return null
	return from_json_string(FileAccess.get_file_as_string(path))


static func from_json_string(text: String) -> SpringRigConfig:
	var data = JSON.parse_string(text)
	if not data is Dictionary:
		push_error("SpringRigConfig: the JSON root must be an object")
		return null
	return from_dict(data)


static func from_dict(data: Dictionary) -> SpringRigConfig:
	var cfg := SpringRigConfig.new()
	for g in data.get("chains", []):
		if g is Dictionary:
			cfg.groups.append(group_from_dict(g))
	for c in data.get("colliders", []):
		if c is Dictionary:
			cfg.colliders.append(collider_from_dict(c))
	return cfg


static func group_from_dict(d: Dictionary) -> SpringChainGroup:
	var g := SpringChainGroup.new()
	apply_dict(g, d)
	return g


## Sets the fields of [param g] named by the JSON keys present in [param d] (others are kept).
static func apply_dict(g: SpringChainGroup, d: Dictionary) -> void:
	if d.has("name"):
		g.name = str(d["name"])
	if d.has("root"):
		g.root_pattern = str(d["root"])
	if d.has("member"):
		g.member_pattern = str(d["member"])
	if d.has("min_len"):
		g.min_length = int(d["min_len"])
	if d.has("stiffness"):
		var s = d["stiffness"]
		g.stiffness = Vector2(float(s[0]), float(s[1])) if s is Array else Vector2(float(s), float(s))
	if d.has("drag"):
		g.drag = float(d["drag"])
	if d.has("gravity"):
		g.gravity = float(d["gravity"])
	if d.has("gravity_dir"):
		g.gravity_direction = _vec3(d["gravity_dir"])
	if d.has("radius"):
		g.radius = float(d["radius"])
	if d.has("end_length"):
		g.end_length = float(d["end_length"])
	if d.has("center"):
		var c := str(d["center"])
		if c == "world":
			g.center = SpringChainGroup.Center.WORLD
		elif c == "node":
			g.center = SpringChainGroup.Center.NODE
		else:
			g.center = SpringChainGroup.Center.BONE
			g.center_bone = c
	if d.has("axis"):
		g.rotation_axis = axis_from_string(str(d["axis"]), g.rotation_axis)
	if d.has("inertia"):
		g.inertia_gain = float(d["inertia"])
	if d.has("inertia_max"):
		g.inertia_max = float(d["inertia_max"])
	if d.has("colliders"):
		var cl = d["colliders"]
		if cl is String and cl == "*":
			g.use_all_colliders = true
		else:
			g.use_all_colliders = false
			g.collider_names = PackedStringArray()
			for n in cl:
				g.collider_names.append(str(n))
	if d.has("overrides"):
		g.overrides = (d["overrides"] as Dictionary).duplicate(true)
	if d.has("rows"):
		var rs: Array[Dictionary] = []
		for r in d["rows"]:
			rs.append((r as Dictionary).duplicate())
		g.rows = rs
	if d.has("stiffness_mul"):
		g.stiffness_mul = float(d["stiffness_mul"])


static func collider_from_dict(d: Dictionary) -> SpringColliderDef:
	var c := SpringColliderDef.new()
	c.name = str(d.get("name", d.get("bone", "")))
	match str(d.get("shape", "capsule")):
		"sphere":
			c.shape = SpringColliderDef.Shape.SPHERE
		"plane":
			c.shape = SpringColliderDef.Shape.PLANE
		_:
			c.shape = SpringColliderDef.Shape.CAPSULE
	c.bone = str(d.get("bone", ""))
	c.radius = float(d.get("radius", c.radius))
	c.height = float(d.get("height", c.height))
	if d.has("offset"):
		c.offset = _vec3(d["offset"])
	if d.has("rot_deg"):
		c.rotation_degrees = _vec3(d["rot_deg"])
	return c


static func axis_from_string(s: String, fallback: int) -> int:
	return int(_AXES.get(s, fallback))


## Finds a group by name, or null.
func get_group(group_name: String) -> SpringChainGroup:
	for g in groups:
		if g.name == group_name:
			return g
	return null


## Finds a collider by name, or null.
func get_collider(collider_name: String) -> SpringColliderDef:
	for c in colliders:
		if c.name == collider_name:
			return c
	return null


static func _vec3(a) -> Vector3:
	return Vector3(float(a[0]), float(a[1]), float(a[2]))
