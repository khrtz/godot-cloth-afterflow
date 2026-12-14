extends RefCounted
## The two rigs that are measured on the same figure and course:
##   "afterflow": this addon (Afterflow), values in bench/afterflow_rig.json
##   "standard":  Godot's SpringBoneSimulator3D, assembled the way godot-springbone-rigkit does it
##                (bench/rigkit/, values in bench/standard_rig.json)
## Both use colliders made from the same measured body volumes (bench/character_rig.json "volumes").

const AFTERFLOW_JSON := "res://bench/afterflow_rig.json"
const STANDARD_JSON := "res://bench/standard_rig.json"
const SpringRigScript := preload("res://bench/rigkit/spring_rig.gd")
const SpringRigConfigScript := preload("res://bench/rigkit/spring_rig_config.gd")

## Volumes each group is measured against (and collides with).
const GROUP_VOLUMES := {
	"skirt": ["thigh_l", "thigh_r", "shin_l", "shin_r", "knee_l", "knee_r", "hips"],
	"hair": ["torso", "flank_l", "flank_r", "shoulders", "neck", "upperarm_l", "upperarm_r"],
	"cape": ["torso", "flank_l", "flank_r", "shoulders", "waist", "hips", "thigh_l", "thigh_r", "shin_l", "shin_r", "upperarm_l", "upperarm_r", "forearm_l", "forearm_r"],
}
## Small perturbations of the course (the solver is chaotic: one run says little): [collider radius
## change (m), figure offset (m)]; the same set as tests/core/test_cloth.cpp kPerturbations.
const PERTURBATIONS := [
	[0.0, Vector3.ZERO],
	[-0.001, Vector3.ZERO],
	[-0.0005, Vector3.ZERO],
	[0.0005, Vector3.ZERO],
	[0.001, Vector3.ZERO],
	[0.0, Vector3(0.001, 0.0, 0.0)],
	[0.0, Vector3(0.0, 0.0, 0.002)],
	[0.0, Vector3(0.003, 0.0, 0.003)],
]
## Shapes of the body under the cloth (pushed out from the cloth's axis); the limbs push to the
## side the cloth hangs from.
const RADIAL := ["hips", "waist", "torso", "flank_l", "flank_r", "shoulders", "neck", "head"]
const LAYER := {
	"thigh_l": 1, "thigh_r": 1, "shin_l": 1, "shin_r": 1, "knee_l": 1, "knee_r": 1, "hips": 1,
	"torso": 2, "flank_l": 2, "flank_r": 2, "shoulders": 2, "neck": 2, "head": 2,
	"upperarm_l": 4, "upperarm_r": 4, "forearm_l": 4, "forearm_r": 4,
	"waist": 8,
}


static func load_json(path: String) -> Dictionary:
	return JSON.parse_string(FileAccess.open(path, FileAccess.READ).get_as_text())


## Capsule placement of a volume in its bone's frame: [offset Transform3D, height end to end].
static func capsule_offset(v: Dictionary) -> Array:
	var a: Vector3 = v["a"]
	var b: Vector3 = v["b"]
	var d := b - a
	var y := d.normalized()
	var x := y.cross(Vector3.FORWARD if absf(y.z) < 0.9 else Vector3.RIGHT).normalized()
	var z := x.cross(y).normalized()
	return [Transform3D(Basis(x, y, z), (a + b) * 0.5), d.length()]


# ---------------------------------------------------------------------------------------------
# this addon

static func build_afterflow(fig, opts := {}) -> Node:
	var cfg := load_json(AFTERFLOW_JSON)
	var sm = ClassDB.instantiate("Afterflow")
	sm.name = "Afterflow"
	var groups: Array = []
	for gd in cfg["groups"]:
		var g = ClassDB.instantiate("AFGroup")
		g.from_dict(gd)
		if opts.has("no_links") and g.group_name in ["skirt", "cape"]:
			g.kind = 1   # KIND_CHAINS: no links between chains
		if opts.get("no_edges", false):
			g.edge_collision = false
		if opts.has("no_colliders"):
			g.collision_mask = 0
		groups.append(g)
	sm.groups = groups
	var cols: Array = []
	for v in fig.volumes:
		if not LAYER.has(v["name"]):
			continue
		var c = ClassDB.instantiate("AFCollider")
		c.collider_name = v["name"]
		c.bone = fig.skeleton.get_bone_name(v["bone"])
		c.layer = LAYER[v["name"]]
		if v["name"] in RADIAL:
			c.cloth_side = 1   # body under the cloth: out from the group's axis
		var grow: float = PERTURBATIONS[int(opts.get("perturb", 0))][0]
		if v["shape"] == "sphere":
			c.shape = 0
			c.radius = v["ra"] + grow
			c.offset = Transform3D(Basis(), v["a"])
		else:
			var co := capsule_offset(v)
			c.shape = 1
			c.radius = v["ra"] + grow
			c.radius_end = v["rb"] + grow
			c.height = float(co[1]) + 2.0 * maxf(v["ra"], v["rb"])
			c.offset = co[0]
		cols.append(c)
	sm.colliders = cols
	for k in cfg.get("node", {}).keys():
		sm.set(k, cfg["node"][k])
	for k in opts.get("set", {}).keys():
		sm.set(k, opts["set"][k])
	fig.skeleton.add_child(sm)
	return sm


# ---------------------------------------------------------------------------------------------
# Godot's SpringBoneSimulator3D through the rigkit

static func standard_config(fig) -> Dictionary:
	var cfg := load_json(STANDARD_JSON)
	var cols: Array = []
	for v in fig.volumes:
		if not LAYER.has(v["name"]):
			continue
		var d := {"name": v["name"], "bone": fig.skeleton.get_bone_name(v["bone"])}
		if v["shape"] == "sphere":
			d["shape"] = "sphere"
			d["radius"] = v["ra"]
			d["offset"] = [v["a"].x, v["a"].y, v["a"].z]
		else:
			var co := capsule_offset(v)
			var off: Transform3D = co[0]
			var e := off.basis.get_euler() * (180.0 / PI)
			d["shape"] = "capsule"
			d["radius"] = v["r"]   # one radius: the built-in capsule is not tapered
			d["height"] = float(co[1]) + 2.0 * float(v["r"])
			d["offset"] = [off.origin.x, off.origin.y, off.origin.z]
			d["rot_deg"] = [e.x, e.y, e.z]
		cols.append(d)
	cfg["colliders"] = cols
	for ch in cfg["chains"]:
		ch["colliders"] = GROUP_VOLUMES[ch["name"]]
	return cfg


static func build_standard(fig, opts := {}) -> Node:
	var rig = SpringRigScript.new()
	rig.name = "SpringRig"
	rig.build_on_ready = false
	rig.skeleton = fig.skeleton
	var cfg := standard_config(fig)
	if opts.has("no_colliders"):
		for ch in cfg["chains"]:
			ch["colliders"] = []
	rig.config = SpringRigConfigScript.from_dict(cfg)
	rig.inertia_target = fig
	fig.add_child(rig)
	rig.build()
	if rig.feeder != null:
		rig.feeder.auto_update = false
	return rig
