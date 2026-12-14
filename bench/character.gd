extends Node3D
## The measuring figure: a Skeleton3D built from bench/character_rig.json (an MPFB2 body with chain
## bones for a skirt, back hair and a cape; see scripts/character/), posed procedurally by [method set_pose].
## Units are metres; the figure faces +Z and stands on y = 0. The chain bones are never posed here:
## only the solvers move them.
##
## The pose is given as rotations in the figure's frame applied on top of each bone's rest orientation
## (absolute, not relative to the parent), so a thigh swing does not depend on how the pelvis bone of
## this rig happens to be oriented.

const RIG_PATH := "res://bench/character_rig.json"

var skeleton: Skeleton3D
var data: Dictionary
var role := {}                      # role name -> bone index
var parents := PackedInt32Array()
var rest_global: Array[Transform3D] = []
var rest_local: Array[Transform3D] = []
var chains := {}                    # group -> Array of PackedInt32Array (bones, root to tip)
var end_lengths := {}               # group -> PackedFloat32Array (per chain)
var volumes: Array[Dictionary] = [] # {name, bone, shape, a, b, ra, rb} in bone-local coordinates
var _posed: Array[Transform3D] = []


func _init() -> void:
	name = "Figure"
	var f := FileAccess.open(RIG_PATH, FileAccess.READ)
	data = JSON.parse_string(f.get_as_text())
	skeleton = Skeleton3D.new()
	skeleton.name = "Skeleton3D"
	add_child(skeleton)
	var index := {}
	for b in data["bones"]:
		var i := skeleton.get_bone_count()
		skeleton.add_bone(b["name"])
		index[b["name"]] = i
		var p := -1 if b["parent"] == null else int(index[b["parent"]])
		parents.append(p)
		if p >= 0:
			skeleton.set_bone_parent(i, p)
		var r: Array = b["rest_global"]
		var g := Transform3D(Basis(Vector3(r[0], r[1], r[2]), Vector3(r[3], r[4], r[5]), Vector3(r[6], r[7], r[8])).orthonormalized(), Vector3(r[9], r[10], r[11]))
		rest_global.append(g)
		var l := g if p < 0 else rest_global[p].affine_inverse() * g
		rest_local.append(l)
		skeleton.set_bone_rest(i, l)
	skeleton.reset_bone_poses()
	for k in data["roles"].keys():
		role[k] = skeleton.find_bone(data["roles"][k])
	for gname in data["chains"].keys():
		var cs: Array = []
		for col in data["chains"][gname]["columns"]:
			var bones := PackedInt32Array()
			for n in col:
				bones.append(skeleton.find_bone(n))
			cs.append(bones)
		chains[gname] = cs
		var el := PackedFloat32Array()
		var per: Array = data["chains"][gname].get("end_lengths", [])
		for c in cs.size():
			el.append(float(per[c]) if c < per.size() else float(data["chains"][gname]["end_length"]))
		end_lengths[gname] = el
	for v in data["volumes"]:
		var d := {"name": v["name"], "bone": skeleton.find_bone(v["bone"]), "shape": v["shape"]}
		if v["shape"] == "sphere":
			var c: Array = v["center"]
			d["a"] = Vector3(c[0], c[1], c[2])
			d["b"] = d["a"]
			d["ra"] = float(v["radius"])
			d["rb"] = float(v["radius"])
		else:
			var a: Array = v["a"]
			var b: Array = v["b"]
			d["a"] = Vector3(a[0], a[1], a[2])
			d["b"] = Vector3(b[0], b[1], b[2])
			d["ra"] = float(v.get("radius_a", v["radius"]))
			d["rb"] = float(v.get("radius_b", v["radius"]))
			d["r"] = float(v["radius"])
		volumes.append(d)
	_posed.resize(skeleton.get_bone_count())


func volume(vname: String) -> Dictionary:
	for v in volumes:
		if v["name"] == vname:
			return v
	return {}


## World-space segment and radii of a volume in the current pose: [a, b, ra, rb].
func volume_world(v: Dictionary) -> Array:
	var g := skeleton.global_transform * skeleton.get_bone_global_pose(v["bone"])
	return [g * Vector3(v["a"]), g * Vector3(v["b"]), v["ra"], v["rb"]]


## Penetration depth of a world point into a volume in its world form ([method volume_world]); > 0 = inside.
static func depth_in(w: Array, p: Vector3) -> float:
	var a: Vector3 = w[0]
	var b: Vector3 = w[1]
	var ab := b - a
	var l2 := ab.length_squared()
	var t := 0.0 if l2 < 1e-12 else clampf((p - a).dot(ab) / l2, 0.0, 1.0)
	var r := lerpf(w[2], w[3], t)
	return r - p.distance_to(a + ab * t)


## Poses the body. Keys (all optional, radians and metres):
## phase (gait phase), amp (thigh swing), knee (largest knee bend), arm (arm swing), elbow,
## lean (forward lean of the torso), twist (pelvis yaw swing), bob (pelvis rise and fall),
## crouch (0..1), tuck (0..1, legs drawn up in the air), breath (0..1 idle breathing).
func set_pose(p: Dictionary) -> void:
	var ph: float = p.get("phase", 0.0)
	var amp: float = p.get("amp", 0.0)
	var knee: float = p.get("knee", 0.0)
	var arm: float = p.get("arm", 0.0)
	var elbow: float = p.get("elbow", 0.0)
	var lean: float = p.get("lean", 0.0)
	var twist: float = p.get("twist", 0.0)
	var bob: float = p.get("bob", 0.0)
	var crouch: float = p.get("crouch", 0.0)
	var tuck: float = p.get("tuck", 0.0)
	var breath: float = p.get("breath", 0.0)
	var over := {}
	var yaw := twist * sin(ph)
	over[role["hips"]] = Basis(Vector3.UP, yaw) * Basis(Vector3.RIGHT, lean * 0.4 + 0.35 * crouch)
	over[role["spine"]] = Basis(Vector3.UP, yaw * 0.5) * Basis(Vector3.RIGHT, lean * 0.7 + 0.45 * crouch)
	over[role["chest"]] = Basis(Vector3.UP, -yaw * 0.6) * Basis(Vector3.RIGHT, lean + 0.5 * crouch + 0.02 * breath)
	over[role["neck"]] = Basis(Vector3.RIGHT, lean * 0.6 + 0.3 * crouch)
	over[role["head"]] = Basis(Vector3.RIGHT, lean * 0.2 + 0.1 * crouch)
	for side in 2:
		var q := ph + (0.0 if side == 0 else PI)
		var s := "_l" if side == 0 else "_r"
		var phi := amp * sin(q) + 1.25 * crouch + 0.9 * tuck
		var kap := knee * maxf(0.0, cos(q)) + 2.3 * crouch + 1.6 * tuck
		over[role["upleg" + s]] = Basis(Vector3.RIGHT, -phi)
		over[role["leg" + s]] = Basis(Vector3.RIGHT, -phi + kap)
		over[role["foot" + s]] = Basis(Vector3.RIGHT, -0.25 * phi + 0.2 * kap - 0.9 * crouch)
		var psi := -arm * sin(q)   # arms swing against the leg of the same side
		over[role["upperarm" + s]] = Basis(Vector3.RIGHT, -psi + 0.15 * crouch) * Basis(Vector3.FORWARD, (0.06 if side == 0 else -0.06) * tuck)
		over[role["forearm" + s]] = Basis(Vector3.RIGHT, -psi - elbow + 0.15 * crouch)
	# pelvis height: rise and fall twice per cycle, drop when crouching
	var hips: int = role["hips"]
	var drop := 0.36 * crouch + 0.06 * tuck
	skeleton.set_bone_pose_position(hips, rest_local[hips].origin + Vector3(0, bob * cos(2.0 * ph) - drop, 0))
	var n := skeleton.get_bone_count()
	for b in n:
		var pa := parents[b]
		var pg := _posed[pa] if pa >= 0 else Transform3D()
		var lp := Transform3D(rest_local[b].basis, skeleton.get_bone_pose_position(b) if b == hips else rest_local[b].origin)
		var g := pg * lp
		if over.has(b):
			g.basis = (over[b] as Basis) * rest_global[b].basis
			skeleton.set_bone_pose_rotation(b, (pg.basis.inverse() * g.basis).get_rotation_quaternion())
		_posed[b] = g


## Animated (rest) world positions of a chain: the bone heads carried by the posed parent, then the tip.
func anim_chain_points(bones: PackedInt32Array, end_length: float) -> PackedVector3Array:
	var out := PackedVector3Array()
	var g := skeleton.global_transform * skeleton.get_bone_global_pose(parents[bones[0]])
	for b in bones:
		g = g * rest_local[b]
		out.append(g.origin)
	out.append(g * Vector3(0, end_length, 0))
	return out


## Shown world positions of a chain (after the modifiers): bone heads, then the tip.
func chain_points(bones: PackedInt32Array, end_length: float) -> PackedVector3Array:
	var out := PackedVector3Array()
	var xf := skeleton.global_transform
	var g := Transform3D()
	for b in bones:
		g = xf * skeleton.get_bone_global_pose(b)
		out.append(g.origin)
	out.append(g * Vector3(0, end_length, 0))
	return out
