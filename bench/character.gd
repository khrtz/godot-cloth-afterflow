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
	_load_clips()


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


## Poses the body from motion clips (bench/ual_clips.json, retargeted): [param blend] is a list of
## [clip name, time (s), weight]; the weights are normalised. Each body bone gets the weighted blend of
## the clips' rotations (relative to the library's rest pose, in the figure frame), applied on top of
## the figure's rest pose aligned to the library's for the limbs (the library rests in a T-pose).
## [param lift] moves the pelvis (figure frame, metres) on top of the clips' own pelvis motion.
func set_clip_pose(blend: Array, lift := Vector3.ZERO) -> void:
	var total := 0.0
	for e in blend:
		total += float(e[2])
	if total <= 0.0:
		return
	var deltas := {}
	var pelvis := Vector3.ZERO
	for e in blend:
		var w := float(e[2]) / total
		if w <= 0.0:
			continue
		var smp: Dictionary = _clip_sample(e[0], float(e[1]))
		pelvis += (smp["pelvis_pos"] as Vector3) * w
		for name in _ual_bones:
			var q: Quaternion = smp[name]
			if deltas.has(name):
				var acc: Quaternion = deltas[name]
				if acc.dot(q) < 0.0:
					q = -q
				deltas[name] = acc + q * w
			else:
				deltas[name] = q * w
	var over := {}
	for name in _ual_bones:
		var b: int = _ual_to_bone[name]
		var d: Quaternion = (deltas[name] as Quaternion).normalized()
		over[b] = Basis(d) * (_align[b] as Basis) * rest_global[b].basis
	var hips: int = role["hips"]
	var hip_target := rest_global[hips].origin + pelvis * _pelvis_scale + lift
	var n := skeleton.get_bone_count()
	for b in n:
		var pa := parents[b]
		var pg := _posed[pa] if pa >= 0 else Transform3D()
		var g := pg * rest_local[b]
		if b == hips:
			g.origin = hip_target
			skeleton.set_bone_pose_position(b, pg.affine_inverse() * hip_target)
		if over.has(b):
			g.basis = over[b]
			skeleton.set_bone_pose_rotation(b, (pg.basis.inverse() * g.basis).get_rotation_quaternion())
		_posed[b] = g


var _clips := {}
var _ual_bones: Array = []
var _ual_to_bone := {}
var _align := {}
var _pelvis_scale := 1.0
const CLIPS_PATH := "res://bench/ual_clips.json"
## Limbs whose rest direction is aligned to the library's before the clip rotations are applied.
const _ALIGNED := ["upperarm_l", "lowerarm_l", "hand_l", "upperarm_r", "lowerarm_r", "hand_r",
	"thigh_l", "calf_l", "foot_l", "ball_l", "thigh_r", "calf_r", "foot_r", "ball_r"]


func _load_clips() -> void:
	var d: Dictionary = JSON.parse_string(FileAccess.open(CLIPS_PATH, FileAccess.READ).get_as_text())
	for name in d["rest"].keys():
		var bone := skeleton.find_bone("head" if name == "Head" else name)
		if bone < 0:
			continue
		_ual_bones.append(name)
		_ual_to_bone[name] = bone
		var a := Basis()
		if name in _ALIGNED:
			var u: Array = d["rest"][name]["dir"]
			var ud := Vector3(u[0], u[1], u[2]).normalized()
			var md := rest_global[bone].basis.y.normalized()
			var ax := md.cross(ud)
			if ax.length() > 1e-6:
				a = Basis(ax.normalized(), md.angle_to(ud))
		_align[bone] = a
	var ph: Array = d["rest"]["pelvis"]["head"]
	_pelvis_scale = rest_global[role["hips"]].origin.y / float(ph[1])
	for c in d["clips"].keys():
		var frames: Array = []
		for f in d["clips"][c]["frames"]:
			var rec := {}
			for name in _ual_bones:
				var q: Array = f[name]
				rec[name] = Quaternion(q[0], q[1], q[2], q[3])
			var pp: Array = f["pelvis_pos"]
			rec["pelvis_pos"] = Vector3(pp[0], pp[1], pp[2])
			frames.append(rec)
		_clips[c] = {"length": float(d["clips"][c]["length"]), "frames": frames, "rate": float(d["rate"])}


func clip_length(clip: String) -> float:
	return _clips[clip]["length"]


## Time in a gait loop where the left thigh is furthest forward (to blend loops in step).
func loop_offset(clip: String) -> float:
	var c: Dictionary = _clips[clip]
	var best := -INF
	var at := 0.0
	var dir: Vector3 = rest_global[role["upleg_l"]].basis.y
	dir = (_align[role["upleg_l"]] as Basis) * dir
	for i in (c["frames"] as Array).size():
		var q: Quaternion = c["frames"][i]["thigh_l"]
		var z := (q * dir).z
		if z > best:
			best = z
			at = i / float(c["rate"])
	return at


## One clip at time t (clamped; loops are wrapped by the caller), interpolated between samples.
func _clip_sample(clip: String, t: float) -> Dictionary:
	var c: Dictionary = _clips[clip]
	var frames: Array = c["frames"]
	var f := clampf(t, 0.0, c["length"]) * float(c["rate"])
	var i := mini(int(f), frames.size() - 2)
	var u := clampf(f - i, 0.0, 1.0)
	var a: Dictionary = frames[i]
	var b: Dictionary = frames[i + 1]
	var out := {"pelvis_pos": (a["pelvis_pos"] as Vector3).lerp(b["pelvis_pos"], u)}
	for name in _ual_bones:
		out[name] = (a[name] as Quaternion).slerp(b[name], u)
	return out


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
