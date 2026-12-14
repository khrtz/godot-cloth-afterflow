extends SceneTree
## Plays the KAGURA dance on the figure (headless) and records every bone, for the renders and the
## measures (scripts/kagura/render.py, measure.py, check_mesh_pen.py).
##
##   godot --headless --path . -s bench/kagura/run.gd -- --rig rigid|springbone \
##       [--from <s>] [--to <s>] [--fps 30] [--settle 2] [--hz 60] [--out out/kagura/rec_<rig>]
##
##   rigid        the dance only; the author's swinging bones (DB_*) keep their rotation in the scene
##   springbone   the baseline: UnityChanSpringBone with the author's prefab settings
##                (bench/kagura/spring_bone.gd), one step per 1/60 s like its SpringManager
##
## Both take the demo scene's overrides on the figure (springbone.json "scene": seven skirt bones above
## the springs turned 2 to 13 degrees from the prefab).
##
## --hz: SpringManager steps once per displayed frame (LateUpdate) with a fixed 1/60 s, whatever the
## frame rate; --hz plays the dance at that display rate (30, 60, 120, 240; the dance's 60 Hz samples
## interpolated) to show what the same scene does on another display. 60 is the baseline.
##
## Needs out/kagura/dance_bound.f32 (scripts/kagura/bind_dance.py) and, for springbone,
## out/kagura/springbone.json (scripts/kagura/read_prefab.py).
## The simulation runs at 60 Hz on the dance's 60 Hz samples; before --from it holds the first frame for
## --settle seconds (not recorded) so the chains start at rest. Records at --fps (a divisor of --hz).
##
## Output <out>.f32: per recorded frame, per bone (all 251, skeleton order) the global transform in
## skeleton space as position (3) and quaternion (4), float32. <out>.json: bone names and parents, the
## frame times, the rig, the collisions per frame (spring bones whose tip was pushed), the step time.
## (c) Unity Technologies Japan/UCL (the figure and the dance).

const Kagura := preload("res://bench/kagura/kagura.gd")
const Spring := preload("res://bench/kagura/spring_bone.gd")
const RATE := 60


func _initialize() -> void:
	var args := _args()
	var rig: String = args.get("rig", "rigid")
	if not Kagura.check_data():
		quit(1)
		return
	var model := Kagura.load_fbx(Kagura.MODEL)
	var sk := Kagura.skeleton_of(model)
	var n := sk.get_bone_count()
	var sk_parent := PackedInt32Array()
	var local_pos := PackedVector3Array()
	var local_rot: Array = []
	for b in n:
		var p := sk.get_bone_parent(b)
		if p >= b:
			push_error("bone %d has parent %d after it" % [b, p])
			quit(1)
			return
		sk_parent.append(p)
		local_pos.append(sk.get_bone_rest(b).origin)
		local_rot.append(sk.get_bone_rest(b).basis.get_rotation_quaternion())

	var meta: Dictionary = JSON.parse_string(FileAccess.get_file_as_string(Kagura.out_dir() + "dance_bound.json"))
	var bound := PackedInt32Array()
	for name in meta["bones"]:
		bound.append(sk.find_bone(name))
	var hips := sk.find_bone("CH_Hips")
	var per := bound.size() * 4 + 3
	var dance := FileAccess.get_file_as_bytes(Kagura.out_dir() + "dance_bound.f32").to_float32_array()
	var frames: int = meta["frames"]

	var spring = null
	var dirty := PackedInt32Array()
	var cfg: Dictionary = JSON.parse_string(FileAccess.get_file_as_string(Kagura.out_dir() + "springbone.json"))
	var scene_rot: Dictionary = cfg.get("scene", {}).get("local_rotations", {})
	for name in scene_rot:
		var r: Array = scene_rot[name]
		local_rot[sk.find_bone(name)] = Quaternion(r[0], r[1], r[2], r[3]).normalized()
	if rig == "springbone":
		spring = Spring.new()
		spring.setup(cfg, sk)
		for i in spring.bone.size():
			local_rot[spring.bone[i]] = spring.initial_local_rotation[i]
		var below := {}
		for b in n:
			if spring.index_of_bone.has(b) or below.has(sk_parent[b]):
				below[b] = true
				dirty.append(b)
	elif rig != "rigid":
		push_error("--rig rigid|springbone")
		quit(1)
		return

	var f0 := clampi(int(round(float(args.get("from", "0")) * RATE)), 0, frames - 1)
	var f1 := clampi(int(round(float(args.get("to", str(frames / float(RATE)))) * RATE)), f0, frames - 1)
	var fps := int(args.get("fps", "30"))
	var hz := int(args.get("hz", str(RATE)))
	if hz <= 0 or hz % fps != 0:
		push_error("--hz must be a multiple of --fps")
		quit(1)
		return
	var every := hz / fps
	var settle := int(round(float(args.get("settle", "2")) * hz))
	var out: String = args.get("out", Kagura.out_dir() + "rec_" + rig)

	var gpos := PackedVector3Array()
	gpos.resize(n)
	var grot: Array = []
	grot.resize(n)
	var rec := PackedFloat32Array()
	var times := PackedFloat32Array()
	var hits := PackedInt32Array()
	var usec := 0
	var steps := 0

	_pose(dance, f0, per, bound, hips, local_rot, local_pos)
	_compose(n, sk_parent, local_pos, local_rot, gpos, grot)
	if spring != null:
		spring.initialize(sk, gpos, grot)
	var last := (f1 - f0) * hz / RATE
	for s in range(-settle, last + 1):
		var num := f0 * hz + maxi(s, 0) * RATE   # the dance frame is num / hz
		var f := num / hz
		if num % hz == 0:
			_pose(dance, f, per, bound, hips, local_rot, local_pos)
		else:
			_pose_between(dance, f, (num % hz) / float(hz), per, bound, hips, local_rot, local_pos)
		_compose(n, sk_parent, local_pos, local_rot, gpos, grot)
		if spring != null:
			var t0 := Time.get_ticks_usec()
			spring.step(sk_parent, local_pos, local_rot, gpos, grot, dirty)
			usec += Time.get_ticks_usec() - t0
			steps += 1
		if s >= 0 and s % every == 0:
			times.append(num / float(hz * RATE))
			for b in n:
				var p: Vector3 = gpos[b]
				var q: Quaternion = grot[b]
				rec.append_array([p.x, p.y, p.z, q.x, q.y, q.z, q.w])
			var h := 0
			if spring != null:
				for c in spring.collisions:
					h += 1 if c != 0 else 0
			hits.append(h)
		if s > 0 and s % (hz * 30) == 0:
			print("[kagura] %s t=%.0f s" % [rig, num / float(hz * RATE)])

	var fa := FileAccess.open(out + ".f32", FileAccess.WRITE)
	if fa == null:   # a script error here would leave the headless run hanging
		push_error("cannot write %s.f32 (does the folder exist?)" % out)
		model.free()
		quit(1)
		return
	fa.store_buffer(rec.to_byte_array())
	fa.close()
	var names := []
	for b in n:
		names.append(sk.get_bone_name(b))
	var info := {"rig": rig, "fps": hz / every, "sim_rate": hz, "sim_step_s": 1.0 / RATE, "scene_overrides": scene_rot.keys(), "from": f0 / float(RATE), "to": f1 / float(RATE),
		"settle_s": settle / float(hz), "frames": times.size(), "bones": names, "parents": Array(sk_parent),
		"times": Array(times), "tips_pushed": Array(hits), "layout": "per frame, per bone: px py pz qx qy qz qw (skeleton space)",
		"step_usec_mean": usec / float(maxi(steps, 1)), "floor_offset_m": meta.get("floor_offset_m", 0.0),
		"credit": "(c) Unity Technologies Japan/UCL"}
	var fj := FileAccess.open(out + ".json", FileAccess.WRITE)
	fj.store_string(JSON.stringify(info))
	fj.close()
	model.free()
	print("[kagura] %s: %d frames %.2f..%.2f s -> %s.f32 (step %.0f us)" % [rig, times.size(), info["from"], info["to"], out, info["step_usec_mean"]])
	quit()


func _pose(dance: PackedFloat32Array, f: int, per: int, bound: PackedInt32Array, hips: int,
		local_rot: Array, local_pos: PackedVector3Array) -> void:
	var k := f * per
	for i in bound.size():
		local_rot[bound[i]] = Quaternion(dance[k], dance[k + 1], dance[k + 2], dance[k + 3])
		k += 4
	local_pos[hips] = Vector3(dance[k], dance[k + 1], dance[k + 2])


## Between dance frames f and f + 1 (display rates above 60 Hz): slerp the rotations, lerp the hips.
func _pose_between(dance: PackedFloat32Array, f: int, w: float, per: int, bound: PackedInt32Array, hips: int,
		local_rot: Array, local_pos: PackedVector3Array) -> void:
	var k := f * per
	var k2 := (f + 1) * per
	for i in bound.size():
		var a := Quaternion(dance[k], dance[k + 1], dance[k + 2], dance[k + 3])
		var b := Quaternion(dance[k2], dance[k2 + 1], dance[k2 + 2], dance[k2 + 3])
		local_rot[bound[i]] = a.slerp(b, w)
		k += 4
		k2 += 4
	local_pos[hips] = Vector3(dance[k], dance[k + 1], dance[k + 2]).lerp(Vector3(dance[k2], dance[k2 + 1], dance[k2 + 2]), w)


func _compose(n: int, sk_parent: PackedInt32Array, local_pos: PackedVector3Array, local_rot: Array,
		gpos: PackedVector3Array, grot: Array) -> void:
	for b in n:
		var p := sk_parent[b]
		if p < 0:
			gpos[b] = local_pos[b]
			grot[b] = local_rot[b]
		else:
			var pr: Quaternion = grot[p]
			gpos[b] = gpos[p] + pr * local_pos[b]
			grot[b] = pr * (local_rot[b] as Quaternion)


func _args() -> Dictionary:
	var a := OS.get_cmdline_user_args()
	var d := {}
	var i := 0
	while i < a.size():
		if a[i].begins_with("--") and i + 1 < a.size():
			d[a[i].substr(2)] = a[i + 1]
			i += 2
		else:
			i += 1
	return d
