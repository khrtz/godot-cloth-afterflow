extends SceneTree
## Runs the SpringBone port (bench/kagura/spring_bone.gd) on a test scene written by
## scripts/kagura/springbone_ref.py and writes its tips and rotations for the comparison with the C#
## transcription there. Not run by itself:
##
##   python scripts/kagura/springbone_ref.py
##   (runs: godot --headless --path . -s bench/kagura/test_chain.gd -- --case <case.json> --out <port.json>)
##
## The case gives a small skeleton (Godot axes), the springbone.json-style settings, and the body's
## world transform per frame. The springs start at frame 0 (SpringManager.Awake), then one
## UpdateDynamics per frame, as run.gd does on the dance.

const Spring := preload("res://bench/kagura/spring_bone.gd")


func _initialize() -> void:
	var args := _args()
	var case: Dictionary = JSON.parse_string(FileAccess.get_file_as_string(args["case"]))
	var sk := Skeleton3D.new()
	var bones: Array = case["skeleton"]
	for b in bones:
		sk.add_bone(b["name"])
	var n := bones.size()
	var sk_parent := PackedInt32Array()
	var local_pos := PackedVector3Array()
	var local_rot: Array = []
	for i in n:
		var b: Dictionary = bones[i]
		var r: Array = b["rest"]
		var q := Quaternion(r[3], r[4], r[5], r[6]).normalized()
		var p := Vector3(r[0], r[1], r[2])
		if int(b["parent"]) >= 0:
			sk.set_bone_parent(i, int(b["parent"]))
		sk.set_bone_rest(i, Transform3D(Basis(q), p))
		sk_parent.append(int(b["parent"]))
		local_pos.append(p)
		local_rot.append(q)

	var spring = Spring.new()
	spring.setup(case["config"], sk)
	for i in spring.bone.size():
		local_rot[spring.bone[i]] = spring.initial_local_rotation[i]
	var dirty := PackedInt32Array()
	var below := {}
	for b in n:
		if spring.index_of_bone.has(b) or below.has(sk_parent[b]):
			below[b] = true
			dirty.append(b)

	var gpos := PackedVector3Array()
	gpos.resize(n)
	var grot: Array = []
	grot.resize(n)
	var poses: Array = case["body_poses"]
	_compose(n, sk_parent, local_pos, local_rot, gpos, grot, poses[0])
	spring.initialize(sk, gpos, grot)
	var frames := []
	for k in range(1, poses.size()):
		_compose(n, sk_parent, local_pos, local_rot, gpos, grot, poses[k])
		spring.step(sk_parent, local_pos, local_rot, gpos, grot, dirty)
		var row := {}
		for i in spring.bone.size():
			var b: int = spring.bone[i]
			var t: Vector3 = spring.curr_tip[i]
			var pt: Vector3 = spring.prev_tip[i]
			var q: Quaternion = local_rot[b]
			row[sk.get_bone_name(b)] = {"tip": [t.x, t.y, t.z], "prev": [pt.x, pt.y, pt.z],
				"local_rotation": [q.x, q.y, q.z, q.w], "status": spring.collisions[i]}
		frames.append(row)
	var f := FileAccess.open(args["out"], FileAccess.WRITE)
	f.store_string(JSON.stringify({"case": case["case"], "frames": frames}))
	f.close()
	sk.free()
	quit()


func _compose(n: int, sk_parent: PackedInt32Array, local_pos: PackedVector3Array, local_rot: Array,
		gpos: PackedVector3Array, grot: Array, root: Array) -> void:
	for b in n:
		var p := sk_parent[b]
		if p < 0:
			gpos[b] = Vector3(root[0], root[1], root[2])
			grot[b] = Quaternion(root[3], root[4], root[5], root[6]).normalized()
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
