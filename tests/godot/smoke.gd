extends SceneTree
## Headless smoke test: the extension loads, a Afterflow builds chains from a regex on a
## procedural skeleton, steps without NaN, and reset() acts in the frame it is called.
##   godot --headless --path . -s tests/godot/smoke.gd

var failures := 0


func check(cond: bool, what: String) -> void:
	if cond:
		print("  ok   ", what)
	else:
		print("  FAIL ", what)
		failures += 1


func _initialize() -> void:
	_main.call_deferred()


func _main() -> void:
	check(ClassDB.class_exists("Afterflow"), "Afterflow is registered")
	var root3d := Node3D.new()
	root.add_child(root3d)
	var sk := Skeleton3D.new()
	root3d.add_child(sk)
	sk.add_bone("hips")
	sk.set_bone_rest(0, Transform3D(Basis(), Vector3(0, 1, 0)))
	var down := Basis(Vector3(0, 0, 1), PI)
	for c in 8:
		var th := TAU * c / 8.0
		var parent := 0
		for k in 4:
			var i := sk.get_bone_count()
			sk.add_bone("skirt_c%d_%d" % [c, k + 1])
			sk.set_bone_parent(i, parent)
			var t := Transform3D(down, Vector3(sin(th), 0, cos(th)) * 0.15) if k == 0 else Transform3D(Basis(), Vector3(0, 0.1, 0))
			sk.set_bone_rest(i, t)
			parent = i
	sk.reset_bone_poses()
	var sm = ClassDB.instantiate("Afterflow")
	var g = ClassDB.instantiate("AFGroup")
	g.group_name = "skirt"
	g.root_pattern = r"^skirt_c\d+_1$"
	g.member_pattern = r"^skirt_c\d+_\d+$"
	g.profile = ClassDB.instantiate("AFProfile")
	sm.groups = [g]
	var col = ClassDB.instantiate("AFCollider")
	col.bone = "hips"
	col.shape = 1
	col.radius = 0.07
	col.height = 0.6
	col.offset = Transform3D(Basis(), Vector3(0.06, -0.3, 0))
	sm.colliders = [col]
	sk.add_child(sm)
	for f in 30:
		root3d.position.x += 0.05
		await process_frame
	var st: Dictionary = sm.get_stats()
	check(st["built"], "built")
	check(st["chains"] == 8, "8 chains found (got %d)" % st["chains"])
	check(st["particles"] == 40, "40 particles")
	check(st["links"] > 0, "ring links made (%d)" % st["links"])
	var finite := true
	for pts in sm.get_chain_points():
		for p in pts:
			finite = finite and is_finite(p.x) and is_finite(p.y) and is_finite(p.z)
	check(finite, "positions are finite")
	# teleport: 10 m in one frame resets in that frame
	root3d.position.x += 10.0
	await process_frame
	var worst := 0.0
	var anim: Array = sm.get_chain_anim_points()
	var shown: Array = sm.get_chain_points()
	for c in shown.size():
		for j in shown[c].size():
			worst = maxf(worst, shown[c][j].distance_to(anim[c][j]))
	check(sm.get_stats()["teleported"], "teleport detected")
	check(worst < 0.002, "snapped to the animated pose in the same frame (%.4f m)" % worst)
	await _features(sk, sm)
	print("smoke: %d failure(s)" % failures)
	quit(1 if failures > 0 else 0)


## The pieces around the solver: ring detection, presets, timed preset switching, the server batch with
## several skeletons, distance sleep with a restart from the animated pose, the rigkit import.
func _features(sk: Skeleton3D, sm) -> void:
	var d: Dictionary = sm.get_debug_data()
	check(d["chain_kinds"].size() == 8 and d["chain_kinds"][0] == 1, "the 8 chains round the hips are found as a ring")
	# presets
	var names := ["skirt_pleated", "skirt_long", "skirt_short", "hair_long", "hair_short", "ponytail", "cape", "ribbon", "accessory"]
	var loaded := 0
	for n in names:
		var r = load("res://addons/afterflow/presets/%s.tres" % n)
		if r != null and r.is_class("AFGroup") and r.profile != null:
			loaded += 1
	check(loaded == names.size(), "presets load (%d / %d)" % [loaded, names.size()])
	# timed preset switching: stiffer profile over 0.2 s
	var preset = ClassDB.instantiate("AFPreset")
	var stiff = ClassDB.instantiate("AFProfile")
	stiff.stiffness = 12.0
	preset.set_profile("skirt", stiff)
	sm.transition_to(preset, 0.2)
	for f in 20:
		await process_frame
	check(is_finite(sm.get_chain_points()[0][-1].x), "preset switch over time stays finite")
	# server: a second skeleton is solved in the same batch
	var srv = Engine.get_singleton("AfterflowServer")
	check(srv != null, "AfterflowServer singleton")
	var sk2 := sk.duplicate() as Skeleton3D
	sk.get_parent().add_child(sk2)
	for f in 5:
		await process_frame
	check(srv.get_last_batch_size() >= 2, "server solved %d figures in one batch" % srv.get_last_batch_size())
	# distance sleep: no camera here, so place one far away and back
	var cam := Camera3D.new()
	sk.get_parent().add_child(cam)
	cam.current = true
	cam.global_position = sk.global_position + Vector3(0, 0, 100)
	sm.sleep_distance = 20.0
	for f in 3:
		await process_frame
	check(sm.is_sleeping(), "asleep beyond the sleep distance")
	cam.global_position = sk.global_position + Vector3(0, 0, 3)
	await process_frame
	var worst := 0.0
	var anim: Array = sm.get_chain_anim_points()
	var shown: Array = sm.get_chain_points()
	for c in shown.size():
		for j in shown[c].size():
			worst = maxf(worst, shown[c][j].distance_to(anim[c][j]))
	check(not sm.is_sleeping() and worst < 0.002, "awake again from the animated pose (%.4f m)" % worst)
	sm.sleep_distance = 0.0
	# rigkit import
	var Import = load("res://addons/afterflow/rigkit_import.gd")
	var r: Dictionary = Import.from_dict({"chains": [{"name": "skirt", "root": r"^skirt_c\d+_1$", "member": r"^skirt_c\d+_\d+$",
		"stiffness": [2.0, 0.9], "drag": 0.6, "gravity": 0.4, "radius": 0.015, "colliders": ["hips"]}],
		"colliders": [{"name": "hips", "bone": "hips", "shape": "capsule", "radius": 0.07, "height": 0.6, "offset": [0.06, -0.3, 0]}]})
	check(r["groups"].size() == 1 and r["colliders"].size() == 1, "rigkit JSON converted")
	var g0 = r["groups"][0]
	check(absf(g0.profile.stiffness - 5.0) < 1e-4 and g0.collision_mask == 1, "rigkit stiffness and collider mask mapped")
	var sm2 = ClassDB.instantiate("Afterflow")
	sm2.groups = r["groups"]
	sm2.colliders = r["colliders"]
	sk2.add_child(sm2)
	for f in 5:
		await process_frame
	check(sm2.get_stats()["chains"] == 8, "the converted rig builds (8 chains)")
