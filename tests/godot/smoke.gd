extends SceneTree
## Headless smoke test: the extension loads, a SecondaryMotion builds chains from a regex on a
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
	check(ClassDB.class_exists("SecondaryMotion"), "SecondaryMotion is registered")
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
	var sm = ClassDB.instantiate("SecondaryMotion")
	var g = ClassDB.instantiate("SMGroup")
	g.group_name = "skirt"
	g.root_pattern = r"^skirt_c\d+_1$"
	g.member_pattern = r"^skirt_c\d+_\d+$"
	g.profile = ClassDB.instantiate("SMProfile")
	sm.groups = [g]
	var col = ClassDB.instantiate("SMCollider")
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
	print("smoke: %d failure(s)" % failures)
	quit(1 if failures > 0 else 0)
