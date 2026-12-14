class_name AFRigkitImport
extends RefCounted
## Reads a godot-springbone-rigkit JSON (SpringBoneSimulator3D settings) into Afterflow groups and
## colliders.
##
##   var r := AFRigkitImport.load_file("res://rig.json")   # {"groups": [AFGroup], "colliders": [AFCollider]}
##   AFRigkitImport.apply(afterflow_node, "res://rig.json")
##
## What maps how (the two solvers differ, so the values are a starting point, not a match):
##   root / member / end_length / radius     the same
##   stiffness [root, tip]                    shape stiffness in Hz = 2.5 x stiffness, curve root to tip
##   drag                                     drag in 1/s = 5 x drag
##   gravity                                  gravity_scale = 2.5 x gravity (rigkit 0.4 = full gravity)
##   inertia                                  follow_move / follow_rotate = 1 - 6 x inertia (0.3 .. 0.95)
##   rows (per joint)                         curves of stiffness, drag and radius
##   colliders (per group, "*" or missing = all)  one layer bit per collider, the group's mask
##   overrides, axis, center, gravity_dir     not used (warned)

const STIFFNESS_HZ := 2.5
const DRAG_PER_S := 5.0
const GRAVITY_SCALE := 2.5


static func load_file(path: String) -> Dictionary:
	var f := FileAccess.open(path, FileAccess.READ)
	if f == null:
		push_error("AFRigkitImport: cannot open " + path)
		return {}
	var data = JSON.parse_string(f.get_as_text())
	if typeof(data) != TYPE_DICTIONARY:
		push_error("AFRigkitImport: not a JSON object: " + path)
		return {}
	return from_dict(data)


static func apply(node: Node, path: String) -> bool:
	var r := load_file(path)
	if r.is_empty():
		return false
	node.set("groups", r["groups"])
	node.set("colliders", r["colliders"])
	return true


static func from_dict(data: Dictionary) -> Dictionary:
	var colliders: Array = []
	var bit_of := {}
	for cd in data.get("colliders", []):
		var c = ClassDB.instantiate("AFCollider")
		var name := str(cd.get("name", cd.get("bone", "")))
		c.collider_name = name
		c.bone = str(cd.get("bone", ""))
		var radius := float(cd.get("radius", 0.05))
		var height := float(cd.get("height", 0.3))
		var offset := Transform3D()
		if cd.has("rot_deg"):
			var r: Array = cd["rot_deg"]
			offset.basis = Basis.from_euler(Vector3(deg_to_rad(float(r[0])), deg_to_rad(float(r[1])), deg_to_rad(float(r[2]))), EULER_ORDER_YXZ)
		if cd.has("offset"):
			var o: Array = cd["offset"]
			offset.origin = Vector3(float(o[0]), float(o[1]), float(o[2]))
		match str(cd.get("shape", "capsule")):
			"sphere":
				c.shape = 0
			"plane":
				c.shape = 3
			"box":
				c.shape = 2
				if cd.has("size"):
					var s: Array = cd["size"]
					c.size = Vector3(float(s[0]), float(s[1]), float(s[2]))
			_:
				c.shape = 1
		c.radius = radius
		c.height = height
		c.offset = offset
		var bit := colliders.size()
		if bit < 32:
			c.layer = 1 << bit
			bit_of[name] = 1 << bit
		else:
			push_warning("AFRigkitImport: more than 32 colliders; '%s' shares the last layer" % name)
			c.layer = 1 << 31
			bit_of[name] = 1 << 31
		colliders.append(c)
	var groups: Array = []
	for gd in data.get("chains", []):
		groups.append(_group(gd, bit_of))
	return {"groups": groups, "colliders": colliders}


static func _group(d: Dictionary, bit_of: Dictionary) -> Object:
	var g = ClassDB.instantiate("AFGroup")
	g.group_name = str(d.get("name", "group"))
	g.root_pattern = str(d.get("root", ""))
	g.member_pattern = str(d.get("member", ""))
	if d.has("end_length"):
		g.end_length = float(d["end_length"])
	var p = ClassDB.instantiate("AFProfile")
	var stiff = d.get("stiffness", [1.0, 1.0])
	var s_root := float(stiff[0]) if stiff is Array else float(stiff)
	var s_tip := float(stiff[1]) if stiff is Array and stiff.size() > 1 else s_root
	s_root *= float(d.get("stiffness_mul", 1.0))
	s_tip *= float(d.get("stiffness_mul", 1.0))
	p.stiffness = s_root * STIFFNESS_HZ
	if s_root > 0.0 and absf(s_tip - s_root) > 1e-6:
		p.stiffness_curve = _line(1.0, s_tip / s_root)
	p.drag = float(d.get("drag", 0.4)) * DRAG_PER_S
	p.gravity_scale = float(d.get("gravity", 0.4)) * GRAVITY_SCALE
	p.radius = float(d.get("radius", 0.02))
	var inertia := float(d.get("inertia", 0.05))
	p.follow_move = clampf(1.0 - 6.0 * inertia, 0.3, 0.95)
	p.follow_rotate = p.follow_move
	if d.has("rows"):
		var rows: Array = d["rows"]
		if rows.size() >= 2:
			p.stiffness_curve = _from_rows(rows, "stiffness", s_root)
			p.drag_curve = _from_rows(rows, "drag", float(d.get("drag", 0.4)))
			p.radius_curve = _from_rows(rows, "radius", p.radius)
	g.profile = p
	if d.has("colliders"):
		var cl = d["colliders"]
		if cl is Array:
			var mask := 0
			for n in cl:
				if bit_of.has(str(n)):
					mask |= int(bit_of[str(n)])
				else:
					push_warning("AFRigkitImport: group '%s' lists an unknown collider '%s'" % [g.group_name, n])
			g.collision_mask = mask
	for k in ["overrides", "axis", "gravity_dir"]:
		if d.has(k):
			push_warning("AFRigkitImport: group '%s': '%s' is not converted" % [g.group_name, k])
	if str(d.get("center", "node")) not in ["node", "world"]:
		push_warning("AFRigkitImport: group '%s': a center bone is not converted (set Afterflow.center_bone)" % g.group_name)
	return g


static func _line(a: float, b: float) -> Curve:
	var c := Curve.new()
	c.max_value = maxf(1.0, maxf(a, b))
	c.add_point(Vector2(0, a), 0, 0, Curve.TANGENT_LINEAR, Curve.TANGENT_LINEAR)
	c.add_point(Vector2(1, b), 0, 0, Curve.TANGENT_LINEAR, Curve.TANGENT_LINEAR)
	return c


static func _from_rows(rows: Array, key: String, base: float) -> Curve:
	var c := Curve.new()
	var vals: Array = []
	for r in rows:
		vals.append(float((r as Dictionary).get(key, base)) / maxf(base, 1e-6))
	c.max_value = maxf(1.0, vals.max())
	for i in vals.size():
		c.add_point(Vector2(float(i) / float(vals.size() - 1), vals[i]), 0, 0, Curve.TANGENT_LINEAR, Curve.TANGENT_LINEAR)
	return c
