@tool
extends EditorNode3DGizmoPlugin
## Draws an Afterflow node's chains on the selected node: the chain segments coloured by the kind of
## their group (hair chains, skirt rings, cape sheets), the joints with their collision radius, the
## links between neighbouring chains (straight and diagonal) and the colliders.

const KIND_COLORS := [Color(1.0, 0.85, 0.35), Color(0.35, 0.85, 1.0), Color(1.0, 0.45, 0.6)]
const RADIUS_COLOR := Color(0.55, 1.0, 0.55, 0.6)
const LINK_COLOR := Color(0.2, 0.7, 1.0, 0.8)
const DIAGONAL_COLOR := Color(0.4, 0.4, 1.0, 0.45)
const COLLIDER_COLOR := Color(1.0, 0.55, 0.15, 0.85)
const CIRCLE_SEGMENTS := 16


func _init() -> void:
	for i in KIND_COLORS.size():
		create_material("kind_%d" % i, KIND_COLORS[i], false, true)
	create_material("radius", RADIUS_COLOR, false, true)
	create_material("link", LINK_COLOR, false, true)
	create_material("diagonal", DIAGONAL_COLOR, false, true)
	create_material("collider", COLLIDER_COLOR, false, true)


func _get_gizmo_name() -> String:
	return "Afterflow"


func _has_gizmo(node: Node3D) -> bool:
	return node.is_class("Afterflow")


func _redraw(gizmo: EditorNode3DGizmo) -> void:
	gizmo.clear()
	var node: Node3D = gizmo.get_node_3d()
	if node == null or not node.is_inside_tree():
		return
	var d: Dictionary = node.get_debug_data()
	var to_local: Transform3D = node.global_transform.affine_inverse()
	var particles: PackedVector3Array = d.get("particles", PackedVector3Array())
	var radii: PackedFloat32Array = d.get("radii", PackedFloat32Array())
	var chains: PackedInt32Array = d.get("chains", PackedInt32Array())
	var kinds: PackedInt32Array = d.get("chain_kinds", PackedInt32Array())
	var by_kind := [PackedVector3Array(), PackedVector3Array(), PackedVector3Array()]
	var circles := PackedVector3Array()
	for c in chains.size() / 2:
		var first: int = chains[2 * c]
		var count: int = chains[2 * c + 1]
		var k: int = kinds[c] if c < kinds.size() else 0
		for j in count:
			var p: Vector3 = to_local * particles[first + j]
			if j > 0:
				by_kind[k].append(to_local * particles[first + j - 1])
				by_kind[k].append(p)
				_circle(circles, p, radii[first + j])
	for k in 3:
		if not by_kind[k].is_empty():
			gizmo.add_lines(by_kind[k], get_material("kind_%d" % k, gizmo))
	if not circles.is_empty():
		gizmo.add_lines(circles, get_material("radius", gizmo))
	var links: PackedInt32Array = d.get("links", PackedInt32Array())
	var diagonal: PackedByteArray = d.get("diagonal", PackedByteArray())
	var straight := PackedVector3Array()
	var diag := PackedVector3Array()
	for i in links.size() / 2:
		var a: int = links[2 * i]
		var b: int = links[2 * i + 1]
		if a >= particles.size() or b >= particles.size():
			continue
		var target := diag if (i < diagonal.size() and diagonal[i] != 0) else straight
		target.append(to_local * particles[a])
		target.append(to_local * particles[b])
	if not straight.is_empty():
		gizmo.add_lines(straight, get_material("link", gizmo))
	if not diag.is_empty():
		gizmo.add_lines(diag, get_material("diagonal", gizmo))
	var shapes := PackedVector3Array()
	for col in d.get("colliders", []):
		if not col.get("enabled", true):
			continue
		var x: Transform3D = to_local * Transform3D(col["transform"])
		match int(col["shape"]):
			0:
				_sphere(shapes, x, col["radius"])
			1:
				_capsule(shapes, x, col["radius"], col["radius_end"], col["half_height"])
			2:
				_box(shapes, x, col["half_extents"])
			3:
				_plane(shapes, x)
	if not shapes.is_empty():
		gizmo.add_lines(shapes, get_material("collider", gizmo))


func _circle(out: PackedVector3Array, c: Vector3, r: float, x := Vector3.RIGHT, y := Vector3.FORWARD) -> void:
	for i in CIRCLE_SEGMENTS:
		var a0 := TAU * i / CIRCLE_SEGMENTS
		var a1 := TAU * (i + 1) / CIRCLE_SEGMENTS
		out.append(c + (x * cos(a0) + y * sin(a0)) * r)
		out.append(c + (x * cos(a1) + y * sin(a1)) * r)


func _sphere(out: PackedVector3Array, x: Transform3D, r: float) -> void:
	_circle(out, x.origin, r, x.basis.x.normalized(), x.basis.y.normalized())
	_circle(out, x.origin, r, x.basis.y.normalized(), x.basis.z.normalized())
	_circle(out, x.origin, r, x.basis.x.normalized(), x.basis.z.normalized())


func _capsule(out: PackedVector3Array, x: Transform3D, ra: float, rb: float, hh: float) -> void:
	var a := x * Vector3(0, -hh, 0)
	var b := x * Vector3(0, hh, 0)
	var bx := x.basis.x.normalized()
	var bz := x.basis.z.normalized()
	_circle(out, a, ra, bx, bz)
	_circle(out, b, rb, bx, bz)
	for v in [bx, -bx, bz, -bz]:
		out.append(a + v * ra)
		out.append(b + v * rb)
	_sphere(out, Transform3D(x.basis, a), ra)
	_sphere(out, Transform3D(x.basis, b), rb)


func _box(out: PackedVector3Array, x: Transform3D, he: Vector3) -> void:
	var c := []
	for i in 8:
		c.append(x * Vector3(he.x if i & 1 else -he.x, he.y if i & 2 else -he.y, he.z if i & 4 else -he.z))
	for e in [[0, 1], [2, 3], [4, 5], [6, 7], [0, 2], [1, 3], [4, 6], [5, 7], [0, 4], [1, 5], [2, 6], [3, 7]]:
		out.append(c[e[0]])
		out.append(c[e[1]])


func _plane(out: PackedVector3Array, x: Transform3D) -> void:
	var bx := x.basis.x.normalized() * 0.5
	var bz := x.basis.z.normalized() * 0.5
	for i in range(-2, 3):
		out.append(x.origin + bx * i * 0.5 - bz)
		out.append(x.origin + bx * i * 0.5 + bz)
		out.append(x.origin + bz * i * 0.5 - bx)
		out.append(x.origin + bz * i * 0.5 + bx)
