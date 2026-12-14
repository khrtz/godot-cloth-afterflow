extends SceneTree
## Writes what scripts/kagura/bind_dance.py needs, as Godot reads the two FBX files (headless):
##
##   godot --headless --path . -s bench/kagura/dump_rig.gd
##
## out/kagura/rig.json     the figure: bones (name, parent, rest local and global), meshes, materials
## out/kagura/dance.json   the dance's node hierarchy (name, parent, default local), track layout
## out/kagura/dance_raw.f32  the dance sampled at 60 Hz: per frame, per node a local rotation
##                         (x, y, z, w), then the CH_Hips local position (x, y, z); float32, little endian

const Kagura := preload("res://bench/kagura/kagura.gd")
const RATE := 60.0


func _initialize() -> void:
	if not Kagura.check_data():
		quit(1)
		return
	DirAccess.make_dir_recursive_absolute(Kagura.out_dir())
	var model := Kagura.load_model()
	var sk := Kagura.skeleton_of(model)
	var bones := []
	for b in sk.get_bone_count():
		bones.append({"name": sk.get_bone_name(b), "parent": sk.get_bone_parent(b),
			"rest": _xf(sk.get_bone_rest(b)), "global": _xf(sk.get_bone_global_rest(b))})
	var meshes := []
	for mi in model.find_children("*", "MeshInstance3D", true, false):
		var mats := []
		var tex := []
		for s in mi.mesh.get_surface_count():
			var m: StandardMaterial3D = mi.get_surface_override_material(s)
			mats.append(m.resource_name)
			tex.append(str(m.albedo_texture.get_size()) if m.albedo_texture else "colour " + m.albedo_color.to_html(false))
		var skin_bones: int = mi.skin.get_bind_count() if mi.skin else 0
		meshes.append({"name": String(mi.name), "materials": mats, "albedo": tex, "skin_binds": skin_bones,
			"vertices": (mi.mesh as ArrayMesh).surface_get_array_len(0), "aabb": str(mi.mesh.get_aabb())})
		print("[dump] mesh %s: %s %s, skin binds %d" % [mi.name, mats, tex, skin_bones])
	_write_json("rig.json", {"bones": bones, "meshes": meshes, "skeleton_transform": _xf(sk.transform)})

	var dance := Kagura.load_fbx(Kagura.DANCE)
	var ap: AnimationPlayer = dance.find_children("*", "AnimationPlayer", true, false)[0]
	var anim: Animation = ap.get_animation(ap.get_animation_list()[0])
	var ref: Node3D = dance.find_child("Character1_Reference", true, false)
	var nodes: Array = [ref]
	nodes.append_array(ref.find_children("*", "Node3D", true, false))
	var index := {}
	var info := []
	for i in nodes.size():
		var n: Node3D = nodes[i]
		index[String(n.name)] = i
		info.append({"name": String(n.name), "parent": index.get(String(n.get_parent().name), -1),
			"default": _xf(n.transform)})
	var rot_track := []
	rot_track.resize(nodes.size())
	rot_track.fill(-1)
	var hips_pos := -1
	for t in anim.get_track_count():
		var nm := String(anim.track_get_path(t).get_name(anim.track_get_path(t).get_name_count() - 1))
		if not index.has(nm):
			continue
		if anim.track_get_type(t) == Animation.TYPE_ROTATION_3D:
			rot_track[index[nm]] = t
		elif anim.track_get_type(t) == Animation.TYPE_POSITION_3D and nm == "CH_Hips":
			hips_pos = t
	var count := int(floor(anim.length * RATE + 0.5)) + 1
	var buf := PackedFloat32Array()
	buf.resize(count * (nodes.size() * 4 + 3))
	var k := 0
	for f in count:
		var time := minf(f / RATE, anim.length)
		for i in nodes.size():
			var q: Quaternion = nodes[i].quaternion if rot_track[i] < 0 else anim.rotation_track_interpolate(rot_track[i], time)
			buf[k] = q.x; buf[k + 1] = q.y; buf[k + 2] = q.z; buf[k + 3] = q.w
			k += 4
		var p: Vector3 = anim.position_track_interpolate(hips_pos, time)
		buf[k] = p.x; buf[k + 1] = p.y; buf[k + 2] = p.z
		k += 3
	var fa := FileAccess.open(Kagura.out_dir() + "dance_raw.f32", FileAccess.WRITE)
	fa.store_buffer(buf.to_byte_array())
	fa.close()
	_write_json("dance.json", {"nodes": info, "rate": RATE, "frames": count, "length": anim.length,
		"animation": String(ap.get_animation_list()[0]), "rotation_tracks": rot_track, "hips_position_track": hips_pos})
	print("[dump] bones %d, meshes %d, dance nodes %d, frames %d (%.2f s)" % [bones.size(), meshes.size(), nodes.size(), count, anim.length])
	quit()


static func _xf(t: Transform3D) -> Array:
	var q := t.basis.get_rotation_quaternion()
	return [t.origin.x, t.origin.y, t.origin.z, q.x, q.y, q.z, q.w]


func _write_json(name: String, data: Variant) -> void:
	var f := FileAccess.open(Kagura.out_dir() + name, FileAccess.WRITE)
	f.store_string(JSON.stringify(data, " "))
	f.close()
