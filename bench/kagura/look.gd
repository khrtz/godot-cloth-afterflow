extends SceneTree
## Godot's own picture of KAGURA (front, left side, back) at one moment of a recording, to check the
## loading and the materials in Godot itself. The window is put far off screen and takes no focus.
##
##   godot --path . --position -12000,-12000 --resolution 1440x720 -s bench/kagura/look.gd -- \
##       --rec out/kagura/rec_springbone --t 61.57 --png out/kagura/godot_look.png
##
## --t -1 draws the rest pose. Not headless: it needs the renderer. The picture carries no text; add
## "(c) Unity Technologies Japan/UCL" before showing it anywhere (scripts/kagura does it with Pillow).

const Kagura := preload("res://bench/kagura/kagura.gd")
var frames := 0
var png := ""


func _initialize() -> void:
	root.set_flag(Window.FLAG_NO_FOCUS, true)
	root.position = Vector2i(-12000, -12000)
	var a := {}
	var args := OS.get_cmdline_user_args()
	for i in range(0, args.size() - 1, 2):
		a[args[i].trim_prefix("--")] = args[i + 1]
	png = ProjectSettings.globalize_path(a.get("png", "res://out/kagura/godot_look.png"))
	var t := float(a.get("t", "-1"))
	var env := Environment.new()
	env.background_mode = Environment.BG_COLOR
	env.background_color = Color(0.86, 0.87, 0.9)
	var we := WorldEnvironment.new()
	we.environment = env
	root.add_child(we)
	var rec := PackedFloat32Array()
	var info := {}
	var k := 0
	if t >= 0.0:
		var path := ProjectSettings.globalize_path(a.get("rec", "res://out/kagura/rec_springbone"))
		rec = FileAccess.get_file_as_bytes(path + ".f32").to_float32_array()
		info = JSON.parse_string(FileAccess.get_file_as_string(path + ".json"))
		var times: Array = info["times"]
		for i in times.size():
			if absf(times[i] - t) < absf(times[k] - t):
				k = i
	for v in 3:
		var m := Kagura.load_model()
		root.add_child(m)
		var sk := Kagura.skeleton_of(m)
		if t >= 0.0:
			var n: int = info["bones"].size()
			for b in n:
				var o := (k * n + b) * 7
				sk.set_bone_global_pose(b, Transform3D(Basis(Quaternion(rec[o + 3], rec[o + 4], rec[o + 5], rec[o + 6])),
					Vector3(rec[o], rec[o + 1], rec[o + 2])))
		var hips: Vector3 = sk.get_bone_global_pose(sk.find_bone("CH_Hips")).origin
		var yaw := deg_to_rad([0.0, -90.0, 180.0][v])
		m.transform = Transform3D(Basis(Vector3.UP, yaw), Vector3((v - 1) * 1.7, 0, 0)) * Transform3D(Basis(), Vector3(-hips.x, 0, -hips.z))
	var cam := Camera3D.new()
	cam.projection = Camera3D.PROJECTION_ORTHOGONAL
	cam.size = 2.6
	cam.position = Vector3(0, 1.0, 8)
	root.add_child(cam)
	cam.current = true


func _process(_d: float) -> bool:
	frames += 1
	if frames < 4:
		return false
	root.get_texture().get_image().save_png(png)
	print("[look] ", png)
	return true
