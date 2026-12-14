extends RefCounted
## UnityChanKAGURA (the figure for judging the sway, docs/DESIGN.md chapter 1): loading into Godot 4.7.
##
## The data is not in the repository. scripts/kagura/fetch.py puts it in <repo>/out/kagura/data (or in
## the environment variable AF_KAGURA_DIR). The files are read at run time with FBXDocument (the same
## ufbx reader as the editor's importer), so nothing of the data is imported into res:// and no .import
## file is needed. These are the import settings:
##
## * FBXDocument defaults (no root scale: the FBX is in metres; nodes as in the file, so the bones
##   keep the author's orientations, which the prefab's colliders and spring bones refer to).
## * Materials: the FBX points at PSD files that are not shipped; the PNGs of Models/FBX/Materials/TEX/PNG
##   are put on the surfaces by material name (TEXTURES), unshaded, so the figure reads without the toon
##   shader. Hair has no colour map in the release: a flat colour.
## * One Skeleton3D, 251 bones: Character1_Reference (the root) and the author's 250.
##
## (c) Unity Technologies Japan/UCL. Unity-Chan License 3.0: not for adult content, not for training or
## input of AI image generation, the data is not redistributed.

const MODEL := "src/Models/FBX/UnityCHanKAGURA.fbx"
const DANCE := "src/Animation/UC01_001_UniteInTheSky -WA-.fbx"
const PREFAB := "src/Prefabs/UnityChanKAGURA.prefab"
const TEX_DIR := "src/Models/FBX/Materials/TEX/PNG/"
const TEXTURES := {
	"Cloth": "Body_Base.png", "FSD": "Body_Base.png", "Skin": "Skin_Base.png",
	"Face": "Face_Base.png", "Eyes": "Face_Base.png", "Headgear": "Headfgear_Base.png",
}
const HAIR_COLOR := Color(0.93, 0.80, 0.52)
const BONE_COUNT := 251


static func data_dir() -> String:
	var d := OS.get_environment("AF_KAGURA_DIR")
	if d.is_empty():
		d = ProjectSettings.globalize_path("res://out/kagura/data")
	return d.replace("\\", "/").trim_suffix("/") + "/"


static func out_dir() -> String:
	return ProjectSettings.globalize_path("res://out/kagura/")


static func check_data() -> bool:
	var ok := FileAccess.file_exists(data_dir() + MODEL) and FileAccess.file_exists(data_dir() + DANCE)
	if not ok:
		push_error("UnityChanKAGURA not found in %s: run python scripts/kagura/fetch.py" % data_dir())
	return ok


static func load_fbx(rel: String) -> Node3D:
	var doc := FBXDocument.new()
	var st := FBXState.new()
	var err := doc.append_from_file(data_dir() + rel, st)
	if err != OK:
		push_error("FBX %s: error %d" % [rel, err])
		return null
	return doc.generate_scene(st) as Node3D


## The figure: root Node3D > Skeleton3D > 13 skinned MeshInstance3D, materials replaced.
static func load_model() -> Node3D:
	var scene := load_fbx(MODEL)
	if scene == null:
		return null
	var cache := {}
	for mi in scene.find_children("*", "MeshInstance3D", true, false):
		var mesh: Mesh = mi.mesh
		for s in mesh.get_surface_count():
			var old := mesh.surface_get_material(s)
			var mname := old.resource_name if old != null else ""
			mi.set_surface_override_material(s, _material(mname, cache))
	return scene


static func skeleton_of(scene: Node) -> Skeleton3D:
	return scene.find_children("*", "Skeleton3D", true, false)[0] as Skeleton3D


static func _material(mname: String, cache: Dictionary) -> Material:
	if cache.has(mname):
		return cache[mname]
	var m := StandardMaterial3D.new()
	m.resource_name = mname
	m.shading_mode = BaseMaterial3D.SHADING_MODE_UNSHADED
	m.cull_mode = BaseMaterial3D.CULL_DISABLED
	if TEXTURES.has(mname):
		var img := Image.load_from_file(data_dir() + TEX_DIR + TEXTURES[mname])
		if img != null:
			m.albedo_texture = ImageTexture.create_from_image(img)
		if mname == "Eyes":
			m.transparency = BaseMaterial3D.TRANSPARENCY_ALPHA_SCISSOR
	elif mname == "Eyes_HL":
		m.transparency = BaseMaterial3D.TRANSPARENCY_ALPHA
		m.albedo_color = Color(1, 1, 1, 0)
	else:
		m.albedo_color = HAIR_COLOR
	cache[mname] = m
	return m
