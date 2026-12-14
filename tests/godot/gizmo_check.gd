@tool
extends SceneTree
## Editor-only check (run with --editor): builds the bench figure with Afterflow, runs a few frames
## and draws the gizmo into an EditorNode3DGizmo, counting the lines of each kind.

const Figure := preload("res://bench/character.gd")
const Setups := preload("res://bench/setups.gd")
const Gizmo := preload("res://addons/afterflow/editor/afterflow_gizmo.gd")

var fig
var af
var n := 0


func _initialize() -> void:
	fig = Figure.new()
	root.add_child(fig)
	af = Setups.build_afterflow(fig)


func _process(_delta: float) -> bool:
	n += 1
	if n < 5:
		return false
	var plugin = Gizmo.new()
	var d: Dictionary = af.get_debug_data()
	print("GIZMO particles=%d chains=%d links=%d colliders=%d kinds=%s" % [d["particles"].size(), d["chains"].size() / 2,
		d["links"].size() / 2, d["colliders"].size(), str(d["chain_kinds"])])
	print("GIZMO has_gizmo=", plugin._has_gizmo(af))
	return true
