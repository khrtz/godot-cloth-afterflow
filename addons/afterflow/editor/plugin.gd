@tool
extends EditorPlugin
## Editor side of Afterflow: the gizmo of the selected Afterflow node, redrawn every frame so the
## chains move with the skeleton while a scene plays in the editor or values are changed.

const Gizmo := preload("res://addons/afterflow/editor/afterflow_gizmo.gd")

var _gizmo: EditorNode3DGizmoPlugin


func _enter_tree() -> void:
	_gizmo = Gizmo.new()
	add_node_3d_gizmo_plugin(_gizmo)
	set_process(true)


func _exit_tree() -> void:
	set_process(false)
	if _gizmo != null:
		remove_node_3d_gizmo_plugin(_gizmo)
		_gizmo = null


func _process(_delta: float) -> void:
	for n in get_editor_interface().get_selection().get_selected_nodes():
		if n.is_class("Afterflow"):
			(n as Node3D).update_gizmos()
