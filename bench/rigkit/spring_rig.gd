class_name SpringRig
extends Node
## Builds SpringBoneSimulator3D nodes, their chains and their collision shapes on a Skeleton3D from a
## [SpringRigConfig] (a Resource) or a JSON file, and keeps the parts the engine does not do for you:
## [br]- per-joint values ("rows") go in on the simulator's first update, once its joint list exists
## (set earlier, they are silently dropped);
## [br]- an optional [InertiaFeeder] pushes the chains against the root's acceleration;
## [br]- [method reset] restarts every chain from the current pose.
##
## The skeleton must not carry scale (SpringBoneSimulator3D is documented not to support a scaled
## skeleton): bake the scale into the model first with [ScaleBaker] and set [member length_scale].

signal built(simulator_count: int)
## Emitted once per simulator when its per-joint rows were applied (and the simulator reset).
signal rows_applied(simulator: SpringBoneSimulator3D)

@export var skeleton: Skeleton3D
## Used when [member config_file] is empty.
@export var config: SpringRigConfig
## JSON file (see [SpringRigConfig]). Takes precedence over [member config].
@export_file("*.json") var config_file := ""
## Multiplies every length of the config (radii, heights, offsets, end lengths). Use the factor
## [ScaleBaker] baked into the model when the config is in the model's own units.
@export var length_scale := 1.0
## The "still" frame for groups with center = node: it should move and turn with the figure. Left
## empty, a Node3D named "SpringCenter" is made under the skeleton's parent.
@export var center_node: Node3D
## The node whose motion feeds [InertiaFeeder] (usually the figure's root). Left empty, no feeder is
## made and [member SpringChainGroup.inertia_gain] is ignored.
@export var inertia_target: Node3D
## Run the skeleton's modifiers (and the feeder) in physics frames, at the fixed physics tick rate.
## The simulator applies drag once per update and adds stiffness and gravity per update, so the same
## values swing faster at 60 fps than at 30 fps; a fixed step makes the result independent of the
## frame rate. Animate the skeleton in physics frames too (AnimationPlayer callback mode physics).
@export var use_physics_step := false
@export var build_on_ready := true

## The feeder made by [method build] (null when [member inertia_target] is empty).
var feeder: InertiaFeeder
var _sims: Array[SpringBoneSimulator3D] = []
var _groups: Array[SpringChainGroup] = []
var _rows_todo: Array = []   # [sim, setting, rows, stiffness_mul, default axis]
var _made_center := false


func _ready() -> void:
	if build_on_ready and skeleton != null:
		build()


## The simulators made by [method build], one per chain group, in config order.
func get_simulators() -> Array[SpringBoneSimulator3D]:
	return _sims


## The simulator of the group with this name, or null.
func get_simulator(group_name: String) -> SpringBoneSimulator3D:
	for i in _groups.size():
		if _groups[i].name == group_name:
			return _sims[i]
	return null


## True while some per-joint rows still wait for their simulator's first update.
func has_pending_rows() -> bool:
	return not _rows_todo.is_empty()


## Makes the simulators. Removes those of an earlier build first. Returns how many were made.
func build() -> int:
	clear()
	if skeleton == null:
		push_error("SpringRig: no skeleton")
		return 0
	var cfg := config
	if config_file != "":
		cfg = SpringRigConfig.from_json_file(config_file)
	if cfg == null:
		push_error("SpringRig: no config")
		return 0
	var want_feeder := false
	for g in cfg.groups:
		var sim := _build_group(g, cfg)
		if sim == null:
			continue
		_sims.append(sim)
		_groups.append(g)
		want_feeder = want_feeder or g.inertia_gain > 0.0
	if use_physics_step:
		skeleton.modifier_callback_mode_process = Skeleton3D.MODIFIER_CALLBACK_MODE_PROCESS_PHYSICS
	if want_feeder and inertia_target != null:
		feeder = InertiaFeeder.new()
		feeder.name = "InertiaFeeder"
		feeder.target = inertia_target
		feeder.use_physics_process = use_physics_step
		add_child(feeder)
		for i in _sims.size():
			if _groups[i].inertia_gain > 0.0:
				feeder.add_simulator(_sims[i], _groups[i].inertia_gain, _groups[i].inertia_max * length_scale)
	built.emit(_sims.size())
	return _sims.size()


## Removes everything [method build] made.
func clear() -> void:
	for s in _sims:
		if is_instance_valid(s):
			s.get_parent().remove_child(s)
			s.queue_free()
	_sims.clear()
	_groups.clear()
	_rows_todo.clear()
	if feeder != null:
		remove_child(feeder)
		feeder.queue_free()
		feeder = null
	if _made_center and is_instance_valid(center_node):
		center_node.get_parent().remove_child(center_node)
		center_node.queue_free()
		center_node = null
		_made_center = false


## Restarts every chain from the current pose (a teleport, a cut, a replay seek) and clears the
## feeder's motion history.
func reset() -> void:
	for s in _sims:
		reset_simulator(s)
	if feeder != null:
		feeder.reset_state()


## Restarts [param sim]'s chains from the pose of the frame it runs next.
## SpringBoneSimulator3D.reset() in 4.7 only queues a deferred re-initialisation, so the chains keep
## their old state for one more frame (measured: on a 5 m teleport with a world centre, one frame of a
## 0.70 m flare and then a 24 m/s snap back). Setting mutable_bone_axes, even to the same value, marks
## every setting for re-initialisation at once, so the next update starts from the current pose.
static func reset_simulator(sim: SpringBoneSimulator3D) -> void:
	sim.mutable_bone_axes = sim.mutable_bone_axes


## Chains of one group on [param sk]: an Array of [root bone, end bone] index pairs.
static func find_chains(sk: Skeleton3D, g: SpringChainGroup) -> Array:
	var rr := RegEx.create_from_string(g.root_pattern)
	var mr := RegEx.create_from_string(g.member_pattern if g.member_pattern != "" else g.root_pattern)
	var chains: Array = []
	for b in sk.get_bone_count():
		if rr.search(sk.get_bone_name(b)) == null:
			continue
		var p := sk.get_bone_parent(b)
		if p >= 0 and mr.search(sk.get_bone_name(p)) != null:
			continue
		var e := b
		var n := 1
		while true:
			var nxt := -1
			for c in sk.get_bone_children(e):
				if mr.search(sk.get_bone_name(c)) != null:
					nxt = c
					break
			if nxt < 0:
				break
			e = nxt
			n += 1
		if n >= g.min_length:
			chains.append([b, e])
	return chains


func _build_group(g: SpringChainGroup, cfg: SpringRigConfig) -> SpringBoneSimulator3D:
	var chains := find_chains(skeleton, g)
	if chains.is_empty():
		push_warning("SpringRig: no chains for group '%s' (root '%s')" % [g.name, g.root_pattern])
		return null
	var sim := SpringBoneSimulator3D.new()
	sim.name = "Spring_" + g.name
	skeleton.add_child(sim)
	sim.setting_count = chains.size()
	var sc := length_scale
	var has_rows := false
	for i in chains.size():
		var root_name := skeleton.get_bone_name(chains[i][0])
		var gg := g
		for pat in g.overrides.keys():
			if RegEx.create_from_string(str(pat)).search(root_name) != null:
				if gg == g:
					gg = g.duplicate()
				SpringRigConfig.apply_dict(gg, g.overrides[pat])
		sim.set_root_bone_name(i, root_name)
		sim.set_end_bone_name(i, skeleton.get_bone_name(chains[i][1]))
		sim.set_extend_end_bone(i, true)
		sim.set_end_bone_direction(i, SkeletonModifier3D.BONE_DIRECTION_PLUS_Y)
		sim.set_end_bone_length(i, gg.end_length * sc)
		match gg.center:
			SpringChainGroup.Center.WORLD:
				sim.set_center_from(i, SpringBoneSimulator3D.CENTER_FROM_WORLD_ORIGIN)
			SpringChainGroup.Center.NODE:
				# The centre node must turn with the figure, not only move with it: with a node that only
				# followed the position, the leg colliders worked at heading 0 and the legs went through
				# the skirt after a 180 degree turn (measured in the project this kit comes from).
				sim.set_center_from(i, SpringBoneSimulator3D.CENTER_FROM_NODE)
				sim.set_center_node(i, sim.get_path_to(_ensure_center()))
			SpringChainGroup.Center.BONE:
				sim.set_center_from(i, SpringBoneSimulator3D.CENTER_FROM_BONE)
				sim.set_center_bone_name(i, gg.center_bone)
		sim.set_stiffness(i, gg.stiffness.x)
		sim.set_stiffness_damping_curve(i, _linear_curve(gg.stiffness.y / maxf(gg.stiffness.x, 1e-3)))
		sim.set_drag(i, gg.drag)
		sim.set_gravity(i, gg.gravity)
		sim.set_gravity_direction(i, gg.gravity_direction)
		sim.set_radius(i, gg.radius * sc)
		sim.set_rotation_axis(i, gg.rotation_axis)
		if not gg.rows.is_empty():
			_rows_todo.append([sim, i, gg.rows, gg.stiffness_mul, gg.rotation_axis])
			has_rows = true
	for c in cfg.colliders:
		if not g.use_all_colliders and not g.collider_names.has(c.name):
			continue
		var node := _make_collider(c)
		if node != null:
			sim.add_child(node)
	if has_rows:
		var cb := _on_sim_processed.bind(sim)
		sim.set_meta(&"_springrig_rows_cb", cb)
		sim.modification_processed.connect(cb)
	return sim


func _make_collider(c: SpringColliderDef) -> SpringBoneCollision3D:
	var sc := length_scale
	if c.bone != "" and skeleton.find_bone(c.bone) < 0:
		push_warning("SpringRig: collider '%s': no bone '%s'" % [c.name, c.bone])
		return null
	if c.bone == "" and c.shape != SpringColliderDef.Shape.PLANE:
		push_warning("SpringRig: collider '%s' needs a bone" % c.name)
		return null
	var node: SpringBoneCollision3D
	match c.shape:
		SpringColliderDef.Shape.PLANE:
			node = SpringBoneCollisionPlane3D.new()
		SpringColliderDef.Shape.SPHERE:
			var sp := SpringBoneCollisionSphere3D.new()
			sp.radius = c.radius * sc
			node = sp
		_:
			var cp := SpringBoneCollisionCapsule3D.new()
			cp.radius = c.radius * sc
			cp.height = c.height * sc
			node = cp
	node.name = "Col_" + (c.name if c.name != "" else c.bone)
	var rot := Quaternion.from_euler(c.rotation_degrees * (PI / 180.0))
	if c.bone != "":
		node.bone_name = c.bone
		node.position_offset = c.offset * sc
		node.rotation_offset = rot
	else:
		node.position = c.offset * sc
		node.quaternion = rot
	return node


func _ensure_center() -> Node3D:
	if center_node == null:
		center_node = Node3D.new()
		center_node.name = "SpringCenter"
		skeleton.get_parent().add_child(center_node)
		_made_center = true
	return center_node


## The joint list of a setting is made on the simulator's first update: per-joint values set before
## that are dropped. Without this step the rows were lost and a skirt ran with the group defaults; in
## the project this kit comes from, the hem tips then reached 9 m/s and a flare of 1.16 m.
func _on_sim_processed(sim: SpringBoneSimulator3D) -> void:
	var left: Array = []
	var done := false
	for e in _rows_todo:
		if e[0] != sim:
			left.append(e)
			continue
		var i: int = e[1]
		var nj := sim.get_joint_count(i)
		if nj <= 0:
			left.append(e)
			continue
		var rows: Array = e[2]
		sim.set_individual_config(i, true)
		for j in nj:
			var r: Dictionary = rows[mini(j, rows.size() - 1)]
			sim.set_joint_stiffness(i, j, float(r.get("stiffness", 1.0)) * float(e[3]))
			sim.set_joint_drag(i, j, float(r.get("drag", SpringChainGroup.DEFAULT_DRAG)))
			sim.set_joint_gravity(i, j, float(r.get("gravity", SpringChainGroup.DEFAULT_GRAVITY)))
			sim.set_joint_gravity_direction(i, j, Vector3(0, -1, 0))
			sim.set_joint_radius(i, j, float(r.get("radius", SpringChainGroup.DEFAULT_RADIUS)) * length_scale)
			sim.set_joint_rotation_axis(i, j, SpringRigConfig.axis_from_string(str(r.get("axis", "")), int(e[4])))
		done = true
	_rows_todo = left
	var still := false
	for e in _rows_todo:
		still = still or e[0] == sim
	if done and not still:
		sim.modification_processed.disconnect(sim.get_meta(&"_springrig_rows_cb"))
		sim.remove_meta(&"_springrig_rows_cb")
		reset_simulator(sim)
		rows_applied.emit(sim)


static func _linear_curve(tip: float) -> Curve:
	var c := Curve.new()
	c.max_value = maxf(1.0, tip)
	c.add_point(Vector2(0, 1))
	c.add_point(Vector2(1, tip))
	return c
