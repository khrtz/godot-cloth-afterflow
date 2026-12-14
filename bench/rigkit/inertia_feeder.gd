class_name InertiaFeeder
extends Node
## Lets spring chains feel the figure's starts, stops and turns without dragging behind during steady
## travel.
##
## Chains simulated around a centre that moves and turns with the figure (center = node) do not feel
## the figure's motion at all. This node puts it back as a force: each frame it takes the root's
## horizontal velocity, differentiates it, smooths the acceleration with an exponential filter
## ([member time_constant]), and sets [code]external_force = -acceleration * gain[/code] (capped at the
## simulator's max) on every registered SpringBoneSimulator3D. A jump of more than
## [member teleport_distance] in one frame is treated as a teleport: the history is cleared and, with
## [member reset_on_teleport], the simulators are reset.
##
## By default it updates itself each frame from [member target]. Call [method step] yourself (with
## [member auto_update] off) when the order of updates matters: it must run after the root moved and
## before the skeleton runs its modifiers.

## Emitted when a jump larger than [member teleport_distance] was seen.
signal teleported(distance: float)

## Time constant of the smoothing of the acceleration (s). 0.08 s: starts, stops and turns swing a
## skirt and the frame-to-frame noise of the root does not (value from the project this kit comes from).
const DEFAULT_TIME_CONSTANT := 0.08
## A jump of more than this (m) in one frame is a teleport.
const DEFAULT_TELEPORT_DISTANCE := 2.0

@export var target: Node3D
@export var time_constant := DEFAULT_TIME_CONSTANT
@export var teleport_distance := DEFAULT_TELEPORT_DISTANCE
## Reset the simulators on a teleport. Leave it off when every chain uses a centre node that jumps
## with the figure: the chains then need no reset, and a reset restarts them from the animation pose.
@export var reset_on_teleport := true
## Use only the horizontal part of the motion (jumps and the walk's bob do not push the chains).
@export var horizontal_only := true
## Update from [member target] every frame. Off = call [method step] yourself.
@export var auto_update := true
## Update in _physics_process instead of _process (match the skeleton's modifier callback mode).
@export var use_physics_process := false

## Current smoothed acceleration (m/s^2), for display and tests.
var smoothed_acceleration := Vector3.ZERO
var _entries: Array = []   # [simulator, gain, max]
var _last := Vector3.INF
var _vel := Vector3.ZERO


## Registers a simulator: its external_force becomes -acceleration * [param gain], at most
## [param max_force] long.
func add_simulator(sim: SpringBoneSimulator3D, gain: float, max_force := 1.0) -> void:
	for e in _entries:
		if e[0] == sim:
			e[1] = gain
			e[2] = max_force
			return
	_entries.append([sim, gain, max_force])


func remove_simulator(sim: SpringBoneSimulator3D) -> void:
	_entries = _entries.filter(func(e): return e[0] != sim)
	if is_instance_valid(sim):
		sim.external_force = Vector3.ZERO


func set_gain(sim: SpringBoneSimulator3D, gain: float) -> void:
	for e in _entries:
		if e[0] == sim:
			e[1] = gain


## Forgets the motion history (the next frame computes no acceleration) and zeroes the forces.
func reset_state() -> void:
	_last = Vector3.INF
	_vel = Vector3.ZERO
	smoothed_acceleration = Vector3.ZERO
	_apply()


## One update from the root position [param pos] (world) after a frame of [param dt] seconds.
## [param force_reset] resets the simulators as on a teleport.
func step(pos: Vector3, dt: float, force_reset := false) -> void:
	var jump := _last != Vector3.INF and pos.distance_to(_last) > teleport_distance
	if jump or force_reset:
		if jump:
			teleported.emit(pos.distance_to(_last))
		if reset_on_teleport or force_reset:
			for e in _entries:
				SpringRig.reset_simulator(e[0])
		_vel = Vector3.ZERO
		smoothed_acceleration = Vector3.ZERO
	elif _last != Vector3.INF and dt > 0.0:
		var v := (pos - _last) / dt
		if horizontal_only:
			v.y = 0.0
		var a := (v - _vel) / dt
		_vel = v
		smoothed_acceleration = smoothed_acceleration.lerp(a, 1.0 - exp(-dt / maxf(time_constant, 1e-4)))
	_last = pos
	_apply()


func _apply() -> void:
	for e in _entries:
		var sim: SpringBoneSimulator3D = e[0]
		if not is_instance_valid(sim):
			continue
		var k: float = e[1]
		sim.external_force = (-smoothed_acceleration * k).limit_length(e[2]) if k > 0.0 else Vector3.ZERO


func _process(dt: float) -> void:
	if auto_update and not use_physics_process and target != null:
		step(target.global_position, dt)


func _physics_process(dt: float) -> void:
	if auto_update and use_physics_process and target != null:
		step(target.global_position, dt)
