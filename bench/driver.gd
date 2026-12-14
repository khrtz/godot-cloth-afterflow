extends Node
## Moves and poses the figure along the course once per frame, before the skeleton updates
## (process_priority -100). In manual mode it also advances the skeleton's modifiers itself, with frame
## times jittered around 1 / fps (for the frame-time jitter test), landing exactly on a 1/6 s grid.

const Course := preload("res://bench/course.gd")

var fig
var course := Course.new()
var feeder          # rigkit InertiaFeeder (standard rig) or null
var probe           # bench/probe.gd
var t := 0.0
var done := false
var manual := false
var manual_fps := 60.0
var jitter := 0.0
var idle_only := 0.0   # > 0: stand in place for this long (s) instead of the course, the idle clip playing
var still := false     # with idle_only: hold the first idle pose (no clip motion at all)
var shift := Vector3.ZERO   # the whole course moved by this (a perturbation, bench/setups.gd PERTURBATIONS)
var _seed := 12345
var _first := true


func _init() -> void:
	process_priority = -100


func _rand() -> float:
	_seed = (_seed * 1103515245 + 12345) % 2147483648
	return float(_seed) / 2147483648.0


func _process(delta: float) -> void:
	if done or fig == null:
		return
	var dt := delta
	if manual:
		dt = (1.0 / manual_fps) * (1.0 + jitter * (2.0 * _rand() - 1.0))
		var grid: float = (floor(t * 6.0 + 1e-6) + 1.0) / 6.0
		if t + dt > grid - 1e-6:
			dt = grid - t
	if _first:
		dt = 0.0
		course.setup(fig)
	t += dt
	if idle_only > 0.0:
		fig.position = course.position(0.0)
		fig.rotation = Vector3(0, course.heading(0.0), 0)
		fig.set_clip_pose([["Idle_Loop", 0.0 if still else fposmod(t, 2.5), 1.0]], Vector3.ZERO)
	else:
		fig.position = course.position(t) + shift
		fig.rotation = Vector3(0, course.heading(t), 0)
		var pose: Dictionary = course.pose(t)
		fig.set_clip_pose(pose["blend"], pose["lift"])
	if feeder != null:
		feeder.step(fig.global_position, maxf(dt, 1e-4), _first)
	if probe != null:
		probe.time = t
		probe.label = "idle" if idle_only > 0.0 else Course.label(t)
	_first = false
	if manual:
		fig.skeleton.advance(dt)
	if t >= (idle_only if idle_only > 0.0 else Course.LENGTH):
		done = true
