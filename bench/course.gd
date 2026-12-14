extends RefCounted
## The measuring course, as a pure function of time: the same motion at any frame rate. Speeds,
## heading and gait blend are smooth functions of t; position and gait phase are their integrals,
## tabulated once at 1 kHz and interpolated. Teleports and the camera cut are exact steps.
##
##   0.0 - 1.5   idle (breathing)
##   1.5 - 4.0   walk +Z, 1.3 m/s
##   4.0 - 4.3   turn 180 degrees in place
##   4.3 - 5.6   walk -Z
##   5.6 - 7.6   run -Z, 3.6 m/s
##   7.6 - 7.8   full stop from the run
##   7.8 - 9.0   idle
##   9.0 - 9.9   jump (crouch, 0.45 s in the air, landing)
##   9.9 - 10.6  idle
##  10.6 - 12.0  crouch down, hold, stand up
##  12.0 - 12.5  idle
##  12.5         teleport 6 m along +X
##  13.5         camera cut: teleport 3 m and turn 90 degrees in the same frame
##  13.5 - 14.5  idle

const LENGTH := 14.5
const RATE := 1000.0
const WALK_SPEED := 1.3
const RUN_SPEED := 3.6
const WALK_CADENCE := 0.95   # gait cycles per second
const RUN_CADENCE := 1.45
const JUMP_T0 := 9.2         # take-off
const JUMP_AIR := 0.45
const TELEPORT_T := 12.5
const CUT_T := 13.5

var _x := PackedFloat32Array()
var _z := PackedFloat32Array()
var _phase := PackedFloat32Array()


static func smooth(e0: float, e1: float, t: float) -> float:
	var u := clampf((t - e0) / (e1 - e0), 0.0, 1.0)
	return u * u * (3.0 - 2.0 * u)


## Forward speed (m/s) along the heading.
static func speed(t: float) -> float:
	var walk1 := smooth(1.5, 1.8, t) * (1.0 - smooth(3.75, 4.0, t))
	var walk2 := smooth(4.3, 4.6, t) * (1.0 - smooth(5.6, 6.0, t))
	var run := smooth(5.6, 6.0, t) * (1.0 - smooth(7.6, 7.8, t))
	return WALK_SPEED * (walk1 + walk2) + RUN_SPEED * run


## Blend weights of walking and running (for the gait shape).
static func run_weight(t: float) -> float:
	return smooth(5.6, 6.0, t) * (1.0 - smooth(7.6, 7.75, t))


static func walk_weight(t: float) -> float:
	var w := smooth(1.5, 1.7, t) * (1.0 - smooth(3.8, 4.0, t)) + smooth(4.3, 4.5, t) * (1.0 - smooth(5.6, 6.0, t))
	w += 0.35 * smooth(4.0, 4.05, t) * (1.0 - smooth(4.25, 4.3, t))   # small steps while turning
	return w


static func heading(t: float) -> float:
	var y := PI * smooth(4.0, 4.3, t)
	if t >= CUT_T:
		y += PI * 0.5
	return y


func _init() -> void:
	var n := int(LENGTH * RATE) + 2
	_x.resize(n)
	_z.resize(n)
	_phase.resize(n)
	var x := 0.0
	var z := 0.0
	var ph := 0.0
	var dt := 1.0 / RATE
	for i in n:
		_x[i] = x
		_z[i] = z
		_phase[i] = ph
		var t := (i + 0.5) * dt   # midpoint rule
		var v := speed(t)
		var y := PI * smooth(4.0, 4.3, t)
		x += sin(y) * v * dt
		z += cos(y) * v * dt
		var cad := lerpf(WALK_CADENCE, RUN_CADENCE, run_weight(t))
		ph += TAU * cad * dt


func _lookup(arr: PackedFloat32Array, t: float) -> float:
	var f := clampf(t, 0.0, LENGTH) * RATE
	var i := mini(int(f), arr.size() - 2)
	return lerpf(arr[i], arr[i + 1], f - i)


## Root position of the figure (feet on y = 0, plus the jump).
func position(t: float) -> Vector3:
	var p := Vector3(_lookup(_x, t), 0.0, _lookup(_z, t))
	if t >= JUMP_T0 and t < JUMP_T0 + JUMP_AIR:
		var u := t - JUMP_T0
		var v0 := 9.8 * JUMP_AIR * 0.5
		p.y = v0 * u - 4.9 * u * u
	if t >= TELEPORT_T:
		p.x += 6.0
	if t >= CUT_T:
		p.z += 3.0
	return p


func pose(t: float) -> Dictionary:
	var rw := run_weight(t)
	var ww := walk_weight(t) * (1.0 - rw)
	var crouch := smooth(10.6, 11.0, t) * (1.0 - smooth(11.6, 12.0, t))
	# jump: crouch before take-off, tuck in the air, absorb on landing
	crouch += 0.35 * smooth(9.0, 9.2, t) * (1.0 - smooth(9.2, 9.26, t))
	crouch += 0.35 * smooth(JUMP_T0 + JUMP_AIR, JUMP_T0 + JUMP_AIR + 0.06, t) * (1.0 - smooth(9.75, 9.95, t))
	var tuck := smooth(JUMP_T0, JUMP_T0 + 0.12, t) * (1.0 - smooth(JUMP_T0 + JUMP_AIR - 0.12, JUMP_T0 + JUMP_AIR, t))
	return {
		"phase": _lookup(_phase, t),
		"amp": deg_to_rad(25.0) * ww + deg_to_rad(42.0) * rw,
		"knee": deg_to_rad(35.0) * ww + deg_to_rad(85.0) * rw,
		"arm": deg_to_rad(16.0) * ww + deg_to_rad(32.0) * rw,
		"elbow": deg_to_rad(10.0) * ww + deg_to_rad(55.0) * rw,
		"lean": deg_to_rad(12.0) * rw,
		"twist": deg_to_rad(5.0) * (ww + rw),
		"bob": 0.012 * ww + 0.03 * rw,
		"crouch": crouch,
		"tuck": tuck,
		"breath": 0.5 + 0.5 * sin(TAU * 0.25 * t),
	}


static func label(t: float) -> String:
	if t < 1.5:
		return "idle"
	if t < 4.0:
		return "walk"
	if t < 4.3:
		return "turn"
	if t < 5.6:
		return "walk"
	if t < 7.6:
		return "run"
	if t < 9.0:
		return "stop"
	if t < 9.9:
		return "jump"
	if t < 10.6:
		return "idle"
	if t < 12.0:
		return "crouch"
	if t < TELEPORT_T:
		return "idle"
	if t < CUT_T:
		return "teleport"
	return "cut"
