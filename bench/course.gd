extends RefCounted
## The measuring course, as a pure function of time: the same motion at any frame rate. Speeds,
## heading and clip weights are smooth functions of t; position and gait phase are their integrals,
## tabulated once at 1 kHz and interpolated. Teleports and the camera cut are exact steps. The body
## motion comes from Quaternius' Universal Animation Library (CC0) clips (bench/ual_clips.json),
## blended and retargeted by bench/character.gd.
##
##   0.0 - 1.5   idle (Idle_Loop)
##   1.5 - 4.0   walk +Z, 1.3 m/s (Walk_Loop)
##   4.0 - 4.3   turn 180 degrees in place
##   4.3 - 5.6   walk -Z
##   5.6 - 7.6   run -Z, 3.6 m/s (Sprint_Loop)
##   7.6 - 7.8   full stop from the run
##   7.8 - 9.0   idle
##   9.0 - 10.9  jump: crouch, 0.45 s in the air (Jump_Start, crossfaded into Jump_Loop from 9.55 to
##               9.70), landing (Jump_Land)
##  10.9 - 11.4  idle
##  11.4 - 12.8  crouch down, hold, stand up (Crouch_Idle_Loop)
##  12.8 - 13.2  idle
##  13.2         teleport 6 m along +X
##  14.2         camera cut: teleport 3 m and turn 90 degrees in the same frame
##  14.2 - 15.2  idle

const LENGTH := 15.2
const RATE := 1000.0
const WALK_SPEED := 1.3
const RUN_SPEED := 3.6
const WALK := "Walk_Loop"
const RUN := "Sprint_Loop"
const JUMP_T0 := 9.3          # take-off
const JUMP_AIR := 0.45
const CROUCH_T0 := 11.4
const TELEPORT_T := 13.2
const CUT_T := 14.2
const CLIP_FADE := 0.15       # a change of clip is crossfaded over this
const JUMP_CLIP_T := 0.25     # Jump_Start -> Jump_Loop, this long into the air

var cut_clips := false        # change the clips in one frame instead (tested on its own)
var _x := PackedFloat32Array()
var _z := PackedFloat32Array()
var _phase := PackedFloat32Array()
var walk_len := 1.333
var run_len := 0.667
var walk_off := 0.0
var run_off := 0.0


static func smooth(e0: float, e1: float, t: float) -> float:
	var u := clampf((t - e0) / (e1 - e0), 0.0, 1.0)
	return u * u * (3.0 - 2.0 * u)


## Forward speed (m/s) along the heading.
static func speed(t: float) -> float:
	var walk1 := smooth(1.5, 1.8, t) * (1.0 - smooth(3.75, 4.0, t))
	var walk2 := smooth(4.3, 4.6, t) * (1.0 - smooth(5.6, 6.0, t))
	var run := smooth(5.6, 6.0, t) * (1.0 - smooth(7.6, 7.8, t))
	return WALK_SPEED * (walk1 + walk2) + RUN_SPEED * run


static func run_weight(t: float) -> float:
	return smooth(5.6, 6.0, t) * (1.0 - smooth(7.6, 7.75, t))


static func walk_weight(t: float) -> float:
	var w := smooth(1.5, 1.7, t) * (1.0 - smooth(3.8, 4.0, t)) + smooth(4.3, 4.5, t) * (1.0 - smooth(5.6, 6.0, t))
	w += 0.4 * smooth(4.0, 4.05, t) * (1.0 - smooth(4.25, 4.35, t))   # small steps while turning
	return w


static func heading(t: float) -> float:
	var y := PI * smooth(4.0, 4.3, t)
	if t >= CUT_T:
		y += PI * 0.5
	return y


## Reads the gait loop lengths and phase offsets from the figure (call before sampling).
func setup(fig) -> void:
	walk_len = fig.clip_length(WALK)
	run_len = fig.clip_length(RUN)
	walk_off = fig.loop_offset(WALK)
	run_off = fig.loop_offset(RUN)
	_tabulate()


func _init() -> void:
	_tabulate()


func _tabulate() -> void:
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
		# one gait cycle per loop length, walking and running in step
		ph += lerpf(1.0 / walk_len, 1.0 / run_len, run_weight(t)) * dt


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


## Clip blend for the figure: {"blend": [[clip, time, weight], ...], "lift": Vector3}.
func pose(t: float) -> Dictionary:
	var rw := run_weight(t)
	var ww := walk_weight(t) * (1.0 - rw)
	var cycle := _lookup(_phase, t)
	var walk_t := fposmod(walk_off + cycle * walk_len, walk_len)
	var run_t := fposmod(run_off + cycle * run_len, run_len)
	# jump: crouch (the landing clip's lowest point), take-off and air, landing
	var land := JUMP_T0 + JUMP_AIR
	var prep := smooth(9.0, 9.25, t) * (1.0 - smooth(JUMP_T0 - 0.02, JUMP_T0 + 0.06, t))
	var air := smooth(JUMP_T0 - 0.02, JUMP_T0 + 0.06, t) * (1.0 - smooth(land - 0.03, land, t))
	var landing := smooth(land - 0.03, land, t) * (1.0 - smooth(10.6, 10.9, t))
	var crouch := smooth(CROUCH_T0, CROUCH_T0 + 0.4, t) * (1.0 - smooth(CROUCH_T0 + 1.0, CROUCH_T0 + 1.4, t))
	var busy := clampf(ww + rw + prep + air + landing + crouch, 0.0, 1.0)
	var idle := 1.0 - busy
	var blend: Array = [["Idle_Loop", fposmod(t, 2.5), idle]]
	if ww > 0.0:
		blend.append([WALK, walk_t, ww])
	if rw > 0.0:
		blend.append([RUN, run_t, rw])
	if prep > 0.0:
		blend.append(["Jump_Land", 0.17, prep])
	if air > 0.0:
		# Jump_Start -> Jump_Loop JUMP_CLIP_T into the air, crossfaded over CLIP_FADE (or in one frame:
		# cut_clips, tested on its own as a teleport is)
		var a := t - JUMP_T0
		var k: float = (0.0 if a < JUMP_CLIP_T else 1.0) if cut_clips else smooth(JUMP_CLIP_T, JUMP_CLIP_T + CLIP_FADE, a)
		if k < 1.0:
			blend.append(["Jump_Start", 0.2 + a, air * (1.0 - k)])
		if k > 0.0:
			blend.append(["Jump_Loop", maxf(0.0, a - JUMP_CLIP_T), air * k])
	if landing > 0.0:
		blend.append(["Jump_Land", clampf(t - land, 0.0, 1.26), landing])
	if crouch > 0.0:
		blend.append(["Crouch_Idle_Loop", fposmod(t - CROUCH_T0, 2.9), crouch])
	return {"blend": blend, "lift": Vector3.ZERO}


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
	if t < 10.9:
		return "jump"
	if t < CROUCH_T0:
		return "idle"
	if t < 12.8:
		return "crouch"
	if t < TELEPORT_T:
		return "idle"
	if t < CUT_T:
		return "teleport"
	return "cut"
