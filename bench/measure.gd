extends SceneTree
## Plays the measuring course once, headless, on the figure of bench/character_rig.json, with one rig,
## and prints the probe's report as one JSON line prefixed "REPORT ".
##
##   godot --headless --fixed-fps 60 --path . -s bench/measure.gd -- --rig afterflow [options]
##
##   --rig afterflow|standard|rigid     rigid = no simulation (the chains follow their parents)
##   --frames <path>      per-frame values and joint positions (figure frame), JSON
##   --record <path>      every bone's transform per frame (figure frame) and the joints inside the
##                        body, for the renders (scripts/character/render_frames.py), JSON
##   --manual <fps>       advance the modifiers by hand at this rate (Skeleton3D manual mode) ...
##   --jitter <j>         ... with frame times jittered by +-j (e.g. 0.3)
##   --no-links           this addon without links between chains
##   --no-edges           this addon without edge collisions
##   --no-colliders       no colliders at all
##   --set key=value      set a Afterflow property (repeatable)
##   --perf <n>           n figures side by side; reports the modifiers' time per frame
##   --perturb <k>        run with perturbation k of bench/setups.gd PERTURBATIONS (shapes and position)

const Figure := preload("res://bench/character.gd")
const Setups := preload("res://bench/setups.gd")
const Probe := preload("res://bench/probe.gd")
const Driver := preload("res://bench/driver.gd")
const Stopwatch := preload("res://bench/stopwatch.gd")
const Course := preload("res://bench/course.gd")

var opts := {}
var figs: Array = []
var drivers: Array = []
var probe
var watches: Array = []   # [start, end] per figure
var perf_usec: Array = []
var record_frames: Array = []
var record_path := ""
var frames_path := ""
var rig_name := "afterflow"
var teleport_state := 0.0       # this addon: largest |solver state - animated pose| on teleport frames
var _last_label := ""


func _initialize() -> void:
	var a := OS.get_cmdline_user_args()
	var i := 0
	var sets := {}
	var perf := 1
	while i < a.size():
		match a[i]:
			"--rig":
				i += 1
				rig_name = a[i]
			"--frames":
				i += 1
				frames_path = a[i]
			"--record":
				i += 1
				record_path = a[i]
			"--manual":
				i += 1
				opts["manual"] = float(a[i])
			"--jitter":
				i += 1
				opts["jitter"] = float(a[i])
			"--idle":
				i += 1
				opts["idle"] = float(a[i])
			"--still":
				opts["still"] = true
			"--no-links":
				opts["no_links"] = true
			"--no-edges":
				opts["no_edges"] = true
			"--no-colliders":
				opts["no_colliders"] = true
			"--set":
				i += 1
				var kv := a[i].split("=")
				sets[kv[0]] = str_to_var(kv[1])
			"--perf":
				i += 1
				perf = int(a[i])
			"--perturb":
				i += 1
				opts["perturb"] = int(a[i])
		i += 1
	opts["set"] = sets
	for k in perf:
		_make_figure(k, k == 0)


func _make_figure(k: int, measured: bool) -> void:
	var fig = Figure.new()
	root.add_child(fig)
	figs.append(fig)
	var sw0 = Stopwatch.new()
	fig.skeleton.add_child(sw0)
	var feeder = null
	var last: Node = null
	var ends := {}
	var chains_cfg: Dictionary = Setups.load_json(Figure.RIG_PATH)["chains"]
	for g in chains_cfg:
		ends[g] = float(chains_cfg[g]["end_length"])
	match rig_name:
		"afterflow":
			last = Setups.build_afterflow(fig, opts)
			for gd in Setups.load_json(Setups.AFTERFLOW_JSON)["groups"]:
				ends[gd["name"]] = float(gd["end_length"])
		"standard":
			var rig = Setups.build_standard(fig, opts)
			feeder = rig.feeder
			last = rig.get_simulators()[-1]
			for ch in Setups.load_json(Setups.STANDARD_JSON)["chains"]:
				ends[ch["name"]] = float(ch["end_length"])
		_:
			last = null
	var sw1 = Stopwatch.new()
	fig.skeleton.add_child(sw1)
	watches.append([sw0, sw1])
	var drv = Driver.new()
	drv.fig = fig
	drv.idle_only = opts.get("idle", 0.0)
	drv.still = opts.get("still", false)
	drv.shift = Setups.PERTURBATIONS[int(opts.get("perturb", 0))][1]
	drv.feeder = feeder
	if opts.has("manual"):
		drv.manual = true
		drv.manual_fps = opts["manual"]
		drv.jitter = opts.get("jitter", 0.0)
		fig.skeleton.modifier_callback_mode_process = Skeleton3D.MODIFIER_CALLBACK_MODE_PROCESS_MANUAL
	root.add_child(drv)
	drivers.append(drv)
	if k > 0:
		fig.position.x = 2.0 * k
		return
	probe = Probe.new()
	probe.setup(fig, ends)
	drv.probe = probe
	# sample when the skeleton's final pose is ready (after every modifier)
	fig.skeleton.skeleton_updated.connect(_on_updated)


func _on_updated() -> void:
	var drv = drivers[0]
	if drv.t <= 0.0 and probe.frames.size() > 0:
		return
	probe.sample(0.0)
	var lab: String = Course.label(drv.t)
	if rig_name == "afterflow" and lab != _last_label and lab in ["teleport", "cut"]:
		var af = figs[0].skeleton.get_node("Afterflow")
		var sim: Array = af.get_chain_sim_points()
		var anim: Array = af.get_chain_anim_points()
		for c in sim.size():
			for j in sim[c].size():
				teleport_state = maxf(teleport_state, sim[c][j].distance_to(anim[c][j]))
	_last_label = lab
	if OS.has_environment("AF_BENCH_VERBOSE") and probe.frames.size() % 30 == 0:
		print("t=%.2f frames=%d usec=%d" % [drv.t, probe.frames.size(), Time.get_ticks_msec()])
	var us := 0.0
	for w in watches:
		us += float(w[1].last_usec - w[0].last_usec)
	perf_usec.append(us)
	if record_path != "":
		record_frames.append(_snapshot())
	if drv.done:
		_finish.call_deferred()


func _process(_delta: float) -> bool:
	return false


func _snapshot() -> Dictionary:
	var fig = figs[0]
	var sk: Skeleton3D = fig.skeleton
	var xf := PackedFloat32Array()
	for b in sk.get_bone_count():
		var g := sk.get_bone_global_pose(b)
		xf.append_array([g.basis.x.x, g.basis.x.y, g.basis.x.z, g.basis.y.x, g.basis.y.y, g.basis.y.z,
			g.basis.z.x, g.basis.z.y, g.basis.z.z, g.origin.x, g.origin.y, g.origin.z])
	# joints inside the body (figure frame)
	var inside := []
	var inv: Transform3D = fig.global_transform.affine_inverse()
	for g in probe.groups:
		var vols: Array = []
		for vn in Setups.GROUP_VOLUMES[g]:
			vols.append(fig.volume_world(fig.volume(vn)))
		for bones in fig.chains[g]:
			var pts: PackedVector3Array = fig.chain_points(bones, probe.end_length[g])
			for j in range(1, pts.size()):
				for w in vols:
					if fig.depth_in(w, pts[j]) > 0.0:
						var q: Vector3 = inv * pts[j]
						inside.append([q.x, q.y, q.z])
						break
	return {"t": drivers[0].t, "phase": Course.label(drivers[0].t), "pose": xf, "inside": inside,
		"root": [fig.position.x, fig.position.y, fig.position.z, fig.rotation.y]}


var _finished := false


func _finish() -> void:
	if _finished:
		return
	_finished = true
	var rep: Dictionary = probe.report()
	var n := perf_usec.size()
	var tail := perf_usec.slice(int(n * 0.1))   # skip the first frames (build, warm-up)
	tail.sort()
	var mean := 0.0
	for x in tail:
		mean += x
	rep["perf"] = {"figures": figs.size(), "frames": n, "usec_mean": mean / maxf(1.0, tail.size()),
		"usec_median": tail[tail.size() / 2] if not tail.is_empty() else 0.0,
		"usec_p95": Probe.percentile(tail, 0.95)}
	if rig_name == "afterflow":
		rep["stats"] = figs[0].skeleton.get_node("Afterflow").get_stats()
		rep["teleport_state"] = teleport_state
		if Engine.has_singleton("AfterflowServer"):
			var srv = Engine.get_singleton("AfterflowServer")
			rep["server"] = {"enabled": srv.enabled, "threaded": srv.threaded, "last_batch": srv.get_last_batch_size(),
				"last_batch_usec": srv.get_last_batch_usec(), "last_prepare_usec": srv.get_last_prepare_usec()}
	rep["rig"] = rig_name
	rep["fps"] = Engine.get_frames_per_second()
	print("REPORT ", JSON.stringify(rep))
	if frames_path != "":
		var out := []
		for f in probe.frames:
			out.append(f)
		var fa := FileAccess.open(frames_path, FileAccess.WRITE)
		fa.store_string(JSON.stringify({"rig": rig_name, "groups": probe.groups, "frames": out}))
	if record_path != "":
		var names := []
		for b in figs[0].skeleton.get_bone_count():
			names.append(figs[0].skeleton.get_bone_name(b))
		var fr := FileAccess.open(record_path, FileAccess.WRITE)
		fr.store_string(JSON.stringify({"rig": rig_name, "bones": names, "frames": record_frames}))
	quit()
