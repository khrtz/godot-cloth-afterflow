extends RefCounted
## Per-frame measurements of the chains of one figure, read back from the skeleton after the last
## modifier ran (the shown pose, the same way for every rig):
##   pen     deepest chain joint or tip inside the group's body volumes (m, true radii, not colliders)
##   edge    deepest point of a chain segment or of a line between neighbouring chains (3 samples
##           per edge) inside those volumes (m); on the first segment, the part beyond the depth of
##           its root (the root is animated: a root inside a volume is the figure's, see root_in)
##   root_in deepest chain root inside those volumes (m): the cloth's attachment inside a flexed limb
##   corner  largest distance between neighbouring chains at the same row / the rest distance
##   tri     skirt (a cloth mesh): largest length / rest length of the lattice's triangle edges (down
##           the columns, across the rows, the diagonals) between bone heads; tri99 the 99th percentile
##           of the edges in the frame
##   shape   mean angle between the shown and the animated segment directions (degrees)
##   fwd     mean forward offset of the tips from their animated position, figure frame (m)
##   jump    largest distance of a joint from its animated position (m)
##   jump_rel  largest change of a joint since the last frame, figure frame, beyond the change of its
##           animated position (m): a pop. Read on the first frame after a teleport or a camera cut.
## Positions of every joint in the figure frame are kept per frame for frame-rate comparisons.

const Setups := preload("res://bench/setups.gd")

var fig
var groups: Array = []          # group names present
var end_length := {}            # group -> end length used by the rigs
var rest_dist := {}             # group -> Array[PackedFloat32Array] (pair, row)
var tri_edges: Array = []       # skirt lattice edges: [c0, r0, c1, r1, rest]
var frames: Array = []          # per frame: {t, label, groups: {g: {...}}, pos: PackedFloat32Array}
var keep_positions := true
var time := 0.0
var label := ""
var _last := {}                 # group -> [shown, anim] joint positions of the last frame, figure frame


func setup(p_fig, p_end_length: Dictionary) -> void:
	fig = p_fig
	end_length = p_end_length
	groups = []
	for g in ["skirt", "hair", "cape"]:
		if fig.chains.has(g):
			groups.append(g)
	# rest distances between neighbouring chains (skirt: closed ring, cape: open sheet)
	for g in ["skirt", "cape"]:
		if not fig.chains.has(g):
			continue
		var pts := _rest_points(g)
		var closed: bool = g == "skirt"
		var rows: Array = []
		var n: int = pts.size()
		for c in (n if closed else n - 1):
			var a: PackedVector3Array = pts[c]
			var b: PackedVector3Array = pts[(c + 1) % n]
			var r := PackedFloat32Array()
			for j in mini(a.size(), b.size()):
				r.append(a[j].distance_to(b[j]))
			rows.append(r)
		rest_dist[g] = rows
	if fig.chains.has("skirt"):
		var pts := _rest_points("skirt")
		var n: int = pts.size()
		var nr: int = fig.chains["skirt"][0].size()   # bone heads (the tip beyond the hem is not a lattice row)
		for c in n:
			var c1 := (c + 1) % n
			for r in nr:
				if r + 1 < nr:
					tri_edges.append([c, r, c, r + 1, pts[c][r].distance_to(pts[c][r + 1])])
					tri_edges.append([c1, r, c, r + 1, pts[c1][r].distance_to(pts[c][r + 1])])
				if r >= 1:
					tri_edges.append([c, r, c1, r, pts[c][r].distance_to(pts[c1][r])])


func _rest_points(g: String) -> Array:
	var out: Array = []
	for bones in fig.chains[g]:
		var pts := PackedVector3Array()
		var gx: Transform3D = fig.rest_global[bones[0]]
		for b in bones:
			gx = fig.rest_global[b]
			pts.append(gx.origin)
		pts.append(gx * Vector3(0, end_length[g], 0))
		out.append(pts)
	return out


func sample(dt: float) -> void:
	var inv: Transform3D = fig.global_transform.affine_inverse()
	var rec := {"t": time, "label": label, "groups": {}}
	var pos := PackedFloat32Array()
	var all_shown := {}
	for g in groups:
		var vols: Array = []
		for vn in Setups.GROUP_VOLUMES[g]:
			var v: Dictionary = fig.volume(vn)
			if not v.is_empty():
				vols.append(fig.volume_world(v))
		var shown: Array = []
		var anim: Array = []
		for c in fig.chains[g].size():
			var bones: PackedInt32Array = fig.chains[g][c]
			shown.append(fig.chain_points(bones, end_length[g]))
			anim.append(fig.anim_chain_points(bones, end_length[g]))
		all_shown[g] = shown
		var pen := 0.0
		var pen_n := 0
		var pen_at := ""
		var vnames: Array = Setups.GROUP_VOLUMES[g]
		var edge := 0.0
		var edge_at := ""
		var root_in := 0.0
		var root_in_at := ""
		var shape_sum := 0.0
		var shape_n := 0
		var fwd := 0.0
		var jump := 0.0
		var jump_rel := 0.0
		var cur_s := PackedVector3Array()
		var cur_a := PackedVector3Array()
		for c in shown.size():
			for j in shown[c].size():
				cur_s.append(inv * shown[c][j])
				cur_a.append(inv * anim[c][j])
		if _last.has(g) and _last[g][0].size() == cur_s.size():
			for k in cur_s.size():
				var ds: Vector3 = cur_s[k] - _last[g][0][k]
				var da: Vector3 = cur_a[k] - _last[g][1][k]
				jump_rel = maxf(jump_rel, (ds - da).length())
		_last[g] = [cur_s, cur_a]
		for c in shown.size():
			var s: PackedVector3Array = shown[c]
			var a: PackedVector3Array = anim[c]
			for j in s.size():
				if keep_positions:
					var q: Vector3 = inv * s[j]
					pos.append(q.x)
					pos.append(q.y)
					pos.append(q.z)
				jump = maxf(jump, s[j].distance_to(a[j]))
				if j == 0:
					continue
				for wi in vols.size():
					var w: Array = vols[wi]
					var d: float = fig.depth_in(w, s[j])
					if d > 0.0:
						if d > pen:
							pen_at = "%s c%d j%d" % [vnames[wi], c, j]
						pen = maxf(pen, d)
						pen_n += 1
					var base := 0.0
					if j == 1:
						base = maxf(0.0, fig.depth_in(w, s[0]))
						if base > root_in:
							root_in_at = "%s c%d" % [vnames[wi], c]
						root_in = maxf(root_in, base)
					for u in [0.25, 0.5, 0.75]:
						var de: float = fig.depth_in(w, s[j - 1].lerp(s[j], u)) - base
						if de > edge:
							edge = de
							edge_at = "%s seg c%d j%d" % [vnames[wi], c, j]
				var ds := (s[j] - s[j - 1]).normalized()
				var da := (a[j] - a[j - 1]).normalized()
				shape_sum += rad_to_deg(acos(clampf(ds.dot(da), -1.0, 1.0)))
				shape_n += 1
			var tip_off: Vector3 = inv.basis * (s[-1] - a[-1])
			fwd += tip_off.z
		fwd /= maxf(1.0, shown.size())
		var corner := 0.0
		if rest_dist.has(g):
			var rows: Array = rest_dist[g]
			var n := shown.size()
			for k in rows.size():
				var sa: PackedVector3Array = shown[k]
				var sb: PackedVector3Array = shown[(k + 1) % n]
				var rd: PackedFloat32Array = rows[k]
				for j in range(1, rd.size()):
					corner = maxf(corner, sa[j].distance_to(sb[j]) / maxf(rd[j], 1e-4))
					for wi in vols.size():
						for u in [0.25, 0.5, 0.75]:
							var de: float = fig.depth_in(vols[wi], sa[j].lerp(sb[j], u))
							if de > edge:
								edge = de
								edge_at = "%s link c%d j%d" % [vnames[wi], k, j]
		var tri := 0.0
		var tri99 := 0.0
		if g == "skirt" and not tri_edges.is_empty():
			var ratios := PackedFloat32Array()
			for e in tri_edges:
				var r: float = shown[e[0]][e[1]].distance_to(shown[e[2]][e[3]]) / maxf(e[4], 1e-5)
				ratios.append(r)
				tri = maxf(tri, r)
			ratios.sort()
			tri99 = ratios[int(floor(0.99 * (ratios.size() - 1)))]
		rec["groups"][g] = {"tri": tri, "tri99": tri99, "pen": pen, "pen_n": pen_n, "pen_at": pen_at, "edge": maxf(edge, 0.0), "edge_at": edge_at, "root_in": root_in, "root_in_at": root_in_at, "corner": corner,
			"shape": shape_sum / maxf(1.0, shape_n), "fwd": fwd, "jump": jump, "jump_rel": jump_rel}
	if all_shown.has("cape") and all_shown.has("skirt"):
		rec["groups"]["cape"]["under"] = under_depth(all_shown["cape"], all_shown["skirt"])
	var afn = fig.skeleton.get_node_or_null("Afterflow")
	if afn:
		rec["pinched"] = int(afn.get_stats().get("pinched", 0))
	if keep_positions:
		rec["pos"] = pos
	frames.append(rec)
	time += dt


## Deepest cape joint under the skirt: behind the line of a skirt chain, seen from the skirt's axis
## (centre of its roots, mean first-segment direction), within half a column of it sideways (m).
static func under_depth(over: Array, under: Array) -> float:
	var n := under.size()
	var o := Vector3.ZERO
	var u := Vector3.ZERO
	for ch in under:
		o += ch[0]
		u += ch[1] - ch[0]
	o /= float(n)
	u = u.normalized()
	var half := 0.0
	for k in n:
		half = maxf(half, 0.5 * under[k][-1].distance_to(under[(k + 1) % n][-1]))
	var deepest := 0.0
	for ch in over:
		for j in range(1, ch.size()):
			var p: Vector3 = ch[j]
			for sk in under:
				for s in range(1, sk.size()):
					var a: Vector3 = sk[s - 1]
					var b: Vector3 = sk[s]
					var ab := b - a
					var t := clampf((p - a).dot(ab) / maxf(ab.length_squared(), 1e-9), 0.0, 1.0)
					if t <= 0.0 or t >= 1.0:
						continue
					var q := a + ab * t
					var out := q - o
					out -= u * out.dot(u)
					if out.length_squared() < 1e-8:
						continue
					out = out.normalized()
					var d := p - q
					var along := d.dot(out)
					if along >= 0.0 or along < -0.15:
						continue
					if (d - out * along).length() > half:
						continue
					deepest = maxf(deepest, -along)
	return deepest


## Share of the values above the limit.
static func share_over(values: Array, limit: float) -> float:
	if values.is_empty():
		return 0.0
	var n := 0
	for x in values:
		if x > limit:
			n += 1
	return float(n) / float(values.size())


static func percentile(values: Array, q: float) -> float:
	if values.is_empty():
		return 0.0
	var v := values.duplicate()
	v.sort()
	var i := clampi(int(ceil(q * v.size())) - 1, 0, v.size() - 1)
	return float(v[i])


## Aggregates over all frames (and the labelled parts of the course).
func report() -> Dictionary:
	var out := {}
	for g in groups:
		var pen: Array = []
		var edge: Array = []
		var corner := 0.0
		var tri: Array = []
		var root_in := 0.0
		var under: Array = []
		var shape_walk: Array = []
		var tele := 0.0
		var tele_dev := 0.0
		for i in frames.size():
			var f: Dictionary = frames[i]
			var G: Dictionary = f["groups"][g]
			pen.append(G["pen"])
			edge.append(G["edge"])
			corner = maxf(corner, G["corner"])
			tri.append(G.get("tri", 0.0))
			root_in = maxf(root_in, G["root_in"])
			if G.has("under"):
				under.append(G["under"])
			if f["label"] == "walk":
				shape_walk.append(G["shape"])
			# the first frame at or after each teleport
			if i > 0 and frames[i - 1]["label"] != f["label"] and f["label"] in ["teleport", "cut"]:
				tele = maxf(tele, G["jump_rel"])
				tele_dev = maxf(tele_dev, G["jump"])
		var sw := 0.0
		for x in shape_walk:
			sw += x
		out[g] = {
			"pen_max": percentile(pen, 1.0), "pen_p95": percentile(pen, 0.95),
			"pen_frames": pen.filter(func(x): return x > 0.0).size(), "frames": pen.size(),
			"root_in_max": root_in, "under_p95": percentile(under, 0.95), "under_frames": share_over(under, 0.01), "edge_max": percentile(edge, 1.0), "edge_p99": percentile(edge, 0.99), "edge_p95": percentile(edge, 0.95),
			"corner_max": corner, "tri_max": percentile(tri, 1.0), "tri_p99": percentile(tri, 0.99),
			"shape_walk_deg": sw / maxf(1.0, shape_walk.size()),
			"teleport_jump": tele,
			"teleport_from_anim": tele_dev,
		}
		out[g].merge(_stop_response(g))
	return out


## Forward swing of the tips after the full stop from the run (t = 7.6 s): peak, overshoot past the
## final offset, and the time until the offset stays within 5 % of the peak (|peak - final|).
func _stop_response(g: String) -> Dictionary:
	var ts: Array = []
	var xs: Array = []
	for f in frames:
		if f["t"] >= 7.6 and f["t"] < 9.0:
			ts.append(f["t"])
			xs.append(f["groups"][g]["fwd"])
	if xs.size() < 4:
		return {}
	var final := 0.0
	var nf := 0
	for i in xs.size():
		if ts[i] >= 8.7:
			final += xs[i]
			nf += 1
	final /= maxf(1.0, nf)
	var peak := final
	for x in xs:
		if absf(x - final) > absf(peak - final):
			peak = x
	var band := 0.05 * absf(peak - final)
	var settle := 0.0
	for i in xs.size():
		if absf(xs[i] - final) > band:
			settle = ts[i] - 7.6
	return {"stop_peak": peak, "stop_final": final, "stop_overshoot": absf(peak - final), "stop_settle_s": settle}
