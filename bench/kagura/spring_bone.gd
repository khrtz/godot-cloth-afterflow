extends RefCounted
## The baseline for UnityChanKAGURA: UnityChanSpringBone 1.1 ported to GDScript, run with the author's
## settings from the prefab (scripts/kagura/read_prefab.py -> out/kagura/springbone.json).
##
## Ported from UnityChanSpringBone (https://github.com/unity3d-jp/UnityChanSpringBone), release 1.1 as
## shipped in UnityChanKAGURA 1.0.4: Runtime/SpringBone.cs, SpringManager.cs, AngleLimits.cs,
## Colliders/SpringSphereCollider.cs, SpringCapsuleCollider.cs, SpringPanelCollider.cs.
##
##   MIT License
##   Copyright (c) 2018 Unity Technologies
##   Permission is hereby granted, free of charge, to any person obtaining a copy of this software and
##   associated documentation files (the "Software"), to deal in the Software without restriction,
##   including without limitation the rights to use, copy, modify, merge, publish, distribute,
##   sublicense, and/or sell copies of the Software, and to permit persons to whom the Software is
##   furnished to do so, subject to the following conditions:
##   The above copyright notice and this permission notice shall be included in all copies or
##   substantial portions of the Software.
##   THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR IMPLIED, INCLUDING BUT
##   NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND
##   NONINFRINGEMENT. IN NO EVENT SHALL THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM,
##   DAMAGES OR OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM, OUT
##   OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.
##
## What is kept as in the original: one Verlet step per call with the manager's fixed time step
## (simulationFrameRate 60), the force (stiffness toward the rest direction, springForce, gravity),
## dragForce on the velocity, the length fix, ground (y = 0), then the colliders (capsules, spheres,
## panels in that order), the angle limits, and the rotation from the tip; bounce 0 and friction 1 make
## a collision stop the tip (prevTip = currTip). Length limits are on but the prefab sets no targets.
## boneIsAnimatedStates stays false (the dance does not move these bones), so dynamicRatio is not used.
## No wind (the scene's ForceProviders are not part of the figure).
##
## Axes: Unity is left-handed; every Unity position and direction here is the Godot one mirrored in x
## (M = diag(-1, 1, 1)). The solver only uses dot products, lengths, and vectors built from the
## colliders' and pivots' frames, so it runs on Godot vectors as is, with the frames' axes mapped:
## Unity's -right (the pivot's forward) is Godot's +x, -up is -y, -forward is -z; a collider's local
## up (capsule) is +y and a panel's normal is +z. Collider and pivot transforms are converted by
## read_prefab.py.
##
## Differences from running it in Unity: the tips start from the first frame of the dance (Unity starts
## them from the bind pose and the first frames jump); the bones' global transforms are composed here
## from the skeleton's rest (the caller passes them in), not read from Unity transforms; every scale is
## taken as 1 (all of KAGURA's are), so TransformDirection with and without scale agree.
##
## Checked against a second transcription of the C# in Unity's own axes (scripts/kagura/springbone_ref.py
## with bench/kagura/test_chain.gd: a chain with every collider kind, the ground, the three pivot kinds,
## bounce and friction, 10 frames, and the dance's skirt from the port's record).

const MAGNITUDE_THRESHOLD := 0.001
const BOUNCE_THRESHOLD := 0.0001

var gravity := Vector3(0, -10, 0)
var time_step := 1.0 / 60.0
var bounce := 0.0
var friction := 1.0
var enable_angle_limits := true
var enable_collision := true
var enable_length_limits := true
var collide_with_ground := true
var ground_height := 0.0

# per spring bone (arrays indexed by spring index)
var bone: PackedInt32Array            # skeleton bone index
var parent: PackedInt32Array          # skeleton index of the parent
var initial_local_rotation: Array     # Quaternion
var local_position: PackedVector3Array
var bone_axis: PackedVector3Array
var spring_length: PackedFloat32Array
var curr_tip: PackedVector3Array
var prev_tip: PackedVector3Array
var stiffness: PackedFloat32Array
var drag: PackedFloat32Array
var spring_force: PackedVector3Array
var radius: PackedFloat32Array
var angular_stiffness: PackedFloat32Array
var y_limits: Array                   # [active, min, max]
var z_limits: Array
var pivot_bone: PackedInt32Array      # -1: no pivot
var pivot_local: Array                # Transform3D from the pivot's bone
var colliders_of: Array               # Array[PackedInt32Array] into the collider arrays, in check order
var collisions: PackedInt32Array      # per spring: collided on the last step (0/1, ground = 2)

# colliders
var col_name: PackedStringArray
var col_kind: PackedStringArray       # sphere / capsule / panel
var col_bone: PackedInt32Array
var col_local: Array                  # Transform3D from the bone
var col_radius: PackedFloat32Array
var col_height: PackedFloat32Array
var col_width: PackedFloat32Array

var index_of_bone := {}               # skeleton index -> spring index
var spring_of: PackedInt32Array       # skeleton index -> spring index or -1
var col_world: Array                  # per step: collider transform (world) and its inverse
var col_inv: Array


## setup: the parsed springbone.json, the skeleton (for names and rest), the global transforms of all
## bones (skeleton space) in the pose to start from, with the spring bones at their initial rotation.
func setup(cfg: Dictionary, sk: Skeleton3D) -> void:
	var m: Dictionary = cfg["managers"][0]
	gravity = _v(m["gravity"])
	time_step = 1.0 / float(m["simulationFrameRate"])
	bounce = float(m["bounce"])
	friction = float(m["friction"])
	enable_angle_limits = int(m["enableAngleLimits"]) != 0
	enable_collision = int(m["enableCollision"]) != 0
	enable_length_limits = int(m["enableLengthLimits"]) != 0
	collide_with_ground = int(m["collideWithGround"]) != 0
	ground_height = float(m["groundHeight"])
	var col_index := {}
	for c in cfg["colliders"]:
		col_index[c["name"]] = col_name.size()
		col_name.append(c["name"])
		col_kind.append(c["kind"])
		col_bone.append(sk.find_bone(c["bone"]))
		var t := Transform3D(Basis(_q(c["rotation"])).scaled(_v(c["scale"])), _v(c["position"]))
		col_local.append(t)
		col_radius.append(float(c.get("radius", 0.0)))
		col_height.append(float(c.get("height", 0.0)))
		col_width.append(float(c.get("width", 0.0)))
	for b in cfg["bones"]:
		if int(b["enabled"]) == 0:
			continue
		var bi := sk.find_bone(b["name"])
		index_of_bone[bi] = bone.size()
		bone.append(bi)
		parent.append(sk.get_bone_parent(bi))
		initial_local_rotation.append(_q(b["local_rotation"]))
		local_position.append(sk.get_bone_rest(bi).origin)
		stiffness.append(float(b["stiffnessForce"]))
		drag.append(float(b["dragForce"]))
		spring_force.append(_v(b["springForce"]))
		radius.append(float(b["radius"]))
		angular_stiffness.append(float(b["angularStiffness"]))
		var ya: Dictionary = b["yAngleLimits"]
		var za: Dictionary = b["zAngleLimits"]
		y_limits.append([int(ya["active"]) != 0, float(ya["min"]), float(ya["max"])])
		z_limits.append([int(za["active"]) != 0, float(za["min"]), float(za["max"])])
		if b["pivot"] != null:
			pivot_bone.append(sk.find_bone(b["pivot"]["bone"]))
			pivot_local.append(Transform3D(Basis(_q(b["pivot"]["rotation"])), _v(b["pivot"]["position"])))
		else:
			pivot_bone.append(-1)
			pivot_local.append(Transform3D())
		var cl := PackedInt32Array()
		for kind in ["capsule", "sphere", "panel"]:   # SpringBone.CheckForCollision's order
			for cn in b["colliders"]:   # collider.enabled is checked per step in the C#; the prefab never toggles it
				if col_index.has(cn) and col_kind[col_index[cn]] == kind and int(cfg["colliders"][col_index[cn]].get("enabled", 1)) != 0:
					cl.append(col_index[cn])
		colliders_of.append(cl)
	collisions.resize(bone.size())
	spring_of.resize(sk.get_bone_count())
	spring_of.fill(-1)
	for i in bone.size():
		spring_of[bone[i]] = i
	col_world.resize(col_name.size())
	col_inv.resize(col_name.size())
	for i in bone.size():
		for c in (colliders_of[i] as PackedInt32Array):
			if spring_of[col_bone[c]] >= 0:
				push_error("collider %s hangs on a spring bone; the per-step cache assumes body bones" % col_name[c])


## SpringBone.Initialize for every bone: bone axis and length from the children, tips at the children.
## gpos/grot: global positions and rotations of all skeleton bones in the starting pose.
func initialize(sk: Skeleton3D, gpos: PackedVector3Array, grot: Array) -> void:
	bone_axis.resize(bone.size())
	spring_length.resize(bone.size())
	curr_tip.resize(bone.size())
	prev_tip.resize(bone.size())
	for i in bone.size():
		var b := bone[i]
		var child := _child_position(sk, b, gpos, grot)
		var inv: Quaternion = (grot[b] as Quaternion).inverse()
		bone_axis[i] = (inv * (child - gpos[b])).normalized()
		spring_length[i] = gpos[b].distance_to(child)
		curr_tip[i] = child
		prev_tip[i] = child


func _child_position(sk: Skeleton3D, b: int, gpos: PackedVector3Array, grot: Array) -> Vector3:
	var kids := sk.get_bone_children(b)
	if kids.is_empty():
		push_warning("spring bone %s has no child" % sk.get_bone_name(b))
		return gpos[b] + (grot[b] as Quaternion) * Vector3(0.1, 0, 0)   # Unity: position + right * -0.1
	if kids.size() == 1:
		return gpos[kids[0]]
	var sum := Vector3.ZERO
	var avg := 0.0
	for k in kids:
		sum += gpos[k]
		avg += gpos[k].distance_to(gpos[b])
	avg /= kids.size()
	sum /= kids.size()
	return gpos[b] + avg * (sum - gpos[b]).normalized()


## One SpringManager.UpdateDynamics. Spring bones are updated in skeleton order (parents first, like the
## manager's depth order; chains do not read each other). gpos/grot hold the current globals of every
## bone; local_rot the local rotations; both are updated for the spring bones and the bones below them.
## Returns nothing; local_rot[b] of every spring bone is its new localRotation.
func step(sk_parent: PackedInt32Array, local_pos: PackedVector3Array, local_rot: Array,
		gpos: PackedVector3Array, grot: Array, dirty_from: PackedInt32Array) -> void:
	# dirty_from: bones (in skeleton order) whose globals must be recomposed from the parent after the
	# spring bones above them moved (every bone below a spring bone, spring bones included)
	for c in col_name.size():   # colliders hang on body bones, which the springs do not move
		var t := Transform3D(Basis(grot[col_bone[c]] as Quaternion), gpos[col_bone[c]]) * (col_local[c] as Transform3D)
		col_world[c] = t
		col_inv[c] = t.affine_inverse()
	for b in dirty_from:
		var p := sk_parent[b]
		var pr: Quaternion = grot[p]
		gpos[b] = gpos[p] + pr * local_pos[b]
		var i := spring_of[b]
		if i >= 0:
			local_rot[b] = _update(i, gpos[b], pr, local_rot[b], gpos, grot)
		grot[b] = pr * (local_rot[b] as Quaternion)


func _update(i: int, head: Vector3, parent_rot: Quaternion, current_local: Quaternion,
		gpos: PackedVector3Array, grot: Array) -> Quaternion:
	var dt := time_step
	# UpdateSpring
	var base_rot: Quaternion = parent_rot * (initial_local_rotation[i] as Quaternion)
	var oriented_initial := head + base_rot * (bone_axis[i] * spring_length[i])
	var force := stiffness[i] * (oriented_initial - curr_tip[i])
	force += spring_force[i] + gravity
	force *= 0.5 * dt * dt
	var temp := curr_tip[i]
	force += (1.0 - drag[i]) * (curr_tip[i] - prev_tip[i])
	var tip := curr_tip[i] + force
	prev_tip[i] = temp
	var h2t := tip - head
	var mag := h2t.length()
	if mag <= MAGNITUDE_THRESHOLD:
		h2t = (parent_rot * current_local) * bone_axis[i]
	else:
		h2t /= mag
	tip = head + spring_length[i] * h2t
	curr_tip[i] = tip
	# SatisfyConstraintsAndComputeRotation (no length-limit targets in the prefab)
	var had := false
	collisions[i] = 0
	if collide_with_ground:
		had = _ground(i, head, (parent_rot * current_local) * bone_axis[i])
		if had:
			collisions[i] = 2
	if enable_collision and not had:
		had = _collide(i, head, gpos, grot)
		if had:
			collisions[i] = 1
	if enable_angle_limits:
		_angle_limits(i, head, parent_rot, current_local, gpos, grot)
	tip = curr_tip[i]
	if is_nan(tip.x) or is_nan(tip.y) or is_nan(tip.z):
		tip = head + base_rot * bone_axis[i] * spring_length[i]
		curr_tip[i] = tip
		prev_tip[i] = tip
	# ComputeRotation (FromToRotation of a zero vector is the identity)
	var local_vec := _n(base_rot.inverse() * (tip - head))
	var aim := Quaternion.IDENTITY if local_vec == Vector3.ZERO else Quaternion(bone_axis[i], local_vec)
	return ((initial_local_rotation[i] as Quaternion) * aim).normalized()


## world_axis: the bone's axis in its current (last step's) world rotation, FixBoneLength's fallback
func _ground(i: int, head: Vector3, world_axis: Vector3) -> bool:
	var tail := curr_tip[i]
	var length := (tail - head).length()
	var h := head
	h.y -= ground_height
	tail.y -= ground_height
	var res := _aligned_plane(h, length, tail, radius[i], 1)
	if res[0] == 0:
		return false
	tail = res[1]
	tail.y += ground_height
	curr_tip[i] = _fix_length(head, tail, 0.5 * spring_length[i], spring_length[i], world_axis)
	prev_tip[i] = curr_tip[i]
	return true


func _fix_length(head: Vector3, tail: Vector3, min_len: float, max_len: float, world_axis: Vector3) -> Vector3:
	var h2t := tail - head
	var mag := h2t.length()
	if mag <= MAGNITUDE_THRESHOLD:
		return head + world_axis * min_len
	var nm := clampf(mag, min_len, max_len)
	return head + (nm / mag) * h2t


func _collide(i: int, head: Vector3, gpos: PackedVector3Array, grot: Array) -> bool:
	var desired := curr_tip[i]
	var hit_normal := Vector3(0, 0, 1)
	var had := false
	for c in (colliders_of[i] as PackedInt32Array):
		var t: Transform3D = col_world[c]
		var inv: Transform3D = col_inv[c]
		var res: Array
		match col_kind[c]:
			"capsule":
				res = _capsule(c, t, inv, head, curr_tip[i], radius[i])
			"sphere":
				res = _sphere(c, t, inv, head, curr_tip[i], radius[i])
			"panel":
				res = _panel(c, t, inv, head, spring_length[i], curr_tip[i], radius[i])
		if res[0] != 0:
			curr_tip[i] = res[1]
			if res[2] != null:   # null: the collider left hitNormal as it was
				hit_normal = res[2]
			had = true
	if had:
		var incident := desired - prev_tip[i]
		var reflected := incident - 2.0 * incident.dot(hit_normal) * hit_normal   # Vector3.Reflect
		var up := reflected.dot(hit_normal) * hit_normal
		var lateral := reflected - up
		var bounce_v := bounce * up + (1.0 - friction) * lateral
		if bounce_v.length_squared() > BOUNCE_THRESHOLD:
			var travelled := (curr_tip[i] - prev_tip[i]).length()
			prev_tip[i] = curr_tip[i] - bounce_v
			curr_tip[i] += maxf(0.0, bounce_v.length() - travelled) * _n(bounce_v)
		else:
			prev_tip[i] = curr_tip[i]
	return had


## [status, new tail, hit normal]; status 0 none, 1 tail collision, 2 head embedded
func _sphere(c: int, t: Transform3D, inv: Transform3D, head: Vector3, tail: Vector3, tail_radius: float) -> Array:
	var lh := inv * head
	var lt := inv * tail
	var lr := (inv.basis * Vector3(tail_radius, 0, 0)).length()
	var r := _sphere_local(lh, lt, lr, Vector3.ZERO, col_radius[c])
	if r[0] == 0:
		return [0, tail, Vector3.ZERO]
	var nt: Vector3 = r[1]
	return [r[0], t * nt, _n(t.basis * _n(nt))]


func _sphere_local(lh: Vector3, lt: Vector3, lr: float, origin: Vector3, sr: float) -> Array:
	var comb := sr + lr
	if (lt - origin).length_squared() >= comb * comb:
		return [0, lt]
	if (lh - origin).length_squared() <= sr * sr:
		return [2, origin + _n(lt - origin) * comb]
	var head_r := (lt - lh).length()
	var ix := _intersection(lh, head_r, origin, comb)
	if ix.size() > 0:
		lt = _new_tail(ix, lt)
	return [1, lt]


## Sphere-sphere intersection circle: [origin, up, radius], or [] when the centres coincide.
func _intersection(oa: Vector3, ra: float, ob: Vector3, rb: float) -> Array:
	var a2b := ob - oa
	var d2 := a2b.length_squared()
	var d := sqrt(d2)
	if d <= 0.0:
		return []
	var ra2 := ra * ra
	var rb2 := rb * rb
	var den := 0.5 / d
	var sub := d2 - rb2 + ra2
	var x := sub * den
	var sq := sub * sub
	var ir := sqrt(maxf(4.0 * d2 * ra2 - sq, 0.0)) * den if 4.0 * d2 * ra2 - sq >= 0.0 else NAN
	var up := a2b / d
	return [oa + x * up, up, ir]


func _new_tail(ix: Array, tail: Vector3) -> Vector3:
	var o: Vector3 = ix[0]
	var up: Vector3 = ix[1]
	var nt := tail - up.dot(tail - o) * up
	var v := nt - o
	return o + float(ix[2]) * _n(v)


func _capsule(c: int, t: Transform3D, w2l: Transform3D, head: Vector3, tail: Vector3, mover_radius: float) -> Array:
	var r := col_radius[c]
	var height := col_height[c]
	if r <= 0.0001:
		return [0, tail, Vector3.ZERO]
	var rscale := (w2l.basis * Vector3(1, 0, 0)).length()
	var lh := w2l * head
	var lm := w2l * tail
	var lmr := mover_radius * rscale
	var above := lm.y >= height
	if lm.y <= 0.0 or above:
		var so := Vector3(0, height if above else 0.0, 0)
		var comb := lmr + r
		if (lm - so).length_squared() >= comb * comb:
			return [0, tail, Vector3.ZERO]
		if (lh - so).length_squared() <= r * r:
			var ln := _n(lm - so)
			lm = so + ln * comb
			return [2, t * lm, _n(t.basis * ln)]
		var head_r := (lm - lh).length()
		var ix := _intersection(lh, head_r, so, comb)
		var normal = null
		if ix.size() > 0:
			lm = _new_tail(ix, lm)
			tail = t * lm
			normal = _n(t.basis * _n(lm - so))
		return [1, tail, normal]
	# cylinder
	var o2m := Vector2(lm.x, lm.z)
	var comb2 := r + lmr
	if o2m.length_squared() <= comb2 * comb2:
		var n := o2m.normalized() if o2m.length() > 1e-5 else Vector2.ZERO
		o2m = comb2 * n
		var nl := Vector3(o2m.x, lm.y, o2m.y)
		var hn := _n(t.basis * Vector3(n.x, 0, n.y))
		var status := 2 if Vector2(lh.x, lh.z).length_squared() <= r * r else 1
		return [status, t * nl, hn]
	return [0, tail, Vector3.ZERO]


func _panel(c: int, t: Transform3D, inv: Transform3D, head: Vector3, length: float, tail: Vector3, tail_radius: float) -> Array:
	var lt := inv * tail
	var ltr := (inv.basis * Vector3(tail_radius, 0, 0)).length()
	if lt.z >= ltr:
		return [0, tail, Vector3.ZERO]
	var lh := inv * head
	var ll := (inv.basis * Vector3(length, 0, 0)).length()
	var hw := 0.5 * col_width[c]
	var hh := 0.5 * col_height[c]
	var aw := hw + ltr
	var ah := hh + ltr
	if absf(lt.y) >= ah or absf(lt.x) >= aw:
		return [0, tail, Vector3.ZERO]
	var status := 1
	if lh.z <= 0.0 and lt.z <= 0.0:
		if absf(lh.y) > hh:
			hh = -hh if lt.y < 0.0 else hh
			lt = Vector3(lt.x, hh, lt.z)
		elif absf(lh.x) > hw:
			hw = -hw if lt.x < 0.0 else hw
			lt = Vector3(hw, lt.y, lt.z)
		else:
			status = 2
			lt = lh
			lt.z = ltr
	else:
		if absf(lt.y) > hh:
			hh = -hh if lt.y < 0.0 else hh
			var ln := _n(Vector3(0, lt.y - hh, lt.z))
			lt = Vector3(lt.x, hh, 0) + ltr * ln
		elif absf(lt.x) > hw:
			hw = -hw if lt.x < 0.0 else hw
			var ln2 := _n(Vector3(lt.x - hw, 0, lt.z))
			lt = Vector3(hw, lt.y, 0) + ltr * ln2
		else:
			var r := _aligned_plane(lh, ll, lt, ltr, 2)
			status = r[0]
			lt = r[1]
	if status != 0:
		return [status, t * lt, _n(t.basis.z)]
	return [0, tail, Vector3.ZERO]


## SpringPanelCollider.CheckForCollisionWithAlignedPlaneAndReact; axis 1 = y (ground), 2 = z (panel)
func _aligned_plane(lh: Vector3, length: float, lt: Vector3, lr: float, z: int) -> Array:
	if lt[z] >= lr:
		return [0, lt]
	var status := 1
	var nt := lh
	if lh[z] + length <= lr:
		nt[z] += length
		status = 2
	else:
		var xi := (z + 1) % 3
		var yi := (z + 2) % 3
		var above := lh[z] - lr
		var pl := sqrt(maxf(length * length - above * above, 0.0)) if length * length - above * above >= 0.0 else NAN
		var bv := lt - lh
		var pv := Vector2(bv[xi], bv[yi])
		var pvl := pv.length()
		if pvl > 0.001:
			var pr := (pl / pvl) * pv
			nt[xi] += pr.x
			nt[yi] += pr.y
			nt[z] = lr
	return [status, nt]


func _angle_limits(i: int, head: Vector3, parent_rot: Quaternion, current_local: Quaternion,
		gpos: PackedVector3Array, grot: Array) -> void:
	var ya: Array = y_limits[i]
	var za: Array = z_limits[i]
	if (not ya[0] and not za[0]) or pivot_bone[i] < 0:
		return
	var pb := pivot_bone[i]
	var prot: Quaternion
	if pb == bone[i]:
		prot = parent_rot * current_local   # the bone's transform still holds last step's rotation
	else:
		prot = grot[pb]
	var pbasis := Basis(prot) * (pivot_local[i] as Transform3D).basis
	var vec := curr_tip[i] - head
	var forward := pbasis.x                 # Unity: -pivot.right
	if ya[0]:
		vec = _constrain(-pbasis.y, -pbasis.z, forward, angular_stiffness[i], vec, ya[1], ya[2])
	if za[0]:
		vec = _constrain(-pbasis.z, -pbasis.y, forward, angular_stiffness[i], vec, za[1], za[2])
	curr_tip[i] = head + vec


## AngleLimits.ConstrainVector
func _constrain(side: Vector3, up: Vector3, forward: Vector3, spring: float, vec: Vector3, lo: float, hi: float) -> Vector3:
	var dt := time_step
	var up_n := up.normalized()
	var up_proj := up_n * vec.dot(up_n)
	var proj := vec - up_proj
	var pm := proj.length()
	var sine := clampf((proj / pm).dot(side), -1.0, 1.0)
	var ang := rad_to_deg(asin(sine))
	var acc := -ang * spring
	ang += acc * dt * dt
	ang = clampf(ang, lo, hi)
	var limit := lo if ang < 0.0 else hi
	ang = _falloff(ang, limit) * limit
	var rad := deg_to_rad(ang)
	var np := (sin(rad) * side + cos(rad) * forward) * pm
	return np + up_proj


## Unity's Vector3.normalized: zero when the length is 1e-5 or less, or not a number (no warning; the
## original lets a NaN from a missed sphere intersection run on, and SpringBone resets the tip after).
static func _n(v: Vector3) -> Vector3:
	var m := v.length()
	return v / m if m > 1e-5 else Vector3.ZERO


static func _falloff(value: float, rng: float) -> float:
	if absf(rng) <= 0.0001:
		return 0.0
	var n := clampf(value / rng, 0.0, 1.0)
	return minf(n, sqrt(n))


static func _v(a: Array) -> Vector3:
	return Vector3(float(a[0]), float(a[1]), float(a[2]))


static func _q(a: Array) -> Quaternion:
	return Quaternion(float(a[0]), float(a[1]), float(a[2]), float(a[3])).normalized()
