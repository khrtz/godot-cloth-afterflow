"""Check the UnityChanSpringBone port (bench/kagura/spring_bone.gd) against the C# on a small chain.

    python scripts/kagura/springbone_ref.py [--godot <exe>] [--out out/kagura/test_chain] [--frames 10]

The Godot executable: --godot, else the environment variable GODOT, else godot / godot4 on PATH.

This file is a second, independent transcription of UnityChanSpringBone 1.1 (SpringBone.UpdateSpring,
SatisfyConstraintsAndComputeRotation, CheckForGroundCollision, CheckForCollision, FixBoneLength,
ComputeRotation, AngleLimits.ConstrainVector, the sphere / capsule / panel colliders,
SpringManager.UpdateDynamics) written line by line from the C#, in Unity's own space (left-handed, no
mirror) with Unity's helpers (Vector3.normalized is zero at 1e-5 or below, Vector3.Project,
Vector3.Reflect, Quaternion.FromToRotation by the Moller-Hughes matrix as Unity's C++ does it,
Quaternion.Lerp). It builds two test scenes in Unity's axes (a moving body with a three-bone chain, a
bone with two children, a sphere, a capsule, a panel, the ground, angle limits with a pivot on the body,
on the bone itself and on an ancestor spring; case "author" with bounce 0 / friction 1 as KAGURA has it,
case "bounce" with bounce 0.4 / friction 0.3 and a slanted gravity), steps them here, converts them to
Godot's axes the way read_prefab.py does (x mirrored), runs bench/kagura/test_chain.gd on the port with
the same input, and compares the tips and the local rotations frame by frame (tolerance 1e-5).

Ported from UnityChanSpringBone (MIT License, Copyright (c) 2018 Unity Technologies); see
bench/kagura/spring_bone.gd for the full notice.
"""

import argparse
import json
import math
import os
import shutil
import subprocess
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, "..", ".."))
TOL = 1e-5


# ---- Unity helpers ------------------------------------------------------------------------------

def V(*a):
    return np.array(a, dtype=np.float64)


def normalized(v):            # Vector3.normalized / Vector2.normalized (kEpsilon 1e-5)
    m = float(np.linalg.norm(v))
    return v / m if m > 1e-5 else np.zeros_like(v)


def project(v, n):            # Vector3.Project
    s = float(np.dot(n, n))
    if s < 1.401298e-45:
        return np.zeros(3)
    return n * float(np.dot(v, n)) / s


def reflect(v, n):            # Vector3.Reflect
    return -2.0 * float(np.dot(n, v)) * n + v


def qmul(a, b):               # Quaternion * Quaternion, (x, y, z, w)
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return np.array([aw * bx + ax * bw + ay * bz - az * by, aw * by + ay * bw + az * bx - ax * bz,
                     aw * bz + az * bw + ax * by - ay * bx, aw * bw - ax * bx - ay * by - az * bz])


def qinv(q):                  # Quaternion.Inverse (conjugate)
    return np.array([-q[0], -q[1], -q[2], q[3]])


def qrot(q, v):               # Quaternion * Vector3
    u = q[:3]
    w = q[3]
    t = 2.0 * np.cross(u, v)
    return v + w * t + np.cross(u, t)


def qaxis(axis, deg):
    a = normalized(np.asarray(axis, dtype=np.float64)) * math.sin(math.radians(deg) / 2)
    return np.array([a[0], a[1], a[2], math.cos(math.radians(deg) / 2)])


def mat_to_quat(m):           # Unity's MatrixToQuaternion
    tr = m[0, 0] + m[1, 1] + m[2, 2]
    if tr > 0.0:
        r = math.sqrt(tr + 1.0)
        w = 0.5 * r
        r = 0.5 / r
        return np.array([(m[2, 1] - m[1, 2]) * r, (m[0, 2] - m[2, 0]) * r, (m[1, 0] - m[0, 1]) * r, w])
    nxt = [1, 2, 0]
    i = 0
    if m[1, 1] > m[0, 0]:
        i = 1
    if m[2, 2] > m[i, i]:
        i = 2
    j = nxt[i]
    k = nxt[j]
    r = math.sqrt(m[i, i] - m[j, j] - m[k, k] + 1.0)
    q = [0.0, 0.0, 0.0, 0.0]
    q[i] = 0.5 * r
    r = 0.5 / r
    q[3] = (m[k, j] - m[j, k]) * r
    q[j] = (m[j, i] + m[i, j]) * r
    q[k] = (m[k, i] + m[i, k]) * r
    return np.array(q)


def from_to_rotation(a, b):   # Quaternion.FromToRotation (FromToQuaternionSafe -> Matrix3x3f::SetFromToRotation)
    la = float(np.linalg.norm(a))
    lb = float(np.linalg.norm(b))
    if la < 1e-5 or lb < 1e-5:
        return V(0, 0, 0, 1)
    f = a / la
    t = b / lb
    e = float(np.dot(f, t))
    m = np.zeros((3, 3))
    if abs(e) > 1.0 - 1e-6:   # nearly parallel
        x = np.abs(f)
        if x[0] < x[1]:
            x = V(1, 0, 0) if x[0] < x[2] else V(0, 0, 1)
        else:
            x = V(0, 1, 0) if x[1] < x[2] else V(0, 0, 1)
        u = x - f
        v = x - t
        c1 = 2.0 / float(np.dot(u, u))
        c2 = 2.0 / float(np.dot(v, v))
        c3 = c1 * c2 * float(np.dot(u, v))
        for i in range(3):
            for j in range(3):
                m[i, j] = -c1 * u[i] * u[j] - c2 * v[i] * v[j] + c3 * v[i] * u[j]
            m[i, i] += 1.0
    else:
        v = np.cross(f, t)
        h = 1.0 / (1.0 + e)
        hvx = h * v[0]
        hvz = h * v[2]
        hvxy = hvx * v[1]
        hvxz = hvx * v[2]
        hvyz = hvz * v[1]
        m[0, 0] = e + hvx * v[0]
        m[0, 1] = hvxy - v[2]
        m[0, 2] = hvxz + v[1]
        m[1, 0] = hvxy + v[2]
        m[1, 1] = e + h * v[1] * v[1]
        m[1, 2] = hvyz - v[0]
        m[2, 0] = hvxz - v[1]
        m[2, 1] = hvyz + v[0]
        m[2, 2] = e + hvz * v[2]
    q = mat_to_quat(m)
    return q / np.linalg.norm(q)


def qlerp(a, b, t):           # Quaternion.Lerp (normalised; sign of b follows a)
    t = min(max(t, 0.0), 1.0)
    if float(np.dot(a, b)) < 0.0:
        q = a * (1.0 - t) - b * t
    else:
        q = a * (1.0 - t) + b * t
    return q / np.linalg.norm(q)


# ---- a Unity transform tree (unit scale) -----------------------------------------------------------

class Tf:
    def __init__(self, name, parent=None, lpos=(0, 0, 0), lrot=(0, 0, 0, 1)):
        self.name = name
        self.parent = parent
        self.children = []
        self.lpos = np.asarray(lpos, dtype=np.float64)
        self.lrot = np.asarray(lrot, dtype=np.float64)
        self.wpos = None      # only for the root: set from outside
        self.wrot = None
        if parent:
            parent.children.append(self)

    @property
    def position(self):
        if self.wpos is not None:   # the root, or a bone the animation drives (set from outside)
            return self.wpos
        return self.parent.position + qrot(self.parent.rotation, self.lpos)

    @property
    def rotation(self):
        if self.wrot is not None:
            return self.wrot
        return qmul(self.parent.rotation, self.lrot)

    def right(self):
        return qrot(self.rotation, V(1, 0, 0))

    def up(self):
        return qrot(self.rotation, V(0, 1, 0))

    def forward(self):
        return qrot(self.rotation, V(0, 0, 1))

    def transform_point(self, p):
        return self.position + qrot(self.rotation, p)

    def inverse_transform_point(self, p):
        return qrot(qinv(self.rotation), p - self.position)

    def transform_direction(self, d):
        return qrot(self.rotation, d)

    def inverse_transform_direction(self, d):
        return qrot(qinv(self.rotation), d)


NO, HEAD_EMBEDDED, TAIL = 0, 1, 2


# ---- colliders (SpringSphereCollider / SpringCapsuleCollider / SpringPanelCollider) ---------------

def sphere_intersection(oa, ra, ob, rb):
    a2b = ob - oa
    d2 = float(np.dot(a2b, a2b))
    d = math.sqrt(d2)
    if d <= 0.0:
        return None
    ra2 = ra * ra
    rb2 = rb * rb
    den = 0.5 / d
    sub = d2 - rb2 + ra2
    x = sub * den
    sq = sub * sub
    s = 4.0 * d2 * ra2 - sq
    ir = (math.sqrt(s) if s >= 0.0 else float("nan")) * den
    up = a2b / d
    return (oa + x * up, up, ir)


def new_tail(ix, tail):
    o, up, r = ix
    nt = tail - float(np.dot(up, tail - o)) * up
    return o + r * normalized(nt - o)


def sphere_local(lh, lt, lr, origin, sr):
    comb = sr + lr
    if float(np.dot(lt - origin, lt - origin)) >= comb * comb:
        return NO, lt
    o2h = lh - origin
    if float(np.dot(o2h, o2h)) <= sr * sr:
        return HEAD_EMBEDDED, origin + normalized(lt - origin) * comb
    hr = float(np.linalg.norm(lt - lh))
    ix = sphere_intersection(lh, hr, origin, comb)
    if ix is not None:
        lt = new_tail(ix, lt)
    return TAIL, lt


class Sphere:
    def __init__(self, tf, radius):
        self.tf = tf
        self.radius = radius

    def check(self, head, tail, tail_radius, hit_normal):
        lh = self.tf.inverse_transform_point(head)
        lt = self.tf.inverse_transform_point(tail)
        lr = float(np.linalg.norm(self.tf.inverse_transform_direction(V(tail_radius, 0, 0))))
        res, lt = sphere_local(lh, lt, lr, V(0, 0, 0), self.radius)
        if res != NO:
            tail = self.tf.transform_point(lt)
            hit_normal = normalized(self.tf.transform_direction(normalized(lt)))
        return res, tail, hit_normal


class Capsule:
    def __init__(self, tf, radius, height):
        self.tf = tf
        self.radius = radius
        self.height = height

    def check(self, head, mover, mover_radius, hit_normal):
        if self.radius <= 0.0001:
            return NO, mover, hit_normal
        rscale = 1.0   # worldToLocal.MultiplyVector((1,0,0)).magnitude at unit scale
        lh = self.tf.inverse_transform_point(head)
        lm = self.tf.inverse_transform_point(mover)
        lmr = mover_radius * rscale
        above = lm[1] >= self.height
        if (lm[1] <= 0.0) or above:
            so = V(0, self.height if above else 0.0, 0)
            comb = lmr + self.radius
            if float(np.dot(lm - so, lm - so)) >= comb * comb:
                return NO, mover, hit_normal
            o2h = lh - so
            if float(np.dot(o2h, o2h)) <= self.radius * self.radius:
                ln = normalized(lm - so)
                lm = so + ln * comb
                return HEAD_EMBEDDED, self.tf.transform_point(lm), normalized(self.tf.transform_direction(ln))
            hr = float(np.linalg.norm(lm - lh))
            ix = sphere_intersection(lh, hr, so, comb)
            if ix is not None:
                lm = new_tail(ix, lm)
                mover = self.tf.transform_point(lm)
                hit_normal = normalized(self.tf.transform_direction(normalized(lm - so)))
            return TAIL, mover, hit_normal
        o2m = V(lm[0], lm[2])
        comb = self.radius + lmr
        if float(np.dot(o2m, o2m)) <= comb * comb:
            n = normalized(o2m)
            o2m = comb * n
            nl = V(o2m[0], lm[1], o2m[1])
            mover = self.tf.transform_point(nl)
            hit_normal = normalized(self.tf.transform_direction(V(n[0], 0, n[1])))
            o2h = V(lh[0], lh[2])
            st = HEAD_EMBEDDED if float(np.dot(o2h, o2h)) <= self.radius * self.radius else TAIL
            return st, mover, hit_normal
        return NO, mover, hit_normal


def aligned_plane(lh, length, lt, lr, z):
    lt = lt.copy()
    if lt[z] >= lr:
        return NO, lt
    st = TAIL
    nt = lh.copy()
    if lh[z] + length <= lr:
        nt[z] += length
        st = HEAD_EMBEDDED
    else:
        xi = (z + 1) % 3
        yi = (z + 2) % 3
        above = lh[z] - lr
        s = length * length - above * above
        pl = math.sqrt(s) if s >= 0.0 else float("nan")
        bv = lt - lh
        pv = V(bv[xi], bv[yi])
        pvl = float(np.linalg.norm(pv))
        if pvl > 0.001:
            pr = (pl / pvl) * pv
            nt[xi] += pr[0]
            nt[yi] += pr[1]
            nt[z] = lr
    return st, nt


class Panel:
    def __init__(self, tf, width, height):
        self.tf = tf
        self.width = width
        self.height = height

    def check(self, head, length, tail, tail_radius, hit_normal):
        lt = self.tf.inverse_transform_point(tail)
        ltr = float(np.linalg.norm(self.tf.inverse_transform_direction(V(tail_radius, 0, 0))))
        if lt[2] >= ltr:
            return NO, tail, hit_normal
        lh = self.tf.inverse_transform_point(head)
        ll = float(np.linalg.norm(self.tf.inverse_transform_direction(V(length, 0, 0))))
        hw = 0.5 * self.width
        hh = 0.5 * self.height
        if abs(lt[1]) >= hh + ltr or abs(lt[0]) >= hw + ltr:
            return NO, tail, hit_normal
        st = TAIL
        if lh[2] <= 0.0 and lt[2] <= 0.0:
            if abs(lh[1]) > hh:
                hh = -hh if lt[1] < 0.0 else hh
                lt = V(lt[0], hh, lt[2])
            elif abs(lh[0]) > hw:
                hw = -hw if lt[0] < 0.0 else hw
                lt = V(hw, lt[1], lt[2])
            else:
                st = HEAD_EMBEDDED
                lt = lh.copy()
                lt[2] = ltr
        else:
            if abs(lt[1]) > hh:
                hh = -hh if lt[1] < 0.0 else hh
                ln = normalized(V(0, lt[1] - hh, lt[2]))
                lt = V(lt[0], hh, 0) + ltr * ln
            elif abs(lt[0]) > hw:
                hw = -hw if lt[0] < 0.0 else hw
                ln = normalized(V(lt[0] - hw, 0, lt[2]))
                lt = V(hw, lt[1], 0) + ltr * ln
            else:
                st, lt = aligned_plane(lh, ll, lt, ltr, 2)
        if st != NO:
            tail = self.tf.transform_point(lt)
            hit_normal = normalized(self.tf.forward())
        return st, tail, hit_normal


# ---- AngleLimits ----------------------------------------------------------------------------------

def falloff(value, rng):
    if abs(rng) <= 0.0001:
        return 0.0
    n = min(max(value / rng, 0.0), 1.0)
    return min(n, math.sqrt(n))


def constrain(lim, side, up, fwd, spring, dt, vec):
    upp = project(vec, up)
    proj = vec - upp
    pm = float(np.linalg.norm(proj))
    with np.errstate(invalid="ignore", divide="ignore"):
        sine = float(np.dot(proj / pm, side))
    sine = min(max(sine, -1.0), 1.0) if not math.isnan(sine) else sine
    ang = math.degrees(math.asin(sine))
    acc = -ang * spring
    ang += acc * dt * dt
    ang = min(max(ang, lim["min"]), lim["max"])
    limit = lim["min"] if ang < 0.0 else lim["max"]
    ang = falloff(ang, limit) * limit
    r = math.radians(ang)
    return (math.sin(r) * side + math.cos(r) * fwd) * pm + upp


# ---- SpringBone / SpringManager --------------------------------------------------------------------

class Bone:
    def __init__(self, tf, stiffness, drag, spring_force, radius, angular=100.0, ylim=None, zlim=None, pivot=None,
                 spheres=(), capsules=(), panels=()):
        self.tf = tf
        self.stiffness = stiffness
        self.drag = drag
        self.spring_force = np.asarray(spring_force, dtype=np.float64)
        self.radius = radius
        self.angular = angular
        self.ylim = ylim or {"active": 0, "min": 0.0, "max": 0.0}
        self.zlim = zlim or {"active": 0, "min": 0.0, "max": 0.0}
        self.pivot = pivot
        self.spheres = list(spheres)
        self.capsules = list(capsules)
        self.panels = list(panels)
        self.status = 0
        self.hits = set()

    def child_position(self):
        ch = self.tf.children
        if not ch:
            return self.tf.position + self.tf.right() * -0.1
        if len(ch) == 1:
            return ch[0].position
        s = np.zeros(3)
        avg = 0.0
        me = self.tf.position
        for c in ch:
            s += c.position
            avg += float(np.linalg.norm(c.position - me))
        avg /= len(ch)
        s /= len(ch)
        return me + avg * normalized(s - me)

    def initialize(self):
        c = self.child_position()
        self.bone_axis = normalized(self.tf.inverse_transform_point(c))
        self.initial_local_rotation = self.tf.lrot.copy()
        self.length = float(np.linalg.norm(self.tf.position - c))
        self.curr = c.copy()
        self.prev = c.copy()

    def update_spring(self, dt, ext):
        self.skin = self.tf.lrot.copy()
        base = qmul(self.tf.parent.rotation, self.initial_local_rotation)
        oriented = self.tf.position + qrot(base, self.bone_axis) * self.length
        force = self.stiffness * (oriented - self.curr)
        force = force + (self.spring_force + ext)
        force = force * (0.5 * dt * dt)
        temp = self.curr.copy()
        force = force + (1.0 - self.drag) * (self.curr - self.prev)
        self.curr = self.curr + force
        self.prev = temp
        head = self.tf.position
        h2t = self.curr - head
        mag = float(np.linalg.norm(h2t))
        h2t = self.tf.transform_direction(self.bone_axis) if mag <= 0.001 else h2t / mag
        self.curr = head + self.length * h2t

    def fix_length(self, head, tail, lo, hi):
        h2t = tail - head
        mag = float(np.linalg.norm(h2t))
        if mag <= 0.001:
            return head + self.tf.transform_direction(self.bone_axis) * lo
        nm = lo if mag < lo else mag
        nm = hi if nm > hi else nm
        return head + (nm / mag) * h2t

    def ground(self, mgr):
        head = self.tf.position.copy()
        tail = self.curr.copy()
        wr = self.radius
        wl = float(np.linalg.norm(self.curr - head))
        head[1] -= mgr["groundHeight"]
        tail[1] -= mgr["groundHeight"]
        st, tail = aligned_plane(head, wl, tail, wr, 1)
        if st != NO:
            self.hits.add(("ground", st))
            tail[1] += mgr["groundHeight"]
            self.curr = self.fix_length(self.tf.position, tail, 0.5 * self.length, self.length)
            self.prev = self.curr.copy()
        return st != NO

    def collide(self, mgr):
        desired = self.curr.copy()
        head = self.tf.position
        r = self.radius
        n = V(0, 0, 1)
        had = False
        for c in self.capsules:
            st, self.curr, n = c.check(head, self.curr, r, n)
            had |= st != NO
            if st != NO:
                self.hits.add(("capsule", st))
        for c in self.spheres:
            st, self.curr, n = c.check(head, self.curr, r, n)
            had |= st != NO
            if st != NO:
                self.hits.add(("sphere", st))
        for c in self.panels:
            st, self.curr, n = c.check(head, self.length, self.curr, r, n)
            had |= st != NO
            if st != NO:
                self.hits.add(("panel", st))
        if had:
            inc = desired - self.prev
            ref = reflect(inc, n)
            upc = float(np.dot(ref, n)) * n
            lat = ref - upc
            bv = mgr["bounce"] * upc + (1.0 - mgr["friction"]) * lat
            if float(np.dot(bv, bv)) > 0.0001:
                trav = float(np.linalg.norm(self.curr - self.prev))
                self.prev = self.curr - bv
                self.curr = self.curr + max(0.0, float(np.linalg.norm(bv)) - trav) * normalized(bv)
            else:
                self.prev = self.curr.copy()
        return had

    def angle_limits(self, dt):
        if (not self.ylim["active"] and not self.zlim["active"]) or self.pivot is None:
            return
        origin = self.tf.position
        vec = self.curr - origin
        p = self.pivot
        fwd = -p.right()
        if self.ylim["active"]:
            vec = constrain(self.ylim, -p.up(), -p.forward(), fwd, self.angular, dt, vec)
        if self.zlim["active"]:
            vec = constrain(self.zlim, -p.forward(), -p.up(), fwd, self.angular, dt, vec)
        if float(np.linalg.norm(origin + vec - self.curr)) > 1e-6:
            self.hits.add(("angle limit", TAIL))
        self.curr = origin + vec

    def satisfy(self, mgr, dt, ratio):
        had = False
        self.status = 0
        if mgr["collideWithGround"]:
            had = self.ground(mgr)
            if had:
                self.status = 2
        if mgr["enableCollision"] and not had:
            had = self.collide(mgr)
            if had:
                self.status = 1
        if mgr["enableAngleLimits"]:
            self.angle_limits(dt)
        if np.isnan(self.curr).any():
            base = qmul(self.tf.parent.rotation, self.initial_local_rotation)
            self.curr = self.tf.position + qrot(base, self.bone_axis) * self.length
            self.prev = self.curr.copy()
        base = qmul(self.tf.parent.rotation, self.initial_local_rotation)
        lv = normalized(qrot(qinv(base), self.curr - self.tf.position))
        aim = from_to_rotation(self.bone_axis, lv)
        actual = qmul(self.initial_local_rotation, aim)
        self.tf.lrot = qlerp(self.skin, actual, ratio)


def depth(tf):
    d = 0
    while tf is not None:
        tf = tf.parent
        d += 1
    return d


def update_dynamics(mgr, bones):
    dt = 1.0 / mgr["simulationFrameRate"] if mgr["simulationFrameRate"] > 0 else None
    for b in bones:
        b.update_spring(dt, np.asarray(mgr["gravity"], dtype=np.float64))
        b.satisfy(mgr, dt, 1.0)   # boneIsAnimatedStates false -> ratio 1


# ---- the test scenes ------------------------------------------------------------------------------

def lim(a, lo, hi):
    return {"active": a, "min": lo, "max": hi}


def build(case):
    """The scene in Unity's axes. Returns root, all transforms (bones first, in skeleton order), the
    spring bones, colliders [(tf, kind, dims)], pivots, manager settings."""
    root = Tf("Body")
    root.wpos = V(0, 0, 0)
    root.wrot = V(0, 0, 0, 1)

    def child(name, parent, wpos, wrot):
        pr = parent.rotation
        lp = qrot(qinv(pr), np.asarray(wpos, dtype=np.float64) - parent.position)
        lr = qmul(qinv(pr), np.asarray(wrot, dtype=np.float64))
        return Tf(name, parent, lp, lr / np.linalg.norm(lr))

    def along(a, b, twist):
        """A rotation whose -right (Unity's bone direction, the pivot's forward) points from a to b."""
        d = normalized(np.asarray(b, dtype=np.float64) - np.asarray(a, dtype=np.float64))
        return qmul(qaxis(d, twist), from_to_rotation(V(-1, 0, 0), d))

    j = [V(0.0, -0.05, 0.0), V(0.02, -0.15, 0.03), V(0.03, -0.25, 0.02), V(0.035, -0.33, 0.0)]
    s1 = child("S1", root, j[0], along(j[0], j[1], 30))
    s2 = child("S2", s1, j[1], along(j[1], j[2], -50))
    s3 = child("S3", s2, j[2], along(j[2], j[3], 70))
    child("S3_end", s3, j[3], qaxis((0.0, 0.0, 1.0), 90))
    m = child("M", root, V(0.10, -0.05, 0.0), qaxis((1, 1, 0), 60))
    child("M_a", m, V(0.15, -0.12, 0.02), qaxis((0, 1, 0), 10))
    child("M_b", m, V(0.12, -0.13, -0.04), qaxis((0, 1, 1), 20))
    bones_tf = [root, s1, s2, s3, s3.children[0], m] + m.children

    # colliders and pivots hang on the body (not skeleton bones in Godot: a transform relative to Body)
    sph = Tf("COL_sphere", root, V(0.065, -0.19, 0.035), qaxis((0.2, 0.7, 0.1), 40))
    cap = Tf("COL_capsule", root, V(-0.05, -0.25, 0.02), qaxis((0, 0, 1), -80))
    pan = Tf("COL_panel", root, V(0.0, -0.22, 0.012), qaxis((1, 0, 0), 10))
    piv = Tf("PIV_body", root, V(0.0, -0.05, 0.0), along(j[0], j[1] + V(0.01, 0, -0.01), -20))
    colliders = [(sph, "sphere", {"radius": 0.04}), (cap, "capsule", {"radius": 0.03, "height": 0.15}),
                 (pan, "panel", {"width": 0.2, "height": 0.25})]
    sph2 = Tf("COL_sphere_m", root, V(0.15, -0.11, -0.01), qaxis((0, 1, 0), 30))
    cap2 = Tf("COL_capsule_m", root, V(0.14, -0.10, 0.0), qaxis((1, 0, 0), 5))
    colliders += [(sph2, "sphere", {"radius": 0.03}), (cap2, "capsule", {"radius": 0.02, "height": 0.1})]
    S = Sphere(sph, 0.04)
    S2 = Sphere(sph2, 0.03)
    C = Capsule(cap, 0.03, 0.15)
    P = Panel(pan, 0.2, 0.25)
    bones = [
        Bone(s1, 40.0, 0.3, (0.0005, -0.0002, 0.001), 0.02, 100.0, lim(1, -8, 8), lim(1, -15, 12), piv, [S], [C], [P]),
        Bone(m, 5.0, 0.5, (0, 0, 0), 0.03, 100.0, lim(1, -5, 5), None, None, [S, S2], [Capsule(cap2, 0.02, 0.1)]),
        Bone(s2, 20.0, 0.2, (0, 0, 0), 0.015, 60.0, lim(1, -20, 20), None, s2, [S], [C], [P]),
        Bone(s3, 1168.0, 1.0, (0, 0, 0), 0.02, 100.0, None, lim(1, -20, 15), s1, [S], [C], []),
    ]
    bones.sort(key=lambda b: depth(b.tf))   # FindSpringBones (stable here; same-depth bones do not interact)
    mgr = {"simulationFrameRate": 60, "dynamicRatio": 0.5, "gravity": [0.0, -10.0, 0.0], "bounce": 0.0, "friction": 1.0,
           "enableAngleLimits": 1, "enableCollision": 1, "enableLengthLimits": 1, "collideWithGround": 1, "groundHeight": -0.32}
    if case == "bounce":
        mgr.update({"gravity": [0.5, -9.8, 0.2], "bounce": 0.4, "friction": 0.3})
    return root, bones_tf, bones, colliders, {"PIV_body": piv}, mgr


def body_pose(k):
    """The body's world transform at frame k (0 = the pose the springs start from)."""
    if k == 0:
        return V(0, 0, 0), V(0, 0, 0, 1)
    p = V(0.006 * k * math.sin(0.7 * k), -0.004 * k, 0.008 * k)
    q = qmul(qaxis((0.2, 1.0, 0.3), 3.0 * k), qaxis((1, 0, 0), 4.0 * math.sin(0.9 * k)))
    return p, q


# ---- conversion to Godot's axes (as read_prefab.py) ------------------------------------------------

def gp(v):
    return [-float(v[0]), float(v[1]), float(v[2])]


def gq(q):
    return [float(q[0]), -float(q[1]), -float(q[2]), float(q[3])]


def local_to_body(tf, root):
    """The transform of tf relative to root (Unity axes)."""
    P = np.zeros(3)
    Q = V(0, 0, 0, 1)
    chain = []
    t = tf
    while t is not root:
        chain.append(t)
        t = t.parent
    for c in reversed(chain):
        P = P + qrot(Q, c.lpos)
        Q = qmul(Q, c.lrot)
    return P, Q


def run_case(case, frames):
    root, bones_tf, bones, colliders, pivots, mgr = build(case)
    names = [t.name for t in bones_tf]
    index = {n: i for i, n in enumerate(names)}
    spring_names = {b.tf.name for b in bones}
    sk = [{"name": t.name, "parent": index[t.parent.name] if t.parent else -1,
           "rest": gp(t.lpos) + gq(t.lrot) if t.parent else [0, 0, 0, 0, 0, 0, 1]} for t in bones_tf]
    cfg_cols = []
    for tf, kind, dims in colliders:
        P, Q = local_to_body(tf, root)
        cfg_cols.append({"name": tf.name, "kind": kind, "bone": "Body", "position": gp(P), "rotation": gq(Q), "scale": [1, 1, 1],
                         "enabled": 1, **dims})
    cfg_bones = []
    for b in sorted(bones, key=lambda b: index[b.tf.name]):
        piv = None
        if b.pivot is not None:
            pb = b.pivot.name if b.pivot.name in index else "Body"
            P, Q = (np.zeros(3), V(0, 0, 0, 1)) if b.pivot.name in index else local_to_body(b.pivot, root)
            piv = {"name": b.pivot.name, "bone": pb, "position": gp(P), "rotation": gq(Q)}
        cols = [c.tf.name for c in b.spheres] + [c.tf.name for c in b.capsules] + [c.tf.name for c in b.panels]
        cfg_bones.append({"name": b.tf.name, "in_skeleton": True, "enabled": 1, "local_position": gp(b.tf.lpos),
                          "local_rotation": gq(b.tf.lrot), "stiffnessForce": b.stiffness, "dragForce": b.drag,
                          "springForce": gp(b.spring_force), "windInfluence": 1.0, "angularStiffness": b.angular,
                          "yAngleLimits": b.ylim, "zAngleLimits": b.zlim, "pivot": piv, "lengthLimitTargets": [],
                          "radius": b.radius, "colliders": cols})
    cfg = {"managers": [{**mgr, "gravity": gp(mgr["gravity"])}], "colliders": cfg_cols, "bones": cfg_bones}

    for b in bones:          # SpringManager.Awake (at the first pose)
        b.initialize()
    poses = []
    ref = []
    for k in range(frames + 1):
        p, q = body_pose(k)
        root.wpos = p
        root.wrot = q / np.linalg.norm(q)
        poses.append(gp(p) + gq(root.wrot))
        if k == 0:
            continue
        update_dynamics(mgr, bones)    # LateUpdate after the animation moved the body
        ref.append({b.tf.name: {"tip": gp(b.curr), "prev": gp(b.prev), "local_rotation": gq(b.tf.lrot), "status": b.status}
                    for b in bones})
    hits = sorted({f"{b.tf.name}:{kind}" + (":head embedded" if st == HEAD_EMBEDDED else "") for b in bones for kind, st in b.hits})
    return {"case": case, "skeleton": sk, "config": cfg, "body_poses": poses, "springs": sorted(spring_names), "reference": ref,
            "contacts_seen": hits}


def compare(case, got):
    worst = {"tip": 0.0, "prev": 0.0, "local_rotation": 0.0}
    rows = []
    for k, (r, g) in enumerate(zip(case["reference"], got["frames"])):
        row = {"frame": k + 1}
        for n, rv in r.items():
            gv = g[n]
            dt = float(np.max(np.abs(np.array(rv["tip"]) - np.array(gv["tip"]))))
            dp = float(np.max(np.abs(np.array(rv["prev"]) - np.array(gv["prev"]))))
            a = np.array(rv["local_rotation"])
            b = np.array(gv["local_rotation"])
            dq = float(min(np.max(np.abs(a - b)), np.max(np.abs(a + b))))
            worst["tip"] = max(worst["tip"], dt)
            worst["prev"] = max(worst["prev"], dp)
            worst["local_rotation"] = max(worst["local_rotation"], dq)
            row[n] = {"tip": dt, "prev": dp, "rot": dq, "status_ref": rv["status"], "status_port": gv["status"]}
        rows.append(row)
    return worst, rows


# ---- the dance: the C# transcription against the port's record ------------------------------------

def run_window(t0, t1, prefix="DB_Skirt"):
    """Steps the springs whose name starts with prefix through [t0, t1] of the dance with this file's
    transcription, driven by the body bones of the port's 60 Hz record (out/kagura/rec60_springbone), from
    the port's state at t0, and compares every bone below those springs with the record frame by frame.
    Unity axes inside (the record and the settings are mirrored back)."""
    out = os.path.join(REPO, "out", "kagura")
    with open(os.path.join(out, "rig.json"), encoding="utf-8") as f:
        rig = json.load(f)
    with open(os.path.join(out, "springbone.json"), encoding="utf-8") as f:
        cfg = json.load(f)
    with open(os.path.join(out, "rec60_springbone.json"), encoding="utf-8") as f:
        info = json.load(f)
    rec = np.memmap(os.path.join(out, "rec60_springbone.f32"), dtype=np.float32, mode="r").reshape(info["frames"], len(info["bones"]), 7)
    names = [b["name"] for b in rig["bones"]]
    assert names == info["bones"]
    idx = {n: i for i, n in enumerate(names)}
    tfs = []
    for b in rig["bones"]:
        r = b["rest"]
        tfs.append(Tf(b["name"], tfs[b["parent"]] if b["parent"] >= 0 else None, gp(r[:3]), gq(r[3:])))
    scfg = [b for b in cfg["bones"] if b["name"].startswith(prefix)]
    dirty = set()
    for i, n in enumerate(names):
        if n in {b["name"] for b in scfg} or (rig["bones"][i]["parent"] in dirty):
            dirty.add(i)
    m = cfg["managers"][0]
    mgr = {**m, "gravity": gp(m["gravity"])}
    colliders = {}
    for c in cfg["colliders"]:
        t = Tf(c["name"], tfs[idx[c["bone"]]], gp(c["position"]), gq(c["rotation"]))
        colliders[c["name"]] = {"sphere": lambda t=t, c=c: Sphere(t, c["radius"]), "capsule": lambda t=t, c=c: Capsule(t, c["radius"], c["height"]),
                                "panel": lambda t=t, c=c: Panel(t, c["width"], c["height"])}[c["kind"]]()
    bones = []
    for b in scfg:
        tf = tfs[idx[b["name"]]]
        tf.lrot = np.asarray(gq(b["local_rotation"]), dtype=np.float64)
        piv = None
        if b["pivot"]:
            pv = b["pivot"]
            if pv["name"] == pv["bone"]:   # the pivots are bones here (a new child would change ComputeChildPosition)
                piv = tfs[idx[pv["bone"]]]
            else:
                piv = Tf(pv["name"], tfs[idx[pv["bone"]]], gp(pv["position"]), gq(pv["rotation"]))
        cols = [colliders[n] for n in b["colliders"]]
        bones.append(Bone(tf, b["stiffnessForce"], b["dragForce"], gp(b["springForce"]), b["radius"], b["angularStiffness"],
                          b["yAngleLimits"], b["zAngleLimits"], piv, [c for c in cols if isinstance(c, Sphere)],
                          [c for c in cols if isinstance(c, Capsule)], [c for c in cols if isinstance(c, Panel)]))
    bones.sort(key=lambda b: depth(b.tf))

    def drive(f):
        for i, t in enumerate(tfs):
            if i in dirty:
                t.wpos = None
                t.wrot = None
            else:
                t.wpos = np.asarray(gp(rec[f, i, :3]), dtype=np.float64)
                q = np.asarray(gq(rec[f, i, 3:]), dtype=np.float64)
                t.wrot = q / np.linalg.norm(q)

    f0 = int(round(t0 * 60))
    f1 = int(round(t1 * 60))
    drive(f0)
    for b in bones:   # axis and length (rest invariants), then the port's state at t0
        b.initialize()
    for b in bones:   # local rotations at t0 from the record (parents first)
        i = idx[b.tf.name]
        pq = np.asarray(gq(rec[f0, rig["bones"][i]["parent"], 3:]), dtype=np.float64)
        q = np.asarray(gq(rec[f0, i, 3:]), dtype=np.float64)
        b.tf.lrot = qmul(qinv(pq / np.linalg.norm(pq)), q / np.linalg.norm(q))
    for b in bones:
        ch = b.child_position()
        b.curr = ch.copy()
        drive(f0 - 1)
        b.prev = np.asarray(gp(rec[f0 - 1, idx[b.tf.children[0].name], :3]), dtype=np.float64) if len(b.tf.children) == 1 else ch.copy()
        drive(f0)
    sub = sorted(dirty)
    errs = []
    for f in range(f0 + 1, f1 + 1):
        drive(f)
        update_dynamics(mgr, bones)
        d = max(float(np.max(np.abs(np.asarray(gp(rec[f, i, :3])) - tfs[i].position))) for i in sub)
        errs.append(d)
    return {"from": t0, "to": t1, "springs": len(bones), "bones_compared": len(sub), "steps": f1 - f0,
            "max_m": max(errs), "max_after_0.5s_m": max(errs[30:]) if len(errs) > 30 else None, "per_step_m": errs}


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--godot", default=os.environ.get("GODOT") or shutil.which("godot") or shutil.which("godot4"))
    p.add_argument("--out", default=os.path.join(REPO, "out", "kagura", "test_chain"))
    p.add_argument("--frames", type=int, default=10)
    p.add_argument("--window", nargs=2, type=float, metavar=("T0", "T1"),
                   help="instead: the springs through [T0, T1] s of the dance against the port's record (rec60_springbone)")
    p.add_argument("--prefix", default="DB_Skirt", help="with --window: the springs whose names start with this (DB_ for all)")
    a = p.parse_args()
    if a.window:
        r = run_window(*a.window, prefix=a.prefix)
        print(f"[window] {r['from']:.2f}..{r['to']:.2f} s, {r['springs']} springs ({a.prefix}*), {r['bones_compared']} bones below them, {r['steps']} steps: "
              f"worst |position diff| {r['max_m']:.2e} m (after the first 0.5 s {r['max_after_0.5s_m']:.2e} m)")
        os.makedirs(a.out, exist_ok=True)
        with open(os.path.join(a.out, f"window_{a.prefix}_{a.window[0]:.2f}_{a.window[1]:.2f}.json"), "w", encoding="utf-8") as f:
            json.dump(r, f, indent=1)
        return 0
    if not a.godot:
        raise SystemExit("[chain] no Godot executable: pass --godot <exe> or set GODOT")
    os.makedirs(a.out, exist_ok=True)
    ok = True
    for name in ("author", "bounce"):
        case = run_case(name, a.frames)
        cpath = os.path.join(a.out, f"case_{name}.json")
        gpath = os.path.join(a.out, f"port_{name}.json")
        with open(cpath, "w", encoding="utf-8") as f:
            json.dump(case, f, indent=1)
        r = subprocess.run([a.godot, "--headless", "--path", REPO, "-s", "bench/kagura/test_chain.gd", "--",
                            "--case", cpath, "--out", gpath], capture_output=True, text=True)
        if r.returncode != 0 or not os.path.isfile(gpath):
            print(r.stdout[-2000:], r.stderr[-2000:])
            raise SystemExit("[chain] the Godot run failed")
        with open(gpath, encoding="utf-8") as f:
            got = json.load(f)
        worst, rows = compare(case, got)
        seen = {}
        for row in rows:
            for n, v in row.items():
                if n != "frame":
                    seen.setdefault(n, set()).add(v["status_ref"])
                    if v["status_ref"] != v["status_port"]:
                        ok = False
                        print(f"[chain] {name} frame {row['frame']} {n}: status ref {v['status_ref']} port {v['status_port']}")
        passed = all(v <= TOL for v in worst.values())
        ok &= passed
        print(f"[chain] case {name}: {len(rows)} frames, worst |diff| tip {worst['tip']:.2e} m, prev tip {worst['prev']:.2e} m, "
              f"local rotation {worst['local_rotation']:.2e} -> {'PASS' if passed else 'FAIL'} (tolerance {TOL:g})")
        print("[chain]   branches taken (bone:what): " + ", ".join(case["contacts_seen"]))
        print(f"[chain]   collision status seen per bone (0 none, 1 collider, 2 ground): "
              + ", ".join(f"{n} {sorted(s)}" for n, s in sorted(seen.items())))
        for row in rows:
            print(f"[chain]   frame {row['frame']:2d}: " + "  ".join(
                f"{n} tip {v['tip']:.1e} rot {v['rot']:.1e} st {v['status_ref']}" for n, v in row.items() if n != "frame"))
        with open(os.path.join(a.out, f"compare_{name}.json"), "w", encoding="utf-8") as f:
            json.dump({"worst": worst, "tolerance": TOL, "rows": rows}, f, indent=1)
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
