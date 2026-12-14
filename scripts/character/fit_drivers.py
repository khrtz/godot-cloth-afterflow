"""The skirt reference's driver shapes against the skinned body over the course (Blender, background only).

docs/DESIGN.md 8, the driver shapes: a driver shape lies inside the skin in every pose of the course
(standing out of it by 0 mm at most) and not more than 1 cm under it. This script measures that, and
with ``--fit`` fits them to it. The rig's ``volumes`` (the solver's collision shapes) are not changed: the
fitted shapes are written to the rig as ``skirt_drivers`` (build_character.py --skirt-drivers takes them
from there; tests/core/gen_figure_data.py writes them as kSkirtDrivers). Without ``--fit`` the rig's
``skirt_drivers`` are measured, or, if it has none, its volumes of the driver names.

Measure: the figure is posed at frames of a frames file (render_frames.py format); each driver shape of
the rig (a tapered capsule: a round cone between a sphere of radius_a at a and one of radius_b at b, or
a sphere) is sampled on its surface, and every sample's signed distance to the skin (the body, the
bodysuit, and for the shin and the knee the boots, evaluated with their armature: the least over the
layers, > 0 outside) is taken. The garments are thin closed solids (an inner and an outer shell 1 mm
apart, one mesh), so neither the nearest face's normal nor ray parity tells the body's inside from the
outside; a point is inside the skin when the layers stop the rays from it in all but at most one of
ESCAPE_DIRS directions (one for the neck opening). (The bodysuit's leg is closed at the ankle 11 cm up,
inside the boot, and the boot is open at its top: the two together are the skin there.) Outside, the
distance is to the nearest face. Inside, it is to the skin's surface, which is not always the nearest
face: in the deep bends the skinned mesh runs into itself (the thigh's skin through the calf), and a face
inside the body is not the skin; see depth().
Per shape and per tenth of its length: the most a sample stands out of the skin over the poses
("out", > 0 is a fault), and the loosest fit: over the poses, the least of the pose's closest approach
("gap": how far under the skin the shape stays where it comes nearest; > 10 mm is a fault).

Fit (``--fit``, from the rig's volumes of the driver names): every capsule keeps its axis (the thigh's extended up to the
hip), the knee sphere its centre. A round cone is the union of the spheres along its axis, so it lies in
the skin when each of those spheres does: at points 1 cm apart along the axis, the depth D (the distance
to the skin of an axis point inside it) is taken, least over the poses, and the radius line kept at or
under it. The shape is cut into pieces (named <shape>, <shape>.1, ...; PIECES), each a tapered capsule
whose radius line is the lower envelope of its points' D, the cuts placed so that the loosest point
(most under D) is least. The thigh starts at the crease: the point of least D between 10 % and 45 % down
the bone. The knee sphere's radius is the least D at its centre.
"Gap" counts only the part of a shape on the surface of the drivers' union (samples inside another
driver shape are covered, not under the skin).

    blender -b --python scripts/character/fit_drivers.py -- --frames out/bench/frames_render.json \\
        --rig bench/character_rig_m1.json --blend out/character/character_m1.blend [--every 3] [--fit]
"""

import bpy
import json
import math
import os
import sys

import numpy as np
from mathutils import Vector
from mathutils.bvhtree import BVHTree

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import render_frames as R  # noqa: E402

# the outer skin over the driver shapes: the bodysuit (the body mesh has no legs or trunk under it), and
# for the shin and the knee also the boots
LAYERS = ("Heroine.culturalibre_heroine_suit_1", "Heroine.grinsegold_female_pirate_boots")
BOOTED = ("shin_l", "shin_r", "knee_l", "knee_r")
DRIVERS = ("thigh_l", "thigh_r", "shin_l", "shin_r", "knee_l", "knee_r", "hips", "waist", "torso")
SLAB = 0.01


def parse():
    import argparse
    argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
    p = argparse.ArgumentParser()
    p.add_argument("--frames", required=True)
    p.add_argument("--rig", required=True)
    p.add_argument("--blend", required=True)
    p.add_argument("--every", type=int, default=3)
    p.add_argument("--fit", action="store_true")
    p.add_argument("--report", help="JSON of the measures")
    return p.parse_args(argv)


def round_cone_sd(P, a, b, ra, rb):
    """Signed distance of points P (n, 3) to the round cone (spheres ra at a, rb at b)."""
    ba = b - a
    l2 = float(ba @ ba)
    if l2 < 1e-12:
        return np.linalg.norm(P - a, axis=1) - ra
    rr = ra - rb
    a2 = l2 - rr * rr
    pa = P - a
    y = pa @ ba
    z = y - l2
    x2 = np.sum((pa * l2 - np.outer(y, ba)) ** 2, axis=1)
    y2 = y * y * l2
    z2 = z * z * l2
    k = np.sign(rr) * rr * rr * x2
    out = (np.sqrt(np.maximum(x2 * a2 / l2, 0.0)) + y * rr) / l2 - ra
    m1 = np.sign(z) * a2 * z2 > k
    m2 = (np.sign(y) * a2 * y2 < k) & ~m1
    out[m1] = np.sqrt(x2[m1] + z2[m1]) / l2 - rb
    out[m2] = np.sqrt(x2[m2] + y2[m2]) / l2 - ra
    return out


def fib(n):
    k = np.arange(n) + 0.5
    phi = np.arccos(1.0 - 2.0 * k / n)
    th = math.pi * (1.0 + 5.0 ** 0.5) * k
    return np.stack([np.cos(th) * np.sin(phi), np.sin(th) * np.sin(phi), np.cos(phi)], axis=1)


DIRS = fib(96)
ESCAPE_DIRS = [Vector(tuple(d)) for d in fib(26)]


def inside_skin(trees, p):
    """Whether p is inside the skin: every ray from it but at most one meets one of the layers."""
    free = 0
    for d in ESCAPE_DIRS:
        if all(t.ray_cast(p, d)[0] is None for t in trees):
            free += 1
            if free > 1:
                return False
    return True


def surface_samples(a, b, ra, rb):
    """Points on the round cone's surface and each one's place along it (0 at a, 1 at b)."""
    L = float(np.linalg.norm(b - a))
    n = max(1, int(math.ceil(L / 0.01))) + 1
    pts, ts = [], []
    for t in np.linspace(0.0, 1.0, n):
        c = a + (b - a) * t
        r = ra + (rb - ra) * t
        P = c + DIRS * r
        keep = np.abs(round_cone_sd(P, a, b, ra, rb)) < 2e-3
        pts.append(P[keep])
        ts.append(np.full(int(keep.sum()), t))
    return np.concatenate(pts), np.concatenate(ts)


PIECES = {"thigh": 4, "shin": 4, "hips": 2, "waist": 2, "torso": 4}  # the limbs' depth is spindle shaped


def fit_pieces(Y, Rr, n):
    """The axis points (Y, depth Rr) cut into n runs, each under a straight radius line (its lower
    envelope), the cuts chosen so that the loosest point (most under its depth) is least.
    Neighbouring pieces share their end point. Returns [(y_start, y_end, line)]."""
    def piece(i, j):
        f = np.polyfit(Y[i:j + 1], Rr[i:j + 1], 1) if j > i else np.array([0.0, Rr[i]])
        f = f.copy()
        f[1] -= float(np.max(np.polyval(f, Y[i:j + 1]) - Rr[i:j + 1]))
        return f, float(np.max(Rr[i:j + 1] - np.polyval(f, Y[i:j + 1])))
    m = len(Y)
    best = None
    import itertools
    for cuts in itertools.combinations(range(1, m - 1), n - 1):
        idx = [0] + list(cuts) + [m - 1]
        if any(idx[q + 1] - idx[q] < 2 for q in range(n)):
            continue
        res = [piece(idx[q], idx[q + 1]) for q in range(n)]
        worst = max(r[1] for r in res)
        if best is None or worst < best[0]:
            best = (worst, [(float(Y[idx[q]]), float(Y[idx[q + 1]]), res[q][0]) for q in range(n)])
    return best[1]


def shape_world(arm, v):
    """The volume posed: (a, b, ra, rb) in the armature's space."""
    M = np.array(arm.pose.bones[v["bone"]].matrix)
    if v["shape"] == "sphere":
        c = M[:3, :3] @ np.array(v["center"]) + M[:3, 3]
        return c, c.copy(), v["radius"], v["radius"]
    a = M[:3, :3] @ np.array(v["a"]) + M[:3, 3]
    b = M[:3, :3] @ np.array(v["b"]) + M[:3, 3]
    return a, b, v.get("radius_a", v["radius"]), v.get("radius_b", v["radius"])


RAY_DIRS = [Vector(tuple(d)) for d in fib(192)]
RAY_COS = 0.982   # every direction lies within acos(0.982) of one of RAY_DIRS


def nearest(skin, pv):
    return min((t.find_nearest(pv) for t in skin), key=lambda h: h[3])


def depth(skin, p, cheap=None):
    """Signed depth of p in the skin (> 0 inside). Outside: the distance to the nearest face. Inside: the
    distance to the skin's surface. When the nearest face is on it (2 mm past the face, away from p, is
    outside) that face's distance; else, over RAY_DIRS, the least distance at which a ray from p leaves the
    skin (the first face it meets with the outside 2 mm past it), times RAY_COS (so the sphere of that
    radius stays inside wherever the surface faces)."""
    pv = Vector(tuple(p))
    loc, _, _, dist = nearest(skin, pv)
    if not inside_skin(skin, pv):
        return -dist
    u = (loc - pv).normalized() if dist > 1e-9 else Vector((0.0, 0.0, 1.0))
    if not inside_skin(skin, loc + u * 0.002):
        return dist
    best = 1e9
    for d in RAY_DIRS:
        o = pv
        while True:
            hits = [h for h in (t.ray_cast(o, d) for t in skin) if h[0] is not None]
            if not hits:
                break
            hit = min(hits, key=lambda h: h[3])[0]
            dh = (hit - pv).length
            if dh >= best:
                break
            if not inside_skin(skin, hit + d * 0.002):
                best = dh
                break
            o = hit + d * 1e-4
    return best * RAY_COS


def main():
    args = parse()
    bpy.ops.wm.open_mainfile(filepath=os.path.abspath(args.blend))
    for o in bpy.data.objects:
        for m in getattr(o, "modifiers", []):
            if m.type in ("SUBSURF", "NODES", "SOLIDIFY", "DISPLACE"):  # one shell: the skin itself
                m.show_viewport = False
    arm = [o for o in R.char_collection().objects if o.type == "ARMATURE"][0]
    rig = json.load(open(args.rig, encoding="utf-8"))
    base = [v for v in rig["volumes"] if v["name"] in DRIVERS]
    vols = {v["name"]: v for v in (base if args.fit else rig.get("skirt_drivers") or base)}
    fr = json.load(open(args.frames, encoding="utf-8"))
    names = fr["bones"]
    obs = [bpy.data.objects[n] for n in LAYERS]
    frames = fr["frames"][::args.every]
    out = {n: np.full(10, -1e9) for n in vols}        # most out of the skin, per tenth
    gap = {n: np.full(10, 1e9) for n in vols}         # over poses, least of the pose's closest approach
    where = {n: [""] * 10 for n in vols}
    # for the fit: per shape, its axis points (m from a) and the least depth over the poses
    axis = {}
    for n in ("thigh_l", "thigh_r", "shin_l", "shin_r", "hips", "waist", "torso"):
        v = vols[n]
        L = float(np.linalg.norm(np.array(v["b"]) - np.array(v["a"])))
        y_from = -0.6 * float(arm.data.bones[v["bone"]].length) if n.startswith("thigh") else 0.0
        axis[n] = np.arange(math.floor(y_from / SLAB), math.floor(L / SLAB + 1e-6) + 1) * SLAB
        if axis[n][-1] < L - 1e-6:
            axis[n] = np.append(axis[n], L)
    least = {n: np.full(len(axis[n]), 1e9) for n in axis}
    least_at = {n: [0.0] * len(axis[n]) for n in axis}
    knee_in = {n: 1e9 for n in ("knee_l", "knee_r")}
    for q in frames:
        R.apply_pose(arm, {n: R.godot_to_blender(m) for n, m in zip(names, q["poses"]["afterflow"]) if n in arm.pose.bones})
        bpy.context.view_layer.update()
        dg = bpy.context.evaluated_depsgraph_get()
        trees = []
        for ob in obs:
            ev = ob.evaluated_get(dg)
            me = ev.to_mesh()
            M = arm.matrix_world.inverted() @ ev.matrix_world
            trees.append(BVHTree.FromPolygons([M @ v.co for v in me.vertices], [tuple(p.vertices) for p in me.polygons]))
            ev.to_mesh_clear()
        posed = {n: shape_world(arm, v) for n, v in vols.items()}
        for n, v in vols.items():
            a, b, ra, rb = posed[n]
            skin = [t for t, ob in zip(trees, obs) if n.split(".")[0] in BOOTED or "boots" not in ob.name]
            P, T = surface_samples(a, b, ra, rb)
            # the nearest face first; the skin's surface (depth()) only where the closest approach needs it
            sd = np.empty(len(P))
            for i, p in enumerate(P):
                pv = Vector(tuple(p))
                dist = nearest(skin, pv)[3]
                sd[i] = -dist if inside_skin(skin, pv) else dist
            covered = np.zeros(len(P), bool)
            for m, w in posed.items():
                if m != n:
                    covered |= round_cone_sd(P, *w) < -1e-3
            bins = np.minimum((T * 10).astype(int), 9)
            for k in range(10):
                sel = bins == k
                if not sel.any():
                    continue
                if sd[sel].max() > out[n][k]:
                    out[n][k] = sd[sel].max()
                    where[n][k] = "%.2f s" % q["t"]
                surf = np.where(sel & ~covered)[0]
                if len(surf) == 0:
                    continue
                if sd[surf].max() > 0.0:
                    closest = -sd[surf].max()
                else:  # inside: the least depth to the surface (never under the nearest face's distance)
                    closest = 1e9
                    for i in surf[np.argsort(-sd[surf])]:
                        if -sd[i] >= closest:
                            break
                        closest = min(closest, depth(skin, P[i]))
                gap[n][k] = max(gap[n][k], closest) if gap[n][k] < 1e8 else closest
            if args.fit and n in axis:
                ax = (b - a) / max(np.linalg.norm(b - a), 1e-9)
                for k, y in enumerate(axis[n]):
                    d = depth(skin, a + ax * y)
                    if d < least[n][k]:
                        least[n][k], least_at[n][k] = d, q["t"]
            if args.fit and n in knee_in:
                knee_in[n] = min(knee_in[n], depth(skin, a))
        print(f"[drivers] {q['t']:.2f} s", flush=True)
    report = {n: dict(out_mm=[round(float(x) * 1000, 1) for x in out[n]], gap_mm=[round(float(x) * 1000, 1) for x in gap[n]],
                      out_at=where[n]) for n in vols}
    for n, r in report.items():
        print(f"[drivers] {n:8s} out max {max(r['out_mm']):6.1f} mm  by tenth {r['out_mm']}  gap {r['gap_mm']}", flush=True)
    if args.report:
        json.dump(report, open(args.report, "w"), indent=1)
    if not args.fit:
        return
    drivers = {v["name"]: [dict(v)] for v in base}
    for n in axis:
        v = vols[n]
        A, B = np.array(v["a"]), np.array(v["b"])
        ax = (B - A) / np.linalg.norm(B - A)
        ys, rs = axis[n], least[n]
        print(f"[fit] {n} least depth along the axis (m from a: mm @ s): " +
              " ".join(f"{y:+.2f}:{r * 1000:.0f}@{t:.1f}" for y, r, t in zip(ys[::2], rs[::2], least_at[n][::2])), flush=True)
        if rs.min() <= 0.0:
            print(f"[fit] {n}: the axis leaves the skin at {ys[rs <= 0.0]}", flush=True)
        if n.startswith("thigh"):
            L = float(arm.data.bones[v["bone"]].length)
            yb = ys + float(A @ ax)  # along the bone from its head (the hip joint)
            upper = (yb >= 0.1 * L) & (yb <= 0.45 * L)
            y0 = float(ys[upper][np.argmin(rs[upper])])  # the crease
        else:
            y0 = 0.0
        sel = ys >= y0 - 1e-6
        Y, Rr = ys[sel], rs[sel]
        pieces = fit_pieces(Y, Rr, PIECES[n.split("_")[0]])
        out_v = []
        for m, (ya, yb_, f) in enumerate(pieces):
            r0, r1 = float(np.polyval(f, ya)), float(np.polyval(f, yb_))
            w = dict(v) if m == 0 else dict(name=f"{n}.{m}", bone=v["bone"], shape="capsule")
            w["a"] = [round(float(x), 4) for x in A + ax * ya]
            w["b"] = [round(float(x), 4) for x in A + ax * yb_]
            # rounded down to 0.1 mm, so the rounding does not stand the shape out
            w["radius_a"], w["radius_b"] = (math.floor(max(r, 0.005) * 1e4) / 1e4 for r in (r0, r1))
            w["radius"] = round(0.5 * (w["radius_a"] + w["radius_b"]), 4)
            out_v.append(w)
        loose = max(float(np.max(Rr[(Y >= ya - 1e-6) & (Y <= yb_ + 1e-6)] - np.polyval(f, Y[(Y >= ya - 1e-6) & (Y <= yb_ + 1e-6)])))
                    for ya, yb_, f in pieces)
        print(f"[fit] {n}: {len(pieces)} pieces from {y0:+.3f} m (from the old a) to {Y[-1]:+.3f} m: " +
              ", ".join(f"{w['radius_a'] * 1000:.1f}->{w['radius_b'] * 1000:.1f} mm" for w in out_v) +
              f"; loosest point {loose * 1000:.1f} mm under its depth", flush=True)
        drivers[n] = out_v
    for n in ("knee_l", "knee_r"):
        v = drivers[n][0]
        print(f"[fit] {n}: radius {v['radius']:.4f} -> {knee_in[n]:.4f}", flush=True)
        v["radius"] = math.floor(knee_in[n] * 1e4) / 1e4
    rig["skirt_drivers"] = [w for n in DRIVERS for w in drivers[n]]
    with open(args.rig, "w", encoding="utf-8") as f:
        json.dump(rig, f, indent=1)
    print(f"[fit] {len(frames)} poses; wrote {args.rig}", flush=True)


main()
