"""Check a reference bake (bake_reference.py) for the faults a reference must not have (Blender, background).

    blender -b --python scripts/character/check_reference.py -- --bake out/bake/reference.npz \
        [--every 2] [--out out/bake/reference_check.json]

Per checked frame and piece (the figure's settings in bake_figures.py):
* penetration: how deep the piece's vertices are inside the closed body meshes under it (the piece's
  ``check`` list; the method of check_mesh_pen.py: behind the nearest face and inside by ray parity),
  the pinned band (pin weight > 0.5) left out;
* self intersection: pairs of triangles of the piece that cross (neighbours sharing a vertex left out),
  and triangle pairs crossing between two pieces;
* break-up: the largest edge stretch (length / rest length) and the fastest vertex (m/s, skeleton space).
Prints the worst values overall and per phase, writes them as JSON with --out.
"""

import bpy
import json
import os
import sys
from collections import defaultdict

import numpy as np
from mathutils import Vector
from mathutils.bvhtree import BVHTree

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, "..", ".."))
sys.path.insert(0, HERE)
import render_frames as RF  # noqa: E402
import bake_figures as BF  # noqa: E402

RAYS = (Vector((0.0, 0.0, 1.0)), Vector((0.577, -0.577, 0.577)))
REACH = 0.4


def parse():
    import argparse
    argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
    p = argparse.ArgumentParser()
    p.add_argument("--bake", default=os.path.join(REPO, "out", "bake", "reference.npz"))
    p.add_argument("--blend")
    p.add_argument("--every", type=int, default=2)
    p.add_argument("--out")
    return p.parse_args(argv)


def g2b(P):
    P = np.asarray(P, np.float64)
    return np.stack([P[..., 0], -P[..., 2], P[..., 1]], axis=-1)


def crossings(tree, p, d):
    n = 0
    o = p.copy()
    for _ in range(64):
        loc, _, _, _ = tree.ray_cast(o, d, 4.0)
        if loc is None:
            break
        n += 1
        o = loc + d * 1e-5
    return n


def depth_inside(pts, trees):
    worst = 0.0
    for p in pts:
        for tree in trees:
            loc, nrm, _, dist = tree.find_nearest(p, REACH)
            if loc is None or dist <= worst or (p - loc).dot(nrm) >= 0.0:
                continue
            if all(crossings(tree, p, d) % 2 == 1 for d in RAYS):
                worst = dist
    return worst


def self_crossings(tree, T):
    n = 0
    for i, j in tree.overlap(tree):
        if i >= j:
            continue
        if set(T[i]) & set(T[j]):
            continue
        n += 1
    return n


def edges(sizes, fv):
    e = []
    i = 0
    for n in sizes:
        f = fv[i:i + n]
        e += [(f[k], f[(k + 1) % n]) for k in range(n)]
        i += n
    e = np.sort(np.array(e), axis=1)
    return np.unique(e, axis=0)


def main():
    a = parse()
    bake = dict(np.load(a.bake))
    params = json.loads(str(bake["params"]))
    fig = BF.FIGURES[params["figure"]]
    bpy.ops.wm.open_mainfile(filepath=os.path.abspath(a.blend or fig["blend"]))
    for o in bpy.data.objects:
        for m in getattr(o, "modifiers", []):
            if m.type in ("SUBSURF", "NODES"):
                m.show_viewport = False
    arm = bpy.data.objects[fig["armature"]]
    pieces = [str(p) for p in bake["pieces"]]
    BODIES = {p["name"]: p.get("check", []) for p in fig["pieces"]}
    names = [str(n) for n in bake["body_bones"]]
    t = bake["t"]
    phase = [str(p) for p in bake["phase"]]
    T = {k: bake[f"{k}_tris"] for k in pieces}
    E = {k: edges(bake[f"{k}_face_sizes"], bake[f"{k}_face_verts"]) for k in pieces}
    rest_len = {k: np.linalg.norm(bake[f"{k}_rest"][E[k][:, 0]] - bake[f"{k}_rest"][E[k][:, 1]], axis=1)
                for k in pieces}
    free = {k: bake[f"{k}_pin"] <= 0.5 for k in pieces}
    rows = []
    for i in range(0, len(t), a.every):
        RF.apply_pose(arm, {n: RF.godot_to_blender(m) for n, m in zip(names, bake["body_pose"][i])})
        bpy.context.view_layer.update()
        dg = bpy.context.evaluated_depsgraph_get()
        trees = {}
        r = {"t": float(t[i]), "phase": phase[i]}
        cloth_tree = {}
        for k in pieces:
            X = g2b(bake[k][i])
            pts = [Vector(p) for p in X[free[k]]]
            bt = []
            for b in BODIES[k]:
                if b not in trees:
                    trees[b] = BVHTree.FromObject(bpy.data.objects[b], dg)
                bt.append(trees[b])
            r[f"{k}_depth"] = depth_inside(pts, bt)
            cloth_tree[k] = BVHTree.FromPolygons([tuple(p) for p in X], [tuple(int(v) for v in f) for f in T[k]])
            r[f"{k}_self"] = self_crossings(cloth_tree[k], T[k])
            L = np.linalg.norm(bake[k][i][E[k][:, 0]] - bake[k][i][E[k][:, 1]], axis=1)
            r[f"{k}_stretch"] = float((L / rest_len[k]).max())
            r[f"{k}_speed"] = float(np.linalg.norm(bake[k][i] - bake[k][i - 1], axis=1).max() / (t[i] - t[i - 1])) if i else 0.0
        pairs = [(pieces[i], pieces[j]) for i in range(len(pieces)) for j in range(i + 1, len(pieces))]
        for p1, p2 in pairs:
            r[f"{p1}_{p2}"] = len(cloth_tree[p1].overlap(cloth_tree[p2]))
        rows.append(r)
        if len(rows) % 25 == 1:
            print(f"[check] t={r['t']:.2f} {r['phase']:8s} " + "  ".join(
                f"{k}: depth {r[k + '_depth'] * 1000:.1f} mm self {r[k + '_self']} stretch {r[k + '_stretch']:.2f} "
                f"speed {r[k + '_speed']:.1f}" for k in pieces) + "".join(f"  {p1}-{p2} {r[p1 + '_' + p2]}" for p1, p2 in pairs),
                flush=True)
    keys = [f"{k}_{m}" for k in pieces for m in ("depth", "self", "stretch", "speed")] + [f"{p1}_{p2}" for p1, p2 in pairs]
    summary = {"all": {}, "phases": defaultdict(dict)}
    for k in keys:
        worst = max(rows, key=lambda r: r[k])
        summary["all"][k] = {"max": worst[k], "at": worst["t"],
                             "frames_nonzero": sum(r[k] > (0.005 if "depth" in k else 0) for r in rows) / len(rows)}
    by = defaultdict(list)
    for r in rows:
        by[r["phase"]].append(r)
    for p, rs in by.items():
        for k in keys:
            summary["phases"][p][k] = max(r[k] for r in rs)
    print("[check] worst over the course:")
    for k, v in summary["all"].items():
        print(f"[check]   {k:14s} {v['max']:.4f} at t={v['at']:.2f}  (share of frames > 0 / > 5 mm: {v['frames_nonzero'] * 100:.1f} %)")
    for p, d in summary["phases"].items():
        print(f"[check]   {p:9s} " + "  ".join(f"{k} {d[k]:.3g}" for k in keys))
    if a.out:
        with open(a.out, "w", encoding="utf-8") as f:
            json.dump({"summary": summary, "frames": rows}, f, indent=1)


main()
