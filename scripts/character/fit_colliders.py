"""Fit the leg colliders of the bench figure to its skinned meshes (Blender, background only).

The thigh, shin and knee volumes of bench/character_rig.json are refitted from the body, the suit and
the boots as they deform over the course: the character is posed at frames of a frames file
(render_frames.py format), every vertex whose strongest bone is a thigh or a calf is taken into that
bone's frame, and

* thigh_<side>, shin_<side>: a tapered capsule along the bone; per 1.5 cm slab the centre and the
  radius that holds the slab's vertices in every pose (99th percentile), then a straight axis and a
  radius line that stays at or above every slab (upper envelope);
* knee_<side>: a sphere on the knee joint holding the body and the boot within 4 cm of the joint
  height in every pose (the boot's cuff included).

    blender -b --python scripts/character/fit_colliders.py -- --frames out/bench/frames_render.json \
        [--rig bench/character_rig.json] [--every 6]

Rewrites the volumes in place and prints old and new radii.
"""

import bpy
import json
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import render_frames as R  # noqa: E402

LAYERS = ("Heroine.body", "Heroine.culturalibre_heroine_suit_1", "Heroine.grinsegold_female_pirate_boots")
SLAB = 0.015
PCT = 99.0


def parse():
    import argparse
    argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
    here = os.path.dirname(os.path.abspath(__file__))
    repo = os.path.abspath(os.path.join(here, "..", ".."))
    p = argparse.ArgumentParser()
    p.add_argument("--frames", required=True)
    p.add_argument("--rig", default=os.path.join(repo, "bench", "character_rig.json"))
    p.add_argument("--blend", default=os.path.join(repo, "out", "character", "character.blend"))
    p.add_argument("--every", type=int, default=6)
    return p.parse_args(argv)


def dominant(ob, names):
    gn = {g.index: g.name for g in ob.vertex_groups}
    out = []
    for v in ob.data.vertices:
        best, bw = "", 0.0
        for g in v.groups:
            n = gn.get(g.group, "")
            if g.weight > bw and n:
                best, bw = n, g.weight
        out.append(best if best in names else "")
    return np.array(out)


def fit_capsule(slabs, L, y0f, y1f):
    """slabs: dict y -> list of (k, 2) arrays (x, z) per pose. Returns the volume fields."""
    ys, cs, rs = [], [], []
    for y in sorted(slabs):
        if not (y0f * L <= y <= y1f * L):
            continue
        allp = np.concatenate(slabs[y])
        if len(allp) < 12:
            continue
        c = allp.mean(axis=0)
        r = max(np.percentile(np.hypot(p[:, 0] - c[0], p[:, 1] - c[1]), PCT) for p in slabs[y] if len(p) >= 6)
        ys.append(y)
        cs.append(c)
        rs.append(r)
    ys, cs, rs = np.array(ys), np.array(cs), np.array(rs)
    fx = np.polyfit(ys, cs[:, 0], 1)
    fz = np.polyfit(ys, cs[:, 1], 1)
    fr = np.polyfit(ys, rs, 1)
    fr[1] += float(np.max(rs - np.polyval(fr, ys)))      # lift the line over every slab
    y0, y1 = ys[0], ys[-1]
    ra, rb = float(np.polyval(fr, y0)), float(np.polyval(fr, y1))
    return dict(a=[float(np.polyval(fx, y0)), float(y0), float(np.polyval(fz, y0))],
                b=[float(np.polyval(fx, y1)), float(y1), float(np.polyval(fz, y1))],
                radius_a=ra, radius_b=rb, radius=0.5 * (ra + rb))


def main():
    a = parse()
    bpy.ops.wm.open_mainfile(filepath=os.path.abspath(a.blend))
    for o in bpy.data.objects:
        for m in getattr(o, "modifiers", []):
            if m.type in ("SUBSURF", "NODES"):
                m.show_viewport = False
    src = R.char_collection()
    arm = [o for o in src.objects if o.type == "ARMATURE"][0]
    with open(a.rig, encoding="utf-8") as f:
        rig = json.load(f)
    with open(a.frames, encoding="utf-8") as f:
        fr = json.load(f)
    names = fr["bones"]
    legs = {f"{b}_{s}" for b in ("thigh", "calf") for s in ("l", "r")}
    obs = [bpy.data.objects[n] for n in LAYERS]
    dom = {ob.name: dominant(ob, legs) for ob in obs}
    slabs = {b: {} for b in legs}
    knee = {s: [] for s in ("l", "r")}
    frames = fr["frames"][::a.every]
    for q in frames:
        R.apply_pose(arm, {n: R.godot_to_blender(m) for n, m in zip(names, q["poses"]["afterflow"])})
        bpy.context.view_layer.update()
        dg = bpy.context.evaluated_depsgraph_get()
        pts = {b: [] for b in legs}
        for ob in obs:
            ev = ob.evaluated_get(dg)
            me = ev.to_mesh()
            co = np.empty(len(me.vertices) * 3)
            me.vertices.foreach_get("co", co)
            co = co.reshape(-1, 3)
            M = np.array(arm.matrix_world.inverted() @ ev.matrix_world)
            co = co @ M[:3, :3].T + M[:3, 3]
            d = dom[ob.name]
            if len(d) == len(co):
                for b in legs:
                    pts[b].append(co[d == b])
            ev.to_mesh_clear()
        for b in legs:
            P = np.concatenate(pts[b])
            inv = np.array(arm.pose.bones[b].matrix.inverted())
            Q = P @ inv[:3, :3].T + inv[:3, 3]
            for k in np.unique(np.floor(Q[:, 1] / SLAB).astype(int)):
                y = (k + 0.5) * SLAB
                sel = Q[np.abs(Q[:, 1] - y) < SLAB * 0.5]
                slabs[b].setdefault(round(y, 4), []).append(sel[:, [0, 2]])
        for s in ("l", "r"):
            P = np.concatenate(pts[f"thigh_{s}"] + pts[f"calf_{s}"])
            inv = np.array(arm.pose.bones[f"calf_{s}"].matrix.inverted())
            Q = P @ inv[:3, :3].T + inv[:3, 3]
            # near the joint only: with the knee bent, the thigh further up also crosses the plane
            knee[s].append(Q[(np.abs(Q[:, 1]) < 0.04) & (np.linalg.norm(Q, axis=1) < 0.14)])
    vols = {v["name"]: v for v in rig["volumes"]}

    def put(name, fields):
        v = vols[name]
        old = (v.get("radius_a", v["radius"]), v.get("radius_b", v["radius"]))
        for k, x in fields.items():
            v[k] = [round(float(t), 4) for t in x] if isinstance(x, list) else round(float(x), 4)
        print(f"[fit] {name}: radius {old[0]:.4f}/{old[1]:.4f} -> {v.get('radius_a', v['radius']):.4f}/"
              f"{v.get('radius_b', v['radius']):.4f}", flush=True)

    for s in ("l", "r"):
        put(f"thigh_{s}", fit_capsule(slabs[f"thigh_{s}"], arm.data.bones[f"thigh_{s}"].length, 0.45, 0.92))
        put(f"shin_{s}", fit_capsule(slabs[f"calf_{s}"], arm.data.bones[f"calf_{s}"].length, 0.08, 0.92))
        allk = np.concatenate(knee[s])
        c = allk.mean(axis=0)
        r = max(np.percentile(np.linalg.norm(k - c, axis=1), PCT) for k in knee[s] if len(k) >= 6)
        put(f"knee_{s}", dict(center=list(c), radius=r))
    with open(a.rig, "w", encoding="utf-8") as f:
        json.dump(rig, f, indent=1)
    print(f"[fit] {len(frames)} poses; wrote {a.rig}")


main()
