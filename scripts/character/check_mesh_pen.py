"""Skinned-mesh penetration of the cloth (Blender, background only).

For frames of a frames file (render_frames.py format) and both rigs, poses the character as it is
rendered (armature and solidify; subdivision only smooths and is left out) and measures how deep the
cloth meshes go inside the body meshes under them: for every cloth vertex, the nearest point of each
body mesh and that face's normal; a vertex behind the face is inside by its distance.

    blender -b --python scripts/character/check_mesh_pen.py -- --frames out/bench/frames_render.json \
        [--every 2] [--out out/bench/mesh_pen.json]

The cloth's own band at the waist and the shoulders (sm_v below --skip-top) sits on the body by design
and is left out. Prints per rig and cloth: the deepest vertex, the share of frames with a vertex deeper
than 5 mm and 15 mm, and the same per phase of the course; writes them as JSON with --out.
"""

import bpy
import json
import os
import sys
from collections import defaultdict

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import render_frames as R  # noqa: E402
from mathutils import Vector  # noqa: E402
from mathutils.bvhtree import BVHTree  # noqa: E402

# the outermost body layers under each cloth (the suit covers the body everywhere but the head; the
# boots and the bodice are open at their rims, where only the parity test below decides)
CLOTH = {"Skirt": ("Heroine.culturalibre_heroine_suit_1", "Heroine.grinsegold_female_pirate_boots"),
         "Cape": ("Heroine.culturalibre_heroine_suit_1", "Heroine.toigo_bodice-style_top",
                  "Heroine.grinsegold_female_pirate_boots")}
RAYS = (Vector((0.0, 0.0, 1.0)), Vector((0.577, -0.577, 0.577)))
REACH = 0.4       # search radius for the nearest face (a whole panel folded through the body is found too)
LEVELS = (0.005, 0.015)


def parse():
    import argparse
    argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
    here = os.path.dirname(os.path.abspath(__file__))
    repo = os.path.abspath(os.path.join(here, "..", ".."))
    p = argparse.ArgumentParser()
    p.add_argument("--frames", required=True)
    p.add_argument("--blend", default=os.path.join(repo, "out", "character", "character.blend"))
    p.add_argument("--every", type=int, default=2)
    p.add_argument("--skip-top", type=float, default=0.12)
    p.add_argument("--out")
    return p.parse_args(argv)


def cloth_points(ob, dg, skip_top):
    ev = ob.evaluated_get(dg)
    me = ev.to_mesh()
    attr = me.attributes.get("sm_v")
    M = ev.matrix_world
    pts = []
    for v in me.vertices:
        if attr is not None and attr.data[v.index].value < skip_top:
            continue
        pts.append(M @ v.co)
    ev.to_mesh_clear()
    return pts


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
    """Deepest point inside any of the meshes: behind its nearest face, and inside by ray parity along
    every one of RAYS (an open rim or a crease can fool the nearest face; both rays rarely agree then)."""
    worst = 0.0
    at = None
    for p in pts:
        for name, tree in trees:
            loc, nrm, _, dist = tree.find_nearest(p, REACH)
            if loc is None or dist <= worst or (p - loc).dot(nrm) >= 0.0:
                continue
            if all(crossings(tree, p, d) % 2 == 1 for d in RAYS):
                worst = dist
                at = (p, name)
    return worst, at


def main():
    a = parse()
    bpy.ops.wm.open_mainfile(filepath=os.path.abspath(a.blend))
    for o in bpy.data.objects:
        for m in getattr(o, "modifiers", []):
            if m.type == "SOLIDIFY":
                m.use_even_offset = False
                m.use_quality_normals = True
            if m.type == "SUBSURF":
                m.show_viewport = False
    src = R.char_collection()
    arm = [o for o in src.objects if o.type == "ARMATURE"][0]
    with open(a.frames, encoding="utf-8") as f:
        fr = json.load(f)
    names = fr["bones"]
    res = {}
    for key in ("standard", "afterflow"):
        per = {c: [] for c in CLOTH}
        for q in fr["frames"][::a.every]:
            mats = q["poses"].get(key)
            if mats is None:
                continue
            R.apply_pose(arm, {n: R.godot_to_blender(m) for n, m in zip(names, mats)})
            bpy.context.view_layer.update()
            dg = bpy.context.evaluated_depsgraph_get()
            trees = {}
            for cloth, bodies in CLOTH.items():
                for b in bodies:
                    if b not in trees:
                        ob = bpy.data.objects[b]
                        trees[b] = BVHTree.FromObject(ob, dg)
                pts = cloth_points(bpy.data.objects[cloth], dg, a.skip_top)
                d, at = depth_inside(pts, [(b.split(".")[-1].split("_")[-1], trees[b]) for b in bodies])
                per[cloth].append({"t": q["t"], "phase": q.get("phase", ""), "depth": d,
                                   "at": [round(x, 3) for x in at[0]] if at is not None else None,
                                   "in": at[1] if at is not None else None})
        res[key] = per
        print(f"[mesh] {key} done", flush=True)
    summary = {}
    for key, per in res.items():
        for cloth, rows in per.items():
            n = max(1, len(rows))
            s = {"max_m": max((r["depth"] for r in rows), default=0.0),
                 "worst_t": max(rows, key=lambda r: r["depth"])["t"] if rows else None}
            for lv in LEVELS:
                s[f"frames_over_{int(lv * 1000)}mm"] = sum(r["depth"] > lv for r in rows) / n
            ph = defaultdict(list)
            for r in rows:
                ph[r["phase"]].append(r["depth"])
            s["phases"] = {p: {"max_m": max(v), "over_5mm": sum(x > 0.005 for x in v) / len(v)} for p, v in ph.items() if p}
            summary[f"{key}.{cloth}"] = s
            print(f"[mesh] {key:9s} {cloth:5s} max {s['max_m'] * 1000:5.1f} mm at t={s['worst_t']}  "
                  f">5 mm {s['frames_over_5mm'] * 100:4.1f} % of frames  >15 mm {s['frames_over_15mm'] * 100:4.1f} %")
            for p, v in s["phases"].items():
                print(f"[mesh]      {p:9s} max {v['max_m'] * 1000:5.1f} mm  >5 mm {v['over_5mm'] * 100:4.1f} %")
    if a.out:
        with open(a.out, "w", encoding="utf-8") as f:
            json.dump({"summary": summary, "frames": res}, f, indent=1)


main()
