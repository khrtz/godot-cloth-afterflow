"""Penetration and stretch of KAGURA's drawn meshes, from a recording of bench/kagura/run.gd
(Blender 5.1, background only). The same measure as scripts/character/check_mesh_pen.py for the
measuring figure, on the swinging parts of the judging figure.

    blender -b --python scripts/kagura/check_mesh_pen.py -- --rec out/kagura/rec_springbone \
        [--every 3] [--from <s> --to <s>] [--out out/kagura/mesh_pen_springbone.json]

Groups (the vertices that hang on the author's swinging bones, by skin weight >= 0.5 on the group's
bones; the waistband on DB_Skirt_Root and anything fixed to the body is left out):
  skirt     Skirt          DB_Skirt_*
  sleeves   BodyTop        DB_Sode_*
  wing      Back           DB_Wing_*
  ribbon    Back           DB_Ribbon_*
  ponytail  HairP02        DB_HairPonny_* (every 3rd vertex)
  hair      HairS01        DB_Hair_*
Body: BodyBottom, and BodyTop's faces whose vertices hang on the body's bones (CH_*): legs, hips,
torso, arms, hands. A vertex is inside when it is behind the nearest body face (within 25 cm) and a ray
cast from it crosses the body an odd number of times for at least 2 of 3 directions (two horizontal,
one along the face normal; the legs are open tubes at the waist, so no vertical ray).

Floor: per group, how far its lowest vertex is below the floor (y = 0 of the dance; Blender z); and the
same for the feet (BodyBottom on CH_Foot_* / CH_Toe_*), which checks the dance's binding and floor.

Stretch: per group, the length of every mesh edge between two group vertices over its length in the
bind pose; per frame the 99th percentile and the largest.

Writes per group: deepest vertex (m) and when, share of frames deeper than 5 mm and 15 mm, stretch p99
over frames of the per-frame p99, the largest; and the per-frame rows. Prints a table.
"""

import argparse
import json
import math
import os
import sys

import bpy
import numpy as np
from mathutils import Vector
from mathutils.bvhtree import BVHTree

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import kblend as K  # noqa: E402

GROUPS = {
    "skirt": ("Skirt", ("DB_Skirt_",), 1),
    "sleeves": ("BodyTop", ("DB_Sode_",), 1),
    "wing": ("Back", ("DB_Wing_",), 1),
    "ribbon": ("Back", ("DB_Ribbon_",), 1),
    "ponytail": ("HairP02", ("DB_HairPonny_",), 3),
    "hair": ("HairS01", ("DB_Hair_",), 1),
}
REACH = 0.25
LEVELS = (0.005, 0.015)
RAYS = (Vector((1.0, 0.0, 0.0)), Vector((0.6, 0.8, 0.0)))


def parse():
    argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
    p = argparse.ArgumentParser()
    p.add_argument("--rec", required=True)
    p.add_argument("--every", type=int, default=3)
    p.add_argument("--from", dest="t0", type=float)
    p.add_argument("--to", dest="t1", type=float)
    p.add_argument("--out")
    return p.parse_args(argv)


def weights(ob, prefixes):
    names = {g.index: g.name for g in ob.vertex_groups}
    w = np.zeros(len(ob.data.vertices))
    body = np.zeros(len(ob.data.vertices))
    for v in ob.data.vertices:
        for g in v.groups:
            n = names[g.group]
            if any(n.startswith(p) for p in prefixes) and n != "DB_Skirt_Root":
                w[v.index] += g.weight
            if n.startswith("CH_"):
                body[v.index] += g.weight
    return w, body


def crossings(tree, p, d):
    n = 0
    o = p + d * 1e-5
    for _ in range(64):
        loc, _, _, _ = tree.ray_cast(o, d, 4.0)
        if loc is None:
            break
        n += 1
        o = loc + d * 1e-5
    return n


def main():
    a = parse()
    arm = K.load_figure(materials=False)
    poser = K.Poser(arm)
    rec = K.Rec(a.rec)
    meshes = {o.name: o for o in bpy.data.objects if o.type == "MESH"}
    # group vertices and edges
    groups = {}
    for g, (mesh, prefixes, stride) in GROUPS.items():
        ob = meshes[mesh]
        w, _ = weights(ob, prefixes)
        sel = np.nonzero(w >= 0.5)[0][::stride]
        selset = set(int(i) for i in np.nonzero(w >= 0.5)[0])
        edges = np.array([(e.vertices[0], e.vertices[1]) for e in ob.data.edges
                          if e.vertices[0] in selset and e.vertices[1] in selset], dtype=np.int64)
        groups[g] = {"mesh": mesh, "verts": sel, "edges": edges, "rows": []}
    feet_w, _ = weights(meshes["BodyBottom"], ("CH_Foot_", "CH_Toe_"))
    feet = np.nonzero(feet_w >= 0.5)[0]
    feet_rows = []
    # body faces: BodyBottom all, BodyTop faces on CH_ bones
    _, body_w = weights(meshes["BodyTop"], ())
    top_faces = [p.index for p in meshes["BodyTop"].data.polygons if all(body_w[v] >= 0.5 for v in p.vertices)]
    # bind-pose edge lengths (evaluated with the armature at rest)
    arm.data.pose_position = "REST"
    bpy.context.view_layer.update()
    dg = bpy.context.evaluated_depsgraph_get()
    rest_co = {}
    for m in {g["mesh"] for g in groups.values()}:
        rest_co[m] = _coords(meshes[m], dg)
    for g in groups.values():
        e = g["edges"]
        c = rest_co[g["mesh"]]
        g["rest_len"] = np.linalg.norm(c[e[:, 0]] - c[e[:, 1]], axis=1) if len(e) else np.zeros(0)
    arm.data.pose_position = "POSE"
    times = np.asarray(rec.times)
    k0 = rec.frame_at(a.t0) if a.t0 is not None else 0
    k1 = rec.frame_at(a.t1) if a.t1 is not None else len(times) - 1
    import time
    t_start = time.time()
    for n, k in enumerate(range(k0, k1 + 1, a.every)):
        poser.pose(rec, k)
        bpy.context.view_layer.update()
        dg = bpy.context.evaluated_depsgraph_get()
        co = {m: _coords(meshes[m], dg) for m in ("BodyBottom", "BodyTop", *{g["mesh"] for g in groups.values()})}
        verts = [Vector(v) for v in co["BodyBottom"]]
        polys = [tuple(p.vertices) for p in meshes["BodyBottom"].data.polygons]
        off = len(verts)
        verts += [Vector(v) for v in co["BodyTop"]]
        tp = meshes["BodyTop"].data.polygons
        polys += [tuple(off + v for v in tp[f].vertices) for f in top_faces]
        tree = BVHTree.FromPolygons(verts, polys)
        for name, g in groups.items():
            c = co[g["mesh"]]
            worst = 0.0
            at = None
            for i in g["verts"]:
                p = Vector(c[i])
                loc, nrm, _, dist = tree.find_nearest(p, REACH)
                if loc is None or dist <= worst or (p - loc).dot(nrm) >= 0.0:
                    continue
                odd = sum(crossings(tree, p, d) % 2 for d in (*RAYS, nrm.normalized()))
                if odd >= 2:
                    worst = dist
                    at = [round(x, 3) for x in p]
            e = g["edges"]
            if len(e):
                ratio = np.linalg.norm(c[e[:, 0]] - c[e[:, 1]], axis=1) / np.maximum(g["rest_len"], 1e-6)
                s99 = float(np.percentile(ratio, 99))
                smax = float(ratio.max())
            else:
                s99 = smax = 1.0
            g["rows"].append({"t": float(times[k]), "depth": worst, "at": at, "stretch_p99": s99, "stretch_max": smax,
                              "below_floor": float(max(0.0, -c[g["verts"], 2].min()))})
        feet_rows.append({"t": float(times[k]), "below_floor": float(max(0.0, -co["BodyBottom"][feet, 2].min()))})
        if n % 100 == 0:
            print(f"[pen] {n + 1} frames, t={times[k]:.1f} s, {time.time() - t_start:.0f} s", flush=True)
    summary = {}
    for name, g in groups.items():
        rows = g["rows"]
        d = np.array([r["depth"] for r in rows])
        s99 = np.array([r["stretch_p99"] for r in rows])
        smax = np.array([r["stretch_max"] for r in rows])
        iw = int(np.argmax(d))
        summary[name] = {"vertices": int(len(g["verts"])), "edges": int(len(g["edges"])), "frames": len(rows),
                         "max_m": float(d.max()), "worst_t": rows[iw]["t"], "worst_at": rows[iw]["at"],
                         "p99_m": float(np.percentile(d, 99)),
                         **{f"frames_over_{int(lv * 1000)}mm": float((d > lv).mean()) for lv in LEVELS},
                         "stretch_p99": float(np.percentile(s99, 99)), "stretch_max": float(smax.max()),
                         "stretch_max_t": rows[int(np.argmax(smax))]["t"],
                         "below_floor_max_m": float(max(r["below_floor"] for r in rows)),
                         "below_floor_frames_over_5mm": float(np.mean([r["below_floor"] > 0.005 for r in rows]))}
    fb = np.array([r["below_floor"] for r in feet_rows])
    summary["feet"] = {"below_floor_max_m": float(fb.max()), "below_floor_max_t": feet_rows[int(fb.argmax())]["t"],
                       "below_floor_p99_m": float(np.percentile(fb, 99)), "below_floor_frames_over_5mm": float((fb > 0.005).mean()),
                       "below_floor_frames_over_15mm": float((fb > 0.015).mean())}
    print(f"[pen] {os.path.basename(a.rec)}: every {a.every} frames, {len(groups['skirt']['rows'])} frames")
    print(f"[pen] {'group':9s} {'max mm':>7s} {'at s':>7s} {'p99 mm':>7s} {'>5mm %':>7s} {'>15mm %':>8s} {'str p99':>8s} {'str max':>8s}")
    for name, s in summary.items():
        if name == "feet":
            print(f"[pen] feet below the floor: max {s['below_floor_max_m'] * 1000:.1f} mm at {s['below_floor_max_t']:.1f} s, p99 {s['below_floor_p99_m'] * 1000:.1f} mm, "
                  f">5 mm {s['below_floor_frames_over_5mm'] * 100:.1f} % of frames, >15 mm {s['below_floor_frames_over_15mm'] * 100:.1f} %")
            continue
        print(f"[pen] {name:9s} {s['max_m'] * 1000:7.1f} {s['worst_t']:7.1f} {s['p99_m'] * 1000:7.1f} {s['frames_over_5mm'] * 100:7.1f} "
              f"{s['frames_over_15mm'] * 100:8.1f} {s['stretch_p99']:8.3f} {s['stretch_max']:8.3f}  below floor {s['below_floor_max_m'] * 1000:.0f} mm")
    if a.out:
        with open(a.out, "w", encoding="utf-8") as f:
            json.dump({"rec": a.rec, "rig": rec.info["rig"], "every": a.every, "summary": summary,
                       "frames": {**{n: g["rows"] for n, g in groups.items()}, "feet": feet_rows}, "credit": K.CREDIT}, f, indent=1)


def _coords(ob, dg):
    ev = ob.evaluated_get(dg)
    me = ev.to_mesh()
    M = ev.matrix_world
    co = np.empty(len(me.vertices) * 3)
    me.vertices.foreach_get("co", co)
    co = co.reshape(-1, 3)
    R = np.array(M.to_3x3())
    t = np.array(M.translation)
    co = co @ R.T + t
    ev.to_mesh_clear()
    return co


main()
