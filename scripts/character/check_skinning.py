"""Check the posed character before rendering (Blender, background only).

For every checked frame of a frames file (render_frames.py format) and both rigs:

* bones: each written bone's head in Blender against the Godot origin it came from (should be 0);
* meshes: every vertex of the deformed meshes (armature and solidify as rendered; subdivision only
  smooths and is left out) against the
  bones it is weighted to: its distance to the nearest of those bones' segments. A vertex far from all
  of its bones is a broken skin or a broken modifier (a spike).

    blender -b --python scripts/character/check_skinning.py -- --frames out/bench/frames_render.json \
        [--every 3] [--limit 0.25]

Prints the worst values and exits with code 1 if a bone is off by more than 1 mm or a vertex moved
further than --limit (m, default 0.3) away from its bones (a spike; neighbouring chains drifting
apart in a hard move stay well below it).
"""

import bpy
import json
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import render_frames as R  # noqa: E402
from mathutils import Vector  # noqa: E402
from mathutils.geometry import intersect_point_line  # noqa: E402


def parse():
    import argparse
    argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
    here = os.path.dirname(os.path.abspath(__file__))
    repo = os.path.abspath(os.path.join(here, "..", ".."))
    p = argparse.ArgumentParser()
    p.add_argument("--frames", required=True)
    p.add_argument("--blend", default=os.path.join(repo, "out", "character", "character.blend"))
    p.add_argument("--every", type=int, default=3)
    p.add_argument("--limit", type=float, default=0.3)
    return p.parse_args(argv)


def seg_dist(p, a, b):
    t = intersect_point_line(p, a, b)[1]
    t = min(1.0, max(0.0, t))
    return (p - (a + (b - a) * t)).length


def main():
    a = parse()
    bpy.ops.wm.open_mainfile(filepath=os.path.abspath(a.blend))
    for o in bpy.data.objects:  # as render_frames.py sets them
        for m in getattr(o, "modifiers", []):
            if m.type == "SOLIDIFY":
                m.use_even_offset = False
                m.use_quality_normals = True
            if m.type == "SUBSURF":
                m.show_viewport = False   # only smooths; keeps the vertex order simple
    src = R.char_collection()
    arm = [o for o in src.objects if o.type == "ARMATURE"][0]
    meshes = [o for o in src.objects if o.type == "MESH" and any(m.type == "ARMATURE" for m in o.modifiers)
              and not o.hide_render]
    with open(a.frames, encoding="utf-8") as f:
        fr = json.load(f)
    names = fr["bones"]
    # per mesh: original vertex -> bones with weight > 0.05 (evaluated meshes keep the original
    # vertices first for solidify; subdivision is checked through its own nearest original vertex)
    groups = {}
    for ob in meshes:
        gn = {g.index: g.name for g in ob.vertex_groups}
        groups[ob.name] = [[gn[g.group] for g in v.groups if g.weight > 0.05 and gn[g.group] in arm.data.bones]
                           for v in ob.data.vertices]
    def distances(ob, dg, seg):
        ev = ob.evaluated_get(dg)
        me = ev.to_mesh()
        n0 = len(ob.data.vertices)
        to_arm = arm.matrix_world.inverted() @ ev.matrix_world
        out = {}
        for v in me.vertices:
            k = v.index % n0 if len(me.vertices) == 2 * n0 else (v.index if len(me.vertices) == n0 else None)
            if k is None or not groups[ob.name][k]:
                continue
            p = to_arm @ v.co
            out[v.index] = (k, min(seg_dist(p, *seg[b]) for b in groups[ob.name][k]))
        ev.to_mesh_clear()
        return out

    for pb in arm.pose.bones:
        pb.matrix_basis.identity()
    bpy.context.view_layer.update()
    seg0 = {b.name: (b.head.copy(), b.tail.copy()) for b in arm.pose.bones}
    dg0 = bpy.context.evaluated_depsgraph_get()
    rest = {ob.name: distances(ob, dg0, seg0) for ob in meshes}
    worst_bone = (0.0, "")
    worst_vert = (0.0, "")
    per_mesh = {}
    for i, q in enumerate(fr["frames"][::a.every]):
        for key in ("standard", "afterflow"):
            mats = q["poses"].get(key)
            if mats is None:
                continue
            poses = {n: R.godot_to_blender(m) for n, m in zip(names, mats)}
            R.apply_pose(arm, poses)
            bpy.context.view_layer.update()
            for n, M in poses.items():
                d = ((arm.pose.bones[n].matrix.translation) - M.translation).length
                if d > worst_bone[0]:
                    worst_bone = (d, f"t={q['t']:.2f} {key} {n}")
            seg = {b.name: (b.head.copy(), b.tail.copy()) for b in arm.pose.bones}
            dg = bpy.context.evaluated_depsgraph_get()
            for ob in meshes:
                for vi, (k, d) in distances(ob, dg, seg).items():
                    r = rest[ob.name].get(vi)
                    if r is None:
                        continue
                    d -= r[1]
                    bones = groups[ob.name][k]
                    if d > worst_vert[0]:
                        worst_vert = (d, f"t={q['t']:.2f} {key} {ob.name} v{k} bones {bones}")
                    km = (key, ob.name)
                    if d > per_mesh.get(km, (0.0, ""))[0]:
                        per_mesh[km] = (d, f"t={q['t']:.2f} v{k} {bones}")
        print(f"[check] frame {i} t={q['t']:.2f} worst bone {worst_bone[0] * 1000:.2f} mm, worst vertex "
              f"+{worst_vert[0]:.3f} m", flush=True)
    print(f"[check] bones: worst {worst_bone[0] * 1000:.3f} mm ({worst_bone[1]})")
    for km in sorted(per_mesh):
        print(f"[check]   {km[0]:9s} {km[1]:12s} +{per_mesh[km][0]:.3f} m  {per_mesh[km][1]}")
    print(f"[check] vertices: worst +{worst_vert[0]:.3f} m further from their bones than at rest ({worst_vert[1]})")
    ok = worst_bone[0] <= 1e-3 and worst_vert[0] <= a.limit
    print("[check] OK" if ok else "[check] FAILED")
    sys.exit(0 if ok else 1)


main()
