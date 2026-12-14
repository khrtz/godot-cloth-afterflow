"""Render KAGURA recordings (bench/kagura/run.gd) from the front, the side and the back, side by side in
one picture (Blender 5.1, background only; nothing is shown on screen).

    blender -b --python scripts/kagura/render.py -- --rec out/kagura/rec_springbone \
        (--stills 61.57,208.57 | --from 0 --to 287.6 [--step 1]) --out <dir> [--label "..."] \
        [--width 1440 --height 720] [--engine eevee|workbench] [--skip-existing]

Each figure is centred on its hips horizontally (the cameras follow her across the stage), turned so
that one fixed orthographic camera sees her front, left side and back; heights are kept, the floor
(y = 0 of the dance, a grey plane) is drawn under each. Stills go to <out>/still_<t>.png, frames to
<out>/frame_<n>.png (n = recorded frame index), for ffmpeg. Every picture carries
"(c) Unity Technologies Japan/UCL". The baseline video:

    ffmpeg -framerate 30 -i <out>/frame_%05d.png -c:v libx264 -pix_fmt yuv420p -crf 20         out/kagura/baseline_springbone_front_side_back.mp4
"""

import argparse
import math
import os
import sys

import bpy
from mathutils import Matrix, Vector

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import kblend as K  # noqa: E402

VIEWS = (("front", 0.0), ("left side", 90.0), ("back", 180.0))
SLOT = 1.7     # metres between the figures
ORTHO = 5.2    # width seen by the camera (m)


def parse():
    argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
    p = argparse.ArgumentParser()
    p.add_argument("--rec", required=True)
    p.add_argument("--stills")
    p.add_argument("--from", dest="t0", type=float)
    p.add_argument("--to", dest="t1", type=float)
    p.add_argument("--step", type=int, default=1)
    p.add_argument("--out", required=True)
    p.add_argument("--label", default="")
    p.add_argument("--width", type=int, default=1440)
    p.add_argument("--height", type=int, default=720)
    p.add_argument("--engine", default="eevee", choices=["eevee", "workbench"])
    p.add_argument("--skip-existing", action="store_true")
    p.add_argument("--ortho", type=float, default=ORTHO, help="width seen (m); smaller for a close-up")
    p.add_argument("--look-z", type=float, default=1.0, help="height the camera looks at (m)")
    return p.parse_args(argv)


def copy_figure(arm, k):
    """Linked copy of the armature and its meshes (shared mesh data, own armature modifier target)."""
    if k == 0:
        return arm, [o for o in bpy.data.objects if o.type == "MESH" and o.find_armature() == arm]
    a2 = arm.copy()
    a2.data = arm.data
    bpy.context.scene.collection.objects.link(a2)
    meshes = []
    for o in [o for o in bpy.data.objects if o.type == "MESH" and o.find_armature() == arm]:
        m2 = o.copy()
        bpy.context.scene.collection.objects.link(m2)
        m2.parent = a2
        for md in m2.modifiers:
            if md.type == "ARMATURE":
                md.object = a2
        meshes.append(m2)
    return a2, meshes


def text(cam, body, x, y, size, color=(0.08, 0.08, 0.1), align="LEFT"):
    cu = bpy.data.curves.new("t", "FONT")
    cu.body = body
    cu.size = size
    cu.align_x = align
    ob = bpy.data.objects.new("t", cu)
    bpy.context.scene.collection.objects.link(ob)
    mat = bpy.data.materials.new("tm")
    mat.use_nodes = True
    nt = mat.node_tree
    nt.nodes.clear()
    em = nt.nodes.new("ShaderNodeEmission")
    em.inputs[0].default_value = (*color, 1.0)
    o = nt.nodes.new("ShaderNodeOutputMaterial")
    nt.links.new(em.outputs[0], o.inputs[0])
    cu.materials.append(mat)
    ob.parent = cam
    ob.location = (x, y, -1.0)
    return ob


def setup(a):
    arm = K.load_figure(materials=True)
    sc = bpy.context.scene
    poser = K.Poser(arm)
    print(f"[render] Godot -> Blender fit: rms {poser.fit_err * 1000:.3f} mm")
    base_mw = arm.matrix_world.copy()
    u = a.ortho / ORTHO
    figs = []
    for k, (name, ang) in enumerate(VIEWS):
        a2, meshes = copy_figure(arm, k)
        slot = bpy.data.objects.new(f"slot_{name}", None)
        sc.collection.objects.link(slot)
        slot.location = ((k - 1) * SLOT * u, 0.0, 0.0)
        slot.rotation_euler = (0.0, 0.0, math.radians(ang))
        a2.parent = slot
        a2.matrix_parent_inverse = Matrix.Identity(4)
        floor = bpy.data.objects.new(f"floor_{name}", bpy.data.meshes.new("floor"))
        sc.collection.objects.link(floor)
        bm = floor.data
        s = 0.75
        bm.from_pydata([(-s, -s, 0), (s, -s, 0), (s, s, 0), (-s, s, 0)], [], [(0, 1, 2, 3)])
        fm = bpy.data.materials.new("floor")
        fm.use_nodes = True
        fm.node_tree.nodes["Principled BSDF"].inputs["Base Color"].default_value = (0.55, 0.56, 0.6, 1)
        bm.materials.append(fm)
        floor.location = slot.location
        figs.append((name, a2, K.Poser.__new__(K.Poser)))
        p2 = figs[-1][2]
        p2.__dict__.update(poser.__dict__)
        p2.arm = a2
    # light, world, camera
    sun = bpy.data.objects.new("sun", bpy.data.lights.new("sun", "SUN"))
    sc.collection.objects.link(sun)
    sun.data.energy = 2.2
    sun.rotation_euler = (math.radians(55), 0, math.radians(-25))
    w = bpy.data.worlds.new("w")
    sc.world = w
    w.use_nodes = True
    w.node_tree.nodes["Background"].inputs[0].default_value = (0.86, 0.87, 0.9, 1)
    w.node_tree.nodes["Background"].inputs[1].default_value = 0.9
    cam = bpy.data.objects.new("cam", bpy.data.cameras.new("cam"))
    sc.collection.objects.link(cam)
    sc.camera = cam
    cam.data.type = "ORTHO"
    cam.data.ortho_scale = a.ortho
    tilt = math.radians(7.0)   # a little from above, so the floor shows
    cam.location = (0.0, -8.0, a.look_z + 8.0 * math.tan(tilt))
    cam.rotation_euler = (math.radians(90) - tilt, 0, 0)
    sc.render.resolution_x = a.width
    sc.render.resolution_y = a.height
    sc.render.film_transparent = False
    sc.view_settings.view_transform = "Standard"
    engines = [e.identifier for e in bpy.types.RenderSettings.bl_rna.properties["engine"].enum_items]
    if a.engine == "workbench":
        sc.render.engine = "BLENDER_WORKBENCH"
        sc.display.shading.color_type = "TEXTURE"
        sc.display.shading.light = "STUDIO"
    else:
        sc.render.engine = "BLENDER_EEVEE" if "BLENDER_EEVEE" in engines else "BLENDER_EEVEE_NEXT"
        if hasattr(sc.eevee, "taa_render_samples"):
            sc.eevee.taa_render_samples = 8
    h = a.ortho * a.height / a.width
    labels = []
    for k, (name, _) in enumerate(VIEWS):
        labels.append(text(cam, name, (k - 1) * SLOT * u, h / 2 - 0.42 * u, 0.13 * u, align="CENTER"))
    tline = text(cam, "", -a.ortho / 2 + 0.08 * u, -h / 2 + 0.1 * u, 0.11 * u)
    text(cam, a.label, -a.ortho / 2 + 0.08 * u, h / 2 - 0.2 * u, 0.11 * u)
    text(cam, K.CREDIT, a.ortho / 2 - 0.08 * u, -h / 2 + 0.1 * u, 0.11 * u, align="RIGHT")
    return poser, base_mw, figs, tline


def pose_all(rec, k, poser, base_mw, figs, tline):
    hips = rec.data[k][rec.bones.index("CH_Hips")]
    hw = base_mw @ (poser.conv @ Vector(hips[:3].tolist()))
    for _, a2, p2 in figs:
        a2.matrix_basis = Matrix.Translation((-hw.x, -hw.y, 0.0)) @ base_mw
        p2.pose(rec, k)
    tline.data.body = f"t = {rec.times[k]:7.2f} s"


def main():
    a = parse()
    a.out = os.path.abspath(a.out)
    os.makedirs(a.out, exist_ok=True)
    rec = K.Rec(a.rec)
    poser, base_mw, figs, tline = setup(a)
    sc = bpy.context.scene
    if a.stills:
        jobs = [(rec.frame_at(float(x)), os.path.join(a.out, f"still_{float(x):07.2f}.png")) for x in a.stills.split(",")]
    else:
        k0 = rec.frame_at(a.t0 if a.t0 is not None else rec.times[0])
        k1 = rec.frame_at(a.t1 if a.t1 is not None else rec.times[-1])
        jobs = [(k, os.path.join(a.out, f"frame_{k:05d}.png")) for k in range(k0, k1 + 1, a.step)]
    import time
    t0 = time.time()
    for n, (k, path) in enumerate(jobs):
        if a.skip_existing and os.path.exists(path):
            continue
        pose_all(rec, k, poser, base_mw, figs, tline)
        sc.render.filepath = path
        bpy.ops.render.render(write_still=True)
        if n % 200 == 0:
            print(f"[render] {n + 1}/{len(jobs)} {time.time() - t0:.0f} s", flush=True)
    print(f"[render] done {len(jobs)} pictures in {time.time() - t0:.0f} s -> {a.out}")


main()
