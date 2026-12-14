"""Draw the reference bake (bake_reference.py), alone or next to an Afterflow record (Blender, background).

    blender -b --python scripts/character/render_reference.py -- --bake out/bake/reference.npz \
        --out out/bake/render/front [--view front|side|back|hero] [--compare out/bench/frames_render.json] \
        [--rec out/bench/rec_afterflow.json] [--from 5.0 --to 9.0] [--fps 30] [--still 7.7 --still 9.6 ...] \
        [--width 1280 --height 720 --samples 32] [--video out/bake/reference_front.mp4]

* The reference figure: the body posed from the bake's body bones, the skirt and the cape drawn from the
  baked meshes (same materials, solidify and subdivision as the figure's own cloth). The hair follows the
  record given with --rec (the Godot bench's hair, not part of the reference); without --rec it keeps
  its rest shape on the head.
* --compare: a second figure from a frames file of the bench (render_frames.py format,
  poses["afterflow"]; another key with --compare-key), on the right, labelled. This is the side by side
  check of DESIGN.md chapter 1 ("目での確認"): render it with --view front, side and back.
* --view turns the figures, the camera stays in front: front (facing the camera), side (her left side
  toward the camera, walking to the right), back, hero (3/4, like the README frames).
* Frames are taken at --fps from the bake (60 fps): frame_00000.png ... in --out. --video encodes them
  with ffmpeg (H.264, yuv420p). --still renders single frames named still_<t>.png instead.
"""

import bpy
import json
import math
import os
import subprocess
import sys
import time
import types

import numpy as np
from mathutils import Matrix, Vector

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, "..", ".."))
sys.path.insert(0, HERE)
import render_frames as RF  # noqa: E402
import bake_figures as BF  # noqa: E402

VIEW_YAW = {"front": 0.0, "side": 90.0, "back": 180.0, "hero": -28.0}


def log(*a):
    print("[ref-render]", *a, flush=True)


def parse_args():
    import argparse
    argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
    p = argparse.ArgumentParser()
    p.add_argument("--bake", default=os.path.join(REPO, "out", "bake", "reference.npz"))
    p.add_argument("--blend", help="default: the figure's blend (bake_figures.py)")
    p.add_argument("--rec", help="bench record (60 fps) for the hair of the reference figure")
    p.add_argument("--compare", help="frames file (render_frames.py format) drawn on the right")
    p.add_argument("--compare-key", default="afterflow")
    p.add_argument("--compare-label", default="Afterflow")
    p.add_argument("--out", required=True)
    p.add_argument("--view", default="front", choices=list(VIEW_YAW))
    p.add_argument("--from", dest="t0", type=float)
    p.add_argument("--to", dest="t1", type=float)
    p.add_argument("--fps", type=float, default=30.0)
    p.add_argument("--still", type=float, action="append")
    p.add_argument("--width", type=int, default=1280)
    p.add_argument("--height", type=int, default=720)
    p.add_argument("--samples", type=int, default=32)
    p.add_argument("--video")
    p.add_argument("--no-hud", action="store_true")
    p.add_argument("--skip-existing", action="store_true")
    return p.parse_args(argv)


def godot_to_blender_pts(P):
    P = np.asarray(P, np.float64)
    return np.stack([P[..., 0], -P[..., 2], P[..., 1]], axis=-1)


def faces_of(bake, key):
    sizes = bake[f"{key}_face_sizes"]
    fv = bake[f"{key}_face_verts"]
    out, i = [], 0
    for n in sizes:
        out.append(tuple(int(v) for v in fv[i:i + n]))
        i += n
    return out


def cloth_object(bake, key, arm, coll, solidify):
    """The baked piece as a mesh parented to the armature (skeleton space = armature space)."""
    rest = godot_to_blender_pts(bake[f"{key}_rest"])
    me = bpy.data.meshes.new("Ref_" + key)
    me.from_pydata([tuple(v) for v in rest], [], faces_of(bake, key))
    me.update()
    lay = me.uv_layers.new(name="UVMap")
    lay.data.foreach_set("uv", bake[f"{key}_loop_uv"].ravel())
    pre = f"{key}_attr_"
    for k in bake:
        if k.startswith(pre):
            at = me.attributes.new(k[len(pre):], "FLOAT", "POINT")
            at.data.foreach_set("value", bake[k])
    me.polygons.foreach_set("use_smooth", [True] * len(me.polygons))
    me.polygons.foreach_set("material_index", bake[f"{key}_material_index"])
    for n in bake[f"{key}_materials"]:
        me.materials.append(bpy.data.materials.get(str(n)))
    ob = bpy.data.objects.new("Ref_" + key, me)
    coll.objects.link(ob)
    ob.parent = arm
    ob.matrix_parent_inverse = Matrix.Identity(4)
    ob.matrix_basis = Matrix.Identity(4)
    src = bpy.data.objects.get(solidify[1])
    if solidify[0] > 0:
        s = ob.modifiers.new("Solidify", "SOLIDIFY")
        s.thickness = solidify[0]
        s.offset = 1.0
        s.use_rim = True
        s.use_even_offset = False
        s.use_quality_normals = True
        for ms in (src.modifiers if src else []):   # material offsets as on the figure's own cloth
            if ms.type == "SOLIDIFY":
                s.material_offset = ms.material_offset
                s.material_offset_rim = ms.material_offset_rim
    d = ob.modifiers.new("Subdivision", "SUBSURF")
    d.levels = 0
    d.render_levels = 1
    return ob


def set_coords(ob, P):
    B = godot_to_blender_pts(P).astype(np.float32)
    ob.data.vertices.foreach_set("co", B.ravel())
    ob.data.update()


def hud(cam):
    sc = bpy.context.scene
    cu = bpy.data.curves.new("HUD", "FONT")
    cu.body = ""
    cu.align_x = "LEFT"
    cu.align_y = "TOP"
    ob = bpy.data.objects.new("HUD", cu)
    sc.collection.objects.link(ob)
    ob.parent = cam
    d = 1.0
    fov_w = 2 * d * math.tan(cam.data.angle_x / 2)
    fov_h = fov_w * sc.render.resolution_y / sc.render.resolution_x
    cu.size = fov_h * 0.03
    ob.location = (-0.47 * fov_w, 0.46 * fov_h, -d)
    mat = bpy.data.materials.new("HUD")
    mat.use_nodes = True
    nt = mat.node_tree
    nt.nodes.clear()
    out = nt.nodes.new("ShaderNodeOutputMaterial")
    em = nt.nodes.new("ShaderNodeEmission")
    em.inputs["Color"].default_value = (0.1, 0.1, 0.11, 1)
    nt.links.new(em.outputs[0], out.inputs[0])
    cu.materials.append(mat)
    for attr in ("visible_shadow", "visible_diffuse", "visible_glossy", "visible_transmission", "visible_volume_scatter"):
        setattr(ob, attr, False)
    return cu


def main():
    a = parse_args()
    a.out = os.path.abspath(a.out)
    bake = dict(np.load(a.bake))
    params = json.loads(str(bake["params"]))
    fig = BF.FIGURES[params["figure"]]
    bpy.ops.wm.open_mainfile(filepath=os.path.abspath(a.blend or fig["blend"]))
    t_bake = bake["t"]
    phase = bake["phase"]
    body_names = [str(n) for n in bake["body_bones"]]
    rec = None
    if a.rec:
        with open(a.rec, encoding="utf-8") as f:
            rec = json.load(f)
        rec_t = np.array([q["t"] for q in rec["frames"]])
        hair_idx = [i for i, n in enumerate(rec["bones"]) if n.startswith("hair_")]
    cmp_ = None
    if a.compare:
        with open(a.compare, encoding="utf-8") as f:
            cmp_ = json.load(f)
        cmp_t = np.array([q["t"] for q in cmp_["frames"]])

    RF.setup_render(types.SimpleNamespace(samples=a.samples, width=a.width, height=a.height))
    src = RF.char_collection()
    arm_ref = bpy.data.objects[fig["armature"]]
    insts = [("ref", arm_ref)]
    if cmp_ is not None:
        _, arm_cmp = RF.duplicate_character(src, "Character_B")
        insts.append(("cmp", arm_cmp))
    spacing = 1.25 if a.view == "side" else 1.05
    xs = [0.0] if len(insts) == 1 else [-spacing / 2, spacing / 2]
    for (key, arm), x in zip(insts, xs):
        arm.location = (x, 0.0, 0.0)
        arm.rotation_euler = (0, 0, math.radians(VIEW_YAW[a.view]))
    # the reference figure: the baked cloth instead of the figure's own
    coll = bpy.data.collections.new("Reference")
    bpy.context.scene.collection.children.link(coll)
    cloth = {}
    for key in [str(k) for k in bake["pieces"]]:
        pi = params["pieces"][key]
        bpy.data.objects[pi["source"]].hide_render = True
        bpy.data.objects[pi["source"]].hide_viewport = True
        cloth[key] = cloth_object(bake, key, arm_ref, coll, (pi["solidify"], pi["source"]))
    for o in bpy.data.objects:
        for m in getattr(o, "modifiers", []):
            if m.type == "SOLIDIFY":
                m.use_even_offset = False
                m.use_quality_normals = True

    RF.build_studio()
    sc = bpy.context.scene
    cam = bpy.data.objects.new("Camera", bpy.data.cameras.new("Camera"))
    sc.collection.objects.link(cam)
    sc.camera = cam
    if len(insts) == 1:
        cam.data.lens = 58
        cam.location = (0.0, -4.6, 0.95)
        RF.look_at(cam, (0, 0, 0.88))
    else:
        cam.data.lens = 50
        cam.location = (0.0, -5.0, 0.95)
        RF.look_at(cam, (0, 0, 0.88))
    if cmp_ is not None:
        RF.add_label(cam, "Reference (Blender cloth)", -0.25, (0.30, 0.31, 0.33))
        RF.add_label(cam, a.compare_label, 0.25, (0.08, 0.08, 0.09), accent=True)
    hud_cu = None if a.no_hud else hud(cam)

    if a.still:
        ts = a.still
    else:
        t0 = a.t0 if a.t0 is not None else float(t_bake[0])
        t1 = a.t1 if a.t1 is not None else float(t_bake[-1])
        ts = list(np.arange(t0, t1 + 1e-6, 1.0 / a.fps))
    os.makedirs(a.out, exist_ok=True)
    times = []
    for i, t in enumerate(ts):
        fn = f"still_{t:.2f}_{a.view}.png" if a.still else f"frame_{i:05d}.png"
        path = os.path.join(a.out, fn)
        if a.skip_existing and os.path.exists(path):
            continue
        k = int(np.argmin(np.abs(t_bake - t)))
        poses = {n: RF.godot_to_blender(m) for n, m in zip(body_names, bake["body_pose"][k])}
        if rec is not None:
            q = rec["frames"][int(np.argmin(np.abs(rec_t - t)))]
            for j in hair_idx:
                poses[rec["bones"][j]] = RF.godot_to_blender(q["pose"][j * 12: j * 12 + 12])
        RF.apply_pose(arm_ref, poses)
        for key, ob in cloth.items():
            set_coords(ob, bake[key][k])
        if cmp_ is not None:
            q = cmp_["frames"][int(np.argmin(np.abs(cmp_t - t)))]
            RF.apply_pose(insts[1][1], {n: RF.godot_to_blender(m) for n, m in zip(cmp_["bones"], q["poses"][a.compare_key])})
        if hud_cu is not None:
            hud_cu.body = f"t {t_bake[k]:5.2f} s  {phase[k]}"
        bpy.context.view_layer.update()
        sc.render.filepath = path
        t_r = time.time()
        bpy.ops.render.render(write_still=True)
        times.append(time.time() - t_r)
        if i % 10 == 0:
            log(f"{fn} t={t:.3f} {times[-1]:.1f}s")
    if times:
        log(f"{len(times)} frames, mean {sum(times) / len(times):.1f}s per frame")
    if a.video and not a.still:
        cmd = ["ffmpeg", "-y", "-loglevel", "error", "-framerate", str(a.fps), "-i", os.path.join(a.out, "frame_%05d.png"),
               "-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", "18", "-movflags", "+faststart", os.path.abspath(a.video)]
        subprocess.run(cmd, check=True)
        log("wrote", a.video)


if __name__ == "__main__":
    main()
