"""Render the side-by-side comparison frames for the README (Blender, background only).

Left: "Godot SpringBoneSimulator3D" (poses["standard"]), right: "Afterflow" (poses["afterflow"]).
Both use the character from build_character.py. Bone transforms come from a JSON written by the Godot
bench; points that ended up inside the body are drawn as small red spheres.

Run
---
    blender -b --python scripts/character/render_frames.py -- \
        --frames out/bench/frames.json --rig bench/character_rig.json --out out/character/frames \
        [--blend out/character/character.blend] [--still 3.0] [--from 2.0 --to 4.0 --step 1] \
        [--width 1600 --height 900 --samples 64] [--camera hero|face|front] [--test-pose rest|run]

``--test-pose`` ignores ``--frames`` and renders one frame from a built-in pose (rest, or a running
stride with a crude, hand-made reaction of the chains: on the left the skirt is left inside the thigh
and the points inside are marked red, on the right it is pushed out). The blend defaults to
``<repo>/out/character/character.blend``. Output: ``<out>/frame_00000.png`` ... (or ``still_<t>.png``).
No Pillow needed: the labels are text objects parented to the camera.

Frames JSON
-----------
    {"bones": [names], "fps": 30, "frames": [{"t": 3.0, "phase": "run",
       "poses": {"standard": [[12 floats] per bone], "afterflow": [...]},
       "inside": {"standard": [[x,y,z], ...], "afterflow": [...]}}]}

Pose floats are the global (skeleton space) transform of each listed bone in Godot axes, laid out like
``rest_global`` in character_rig.json: basis x, y, z columns then the origin. Bones not listed follow
their parent with their rest offset.
"""

import bpy
import bmesh
import json
import math
import os
import sys
import time
from mathutils import Matrix, Vector, Quaternion

C3 = Matrix(((1, 0, 0), (0, 0, 1), (0, -1, 0)))
C4 = C3.to_4x4()
C4i = C4.inverted()

ACCENT = (0.80, 0.10, 0.12)          # matches the cape; used for the right-hand label underline
LABELS = ("Godot SpringBoneSimulator3D", "Afterflow")
SPACING = 1.05                        # metres between the two characters
YAW_DEG = -28.0                       # both characters turned toward camera left (3/4 front)


def log(*a):
    print("[render]", *a, flush=True)


def parse_args():
    import argparse
    argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
    here = os.path.dirname(os.path.abspath(__file__))
    repo = os.path.abspath(os.path.join(here, "..", ".."))
    p = argparse.ArgumentParser()
    p.add_argument("--frames")
    p.add_argument("--rig", default=os.path.join(repo, "bench", "character_rig.json"))
    p.add_argument("--blend", default=os.environ.get("AF_CHARACTER_BLEND",
                                                     os.path.join(repo, "out", "character", "character.blend")))
    p.add_argument("--out", required=True)
    p.add_argument("--still", type=float)
    p.add_argument("--from", dest="t0", type=float)
    p.add_argument("--to", dest="t1", type=float)
    p.add_argument("--step", type=int, default=1)
    p.add_argument("--width", type=int, default=1600)
    p.add_argument("--height", type=int, default=900)
    p.add_argument("--samples", type=int, default=64)
    p.add_argument("--camera", default="hero", choices=["hero", "face", "front", "single", "side", "back"])
    p.add_argument("--only-afterflow", action="store_true", help="render the Afterflow figure alone, centred")
    p.add_argument("--test-pose", choices=["rest", "run"])
    p.add_argument("--name", help="output file name for a single frame (test pose / still)")
    p.add_argument("--no-labels", action="store_true")
    p.add_argument("--index-offset", type=int, default=0, help="added to the frame_NNNNN numbers (rendering in parts)")
    p.add_argument("--skip-existing", action="store_true", help="leave frames already on disk")
    return p.parse_args(argv)


# --------------------------------------------------------------------------------------------------
# scene

def char_collection():
    c = bpy.data.collections.get("Character")
    if c is None:
        raise RuntimeError("collection 'Character' not found: run build_character.py first")
    return c


def duplicate_character(src, name):
    """Copy every object of the collection (sharing mesh/curve data), re-target armature and node inputs."""
    coll = bpy.data.collections.new(name)
    bpy.context.scene.collection.children.link(coll)
    mapping = {}
    for o in src.objects:
        n = o.copy()
        if o.type == "ARMATURE":
            n.data = o.data          # same rest skeleton; pose lives on the object
        mapping[o] = n
        coll.objects.link(n)
    for o, n in mapping.items():
        if o.parent in mapping:
            n.parent = mapping[o.parent]
            n.matrix_parent_inverse = o.matrix_parent_inverse.copy()
        for m in n.modifiers:
            if m.type == "ARMATURE" and m.object in mapping:
                m.object = mapping[m.object]
            if m.type == "NODES" and m.node_group:
                for it in m.node_group.interface.items_tree:
                    if getattr(it, "in_out", "") == "INPUT" and it.socket_type == "NodeSocketObject":
                        if m.get(it.identifier) in mapping:
                            m[it.identifier] = mapping[m[it.identifier]]
    arm = [n for n in mapping.values() if n.type == "ARMATURE"][0]
    return coll, arm


def setup_render(args):
    sc = bpy.context.scene
    sc.render.engine = "CYCLES"
    prefs = bpy.context.preferences.addons["cycles"].preferences
    for dev in ("OPTIX", "CUDA"):
        try:
            prefs.compute_device_type = dev
            prefs.get_devices()
            if any(d.type == dev for d in prefs.devices):
                break
        except Exception:
            pass
    for d in prefs.devices:
        d.use = d.type != "CPU"
    sc.cycles.device = "GPU"
    sc.cycles.samples = args.samples
    sc.cycles.use_adaptive_sampling = True
    sc.cycles.use_denoising = True
    try:
        sc.cycles.denoiser = "OPTIX"
    except Exception:
        pass
    sc.cycles.max_bounces = 8
    sc.cycles.transparent_max_bounces = 16
    try:
        sc.cycles_curves.shape = "THICK"
        sc.cycles_curves.subdivisions = 2
    except Exception:
        pass
    sc.render.resolution_x = args.width
    sc.render.resolution_y = args.height
    sc.render.resolution_percentage = 100
    sc.render.film_transparent = False
    sc.view_settings.view_transform = "AgX"
    try:
        sc.view_settings.look = "AgX - Medium High Contrast"
    except Exception:
        pass
    sc.view_settings.exposure = -0.2
    sc.render.image_settings.file_format = "PNG"
    sc.render.image_settings.color_mode = "RGB"


def look_at(ob, target):
    d = Vector(target) - ob.location
    ob.rotation_euler = d.to_track_quat("-Z", "Y").to_euler()


def build_studio():
    sc = bpy.context.scene
    coll = bpy.data.collections.new("Studio")
    sc.collection.children.link(coll)
    # cyclorama: floor that bends up into a back wall
    bm = bmesh.new()
    prof = []
    for i in range(0, 21):
        prof.append((-7.0 + i * 0.5, 0.0))        # floor y from -7 to 3
    R = 2.2
    for i in range(1, 17):
        a = i / 16 * math.pi / 2
        prof.append((3.0 + R * math.sin(a), R - R * math.cos(a)))
    prof.append((3.0 + R, 8.0))
    W = 14.0
    rows = []
    for (y, z) in prof:
        rows.append([bm.verts.new((x, y, z)) for x in (-W / 2, W / 2)])
    for a, b in zip(rows[:-1], rows[1:]):
        bm.faces.new((a[0], a[1], b[1], b[0]))
    me = bpy.data.meshes.new("Cyclorama")
    bm.to_mesh(me)
    bm.free()
    for p in me.polygons:
        p.use_smooth = True
    cyc = bpy.data.objects.new("Cyclorama", me)
    coll.objects.link(cyc)
    mat = bpy.data.materials.new("Studio_Floor")
    mat.use_nodes = True
    b = mat.node_tree.nodes["Principled BSDF"]
    b.inputs["Base Color"].default_value = (0.50, 0.505, 0.52, 1)
    b.inputs["Roughness"].default_value = 0.55
    b.inputs["Specular IOR Level"].default_value = 0.3
    me.materials.append(mat)
    # world: soft neutral fill
    w = bpy.data.worlds.new("Studio_World")
    sc.world = w
    w.use_nodes = True
    bg = w.node_tree.nodes["Background"]
    bg.inputs[0].default_value = (0.92, 0.93, 0.95, 1)
    bg.inputs[1].default_value = 0.30

    def area(name, loc, target, energy, size, color=(1, 1, 1), sy=None):
        L = bpy.data.lights.new(name, "AREA")
        L.energy = energy
        L.color = color
        if sy:
            L.shape = "RECTANGLE"
            L.size = size
            L.size_y = sy
        else:
            L.shape = "DISK"
            L.size = size
        o = bpy.data.objects.new(name, L)
        o.location = loc
        look_at(o, target)
        coll.objects.link(o)
        return o

    # key: high camera-left, neutral-cool white; fill: low camera-right; two rims from behind
    area("Key", (-3.0, -3.3, 3.9), (0, 0, 1.0), 700, 1.3, (1.0, 0.99, 0.98))
    area("Fill", (3.8, -3.0, 1.4), (0, 0, 1.0), 90, 3.0, (0.95, 0.97, 1.0))
    area("RimL", (-2.6, 2.6, 2.9), (0, 0, 1.3), 480, 0.8, (1.0, 1.0, 1.0), sy=2.2)
    area("RimR", (2.8, 2.4, 2.7), (0, 0, 1.2), 380, 0.8, (0.96, 0.98, 1.0), sy=2.2)
    # backdrop light so the wall reads white without lighting the characters
    wl = area("Wall", (0, 1.6, 0.3), (0, 6.0, 2.8), 1400, 6.0)
    wl.data.use_shadow = False
    return coll


def make_camera(mode, n_chars):
    sc = bpy.context.scene
    cam = bpy.data.objects.new("Camera", bpy.data.cameras.new("Camera"))
    sc.collection.objects.link(cam)
    sc.camera = cam
    if mode == "face":
        cam.data.lens = 105
        cam.location = (-0.55, -1.75, 1.52)
        look_at(cam, (0.0 if n_chars == 1 else SPACING / 2, 0, 1.50))
    elif mode == "front":
        cam.data.lens = 55
        cam.location = (0.0, -5.4, 1.05)
        look_at(cam, (0, 0, 0.92))
    elif mode == "side":
        cam.data.lens = 50
        cam.location = (-5.2, 0.4, 1.0)
        look_at(cam, (0, 0.2, 0.95))
    elif mode == "back":
        cam.data.lens = 50
        cam.location = (0.6, 5.0, 1.2)
        look_at(cam, (0, 0, 1.0))
    elif mode == "single":
        cam.data.lens = 60
        cam.location = (0.0, -4.4, 0.62)
        look_at(cam, (0, 0, 0.86))
    else:
        cam.data.lens = 52
        cam.location = (0.0, -5.1, 0.55)
        look_at(cam, (0, 0, 0.90))
    cam.data.dof.use_dof = False
    return cam


def add_label(cam, text, x_ndc, color, accent=False):
    """Text parented to the camera at normalised screen x (-0.5..0.5), near the bottom."""
    sc = bpy.context.scene
    cu = bpy.data.curves.new("Label_" + text, "FONT")
    cu.body = text
    cu.align_x = "CENTER"
    cu.align_y = "BOTTOM"
    ob = bpy.data.objects.new("Label_" + text, cu)
    sc.collection.objects.link(ob)
    ob.parent = cam
    d = 1.0
    fov_w = 2 * d * math.tan(cam.data.angle_x / 2) if sc.render.resolution_x >= sc.render.resolution_y else None
    if fov_w is None:
        fov_w = 2 * d * math.tan(cam.data.angle / 2) * sc.render.resolution_x / sc.render.resolution_y
    fov_h = fov_w * sc.render.resolution_y / sc.render.resolution_x
    cu.size = fov_h * 0.034
    ob.location = (x_ndc * fov_w, -0.5 * fov_h + fov_h * 0.045, -d)
    mat = bpy.data.materials.new("LabelMat_" + text)
    mat.use_nodes = True
    nt = mat.node_tree
    nt.nodes.clear()
    out = nt.nodes.new("ShaderNodeOutputMaterial")
    em = nt.nodes.new("ShaderNodeEmission")
    em.inputs["Color"].default_value = (*color, 1)
    em.inputs["Strength"].default_value = 1.0
    nt.links.new(em.outputs[0], out.inputs[0])
    cu.materials.append(mat)
    for attr in ("visible_shadow", "visible_diffuse", "visible_glossy", "visible_transmission", "visible_volume_scatter"):
        setattr(ob, attr, False)
    if accent:
        # underline bar
        bm = bmesh.new()
        bmesh.ops.create_grid(bm, x_segments=1, y_segments=1, size=0.5)
        me = bpy.data.meshes.new("Underline")
        bm.to_mesh(me)
        bm.free()
        ul = bpy.data.objects.new("Underline_" + text, me)
        sc.collection.objects.link(ul)
        ul.parent = cam
        ul.scale = (fov_w * 0.06, fov_h * 0.0045, 1)
        ul.location = (x_ndc * fov_w, -0.5 * fov_h + fov_h * 0.03, -d)
        m2 = bpy.data.materials.new("Underline_" + text)
        m2.use_nodes = True
        n2 = m2.node_tree
        n2.nodes.clear()
        o2 = n2.nodes.new("ShaderNodeOutputMaterial")
        e2 = n2.nodes.new("ShaderNodeEmission")
        e2.inputs["Color"].default_value = (*ACCENT, 1)
        n2.links.new(e2.outputs[0], o2.inputs[0])
        me.materials.append(m2)
        for attr in ("visible_shadow", "visible_diffuse", "visible_glossy", "visible_transmission", "visible_volume_scatter"):
            setattr(ul, attr, False)
    return ob


# --------------------------------------------------------------------------------------------------
# posing

def bone_list(arm):
    out = []

    def rec(b):
        out.append(b)
        for c in b.children:
            rec(c)
    for b in arm.data.bones:
        if b.parent is None:
            rec(b)
    return out


def godot_to_blender(m12):
    x = Vector(m12[0:3])
    y = Vector(m12[3:6])
    o = Vector(m12[9:12])
    x.normalize()
    y = (y - x * x.dot(y)).normalized()
    z = x.cross(y)
    G = Matrix.Identity(4)
    for i in range(3):
        G[i][0], G[i][1], G[i][2], G[i][3] = x[i], y[i], z[i], o[i]
    return C4i @ G


def blender_to_godot(M):
    G = C4 @ M
    x, y, z, o = G.col[0], G.col[1], G.col[2], G.col[3]
    return [x[0], x[1], x[2], y[0], y[1], y[2], z[0], z[1], z[2], o[0], o[1], o[2]]


def apply_pose(arm, poses):
    """poses: dict bone name -> 4x4 armature-space matrix (Blender axes)."""
    P = {}
    for b in bone_list(arm):
        R = b.matrix_local
        if b.parent is not None:
            Rp = b.parent.matrix_local
            Pp = P[b.parent.name]
            rel = Rp.inverted() @ R
            if b.name in poses:
                P[b.name] = poses[b.name]
                basis = rel.inverted() @ Pp.inverted() @ P[b.name]
            else:
                P[b.name] = Pp @ rel
                basis = Matrix.Identity(4)
        else:
            if b.name in poses:
                P[b.name] = poses[b.name]
                basis = R.inverted() @ P[b.name]
            else:
                P[b.name] = R.copy()
                basis = Matrix.Identity(4)
        arm.pose.bones[b.name].matrix_basis = basis
    return P


# ---- built-in test pose ----------------------------------------------------------------------

def rot_about(arm, name, axis, deg):
    pb = arm.pose.bones[name]
    h = pb.head.copy()
    q = Quaternion(Vector(axis).normalized(), math.radians(deg))
    pb.matrix = Matrix.Translation(h) @ q.to_matrix().to_4x4() @ Matrix.Translation(-h) @ pb.matrix
    bpy.context.view_layer.update()


def capsule_world(arm, vol):
    pb = arm.pose.bones[vol["bone"]]
    M = pb.matrix                      # armature space
    if vol["shape"] == "capsule":
        return ("c", M @ Vector(vol["a"]), M @ Vector(vol["b"]), vol["radius"])
    return ("s", M @ Vector(vol["center"]), None, vol["radius"])


def dist_to_vol(p, v):
    kind, a, b, r = v
    if kind == "s":
        return (p - a).length - r
    ab = b - a
    t = max(0.0, min(1.0, (p - a).dot(ab) / max(ab.dot(ab), 1e-9)))
    return (p - (a + ab * t)).length - r


def run_pose(arm, rig, push_out):
    """A running stride (left leg forward), and a crude reaction of the chains. Returns inside points
    (armature space) for the skirt joints that stay inside the legs."""
    for pb in arm.pose.bones:
        pb.matrix_basis = Matrix.Identity(4)
    bpy.context.view_layer.update()
    X = (1, 0, 0)
    rot_about(arm, "pelvis", (0, 0, 1), 8)
    rot_about(arm, "spine_01", X, 7)
    rot_about(arm, "spine_02", (0, 0, 1), -10)
    rot_about(arm, "neck_01", X, -6)
    rot_about(arm, "head", (0, 0, 1), 4)
    rot_about(arm, "thigh_l", X, -42)
    rot_about(arm, "calf_l", X, 38)
    rot_about(arm, "foot_l", X, -12)
    rot_about(arm, "thigh_r", X, 24)
    rot_about(arm, "calf_r", X, 72)
    rot_about(arm, "foot_r", X, 28)
    rot_about(arm, "upperarm_r", X, -30)
    rot_about(arm, "lowerarm_r", X, -55)
    rot_about(arm, "upperarm_l", X, 32)
    rot_about(arm, "lowerarm_l", X, -38)
    for side in ("l", "r"):
        for f in ("index", "middle", "ring", "pinky"):
            for i in (1, 2, 3):
                pb = arm.pose.bones.get(f"{f}_0{i}_{side}")
                if pb:
                    pb.rotation_mode = "QUATERNION"
                    pb.rotation_quaternion = pb.rotation_quaternion @ Quaternion((1, 0, 0), math.radians(28))
        for i in (2, 3):
            pb = arm.pose.bones.get(f"thumb_0{i}_{side}")
            if pb:
                pb.rotation_mode = "QUATERNION"
                pb.rotation_quaternion = pb.rotation_quaternion @ Quaternion((1, 0, 0), math.radians(20))
    bpy.context.view_layer.update()
    ch = rig["chains"]
    # hair and cape trail backward (+Y) more toward the tips
    for key, base, inc in (("hair", 10, 5), ("cape", 22, 6)):
        for col in ch[key]["columns"]:
            for k, name in enumerate(col):
                rot_about(arm, name, X, (base if k == 0 else inc))
    # skirt: on the right-hand character, rotate each skirt bone (smallest angle first, either way about
    # its tangent axis) until the joints below it clear the leg volumes; the left one keeps the skirt as is
    vols = [v for v in rig["volumes"] if v["name"] in ("thigh_l", "thigh_r", "knee_l", "knee_r", "shin_l", "shin_r")]
    cy = rig["measurements"]["skirt"]["center"][1]

    def downstream(col, k):
        return [arm.pose.bones[n].tail.copy() for n in col[k:]]

    if push_out:
        cands = [0.0] + [s * a for a in range(3, 61, 3) for s in (1, -1)]
        for col in ch["skirt"]["columns"]:
            for k, name in enumerate(col):
                pb = arm.pose.bones[name]
                wv = [capsule_world(arm, v) for v in vols]
                if min(min(dist_to_vol(t, v) for v in wv) for t in downstream(col, k)) > 0.01:
                    continue
                d = (pb.tail - pb.head).normalized()
                out = Vector((pb.head.x, pb.head.y - cy, 0)).normalized()
                axis = d.cross(out).normalized()
                base = pb.matrix.copy()
                best, best_a = -1e9, 0.0
                for a in cands:
                    pb.matrix = base
                    bpy.context.view_layer.update()
                    if a:
                        rot_about(arm, name, axis, a)
                    m = min(min(dist_to_vol(t, v) for v in wv) for t in downstream(col, k))
                    if m > 0.01:
                        best_a = a
                        break
                    if m > best:
                        best, best_a = m, a
                pb.matrix = base
                bpy.context.view_layer.update()
                if best_a:
                    rot_about(arm, name, axis, best_a)
    wv = [capsule_world(arm, v) for v in vols]
    inside = []
    for col in ch["skirt"]["columns"]:
        for name in col:
            t = arm.pose.bones[name].tail
            if min(dist_to_vol(t, v) for v in wv) < 0:
                inside.append(t.copy())
    return inside


def pose_snapshot(arm):
    return {pb.name: pb.matrix.copy() for pb in arm.pose.bones}


# --------------------------------------------------------------------------------------------------
# inside markers

def marker_material():
    m = bpy.data.materials.get("Inside_Marker")
    if m:
        return m
    m = bpy.data.materials.new("Inside_Marker")
    m.use_nodes = True
    b = m.node_tree.nodes["Principled BSDF"]
    b.inputs["Base Color"].default_value = (0.85, 0.02, 0.02, 1)
    b.inputs["Roughness"].default_value = 0.35
    b.inputs["Emission Color"].default_value = (1.0, 0.05, 0.03, 1)
    b.inputs["Emission Strength"].default_value = 0.6
    return m


def set_markers(arm, pts, name):
    old = bpy.data.objects.get(name)
    if old:
        me = old.data
        bpy.data.objects.remove(old)
        bpy.data.meshes.remove(me)
    if not pts:
        return
    bm = bmesh.new()
    for p in pts:
        bmesh.ops.create_icosphere(bm, subdivisions=2, radius=0.018, matrix=Matrix.Translation(Vector(p)))
    me = bpy.data.meshes.new(name)
    bm.to_mesh(me)
    bm.free()
    for poly in me.polygons:
        poly.use_smooth = True
    me.materials.append(marker_material())
    ob = bpy.data.objects.new(name, me)
    bpy.context.scene.collection.objects.link(ob)
    ob.parent = arm
    ob.visible_shadow = False


# --------------------------------------------------------------------------------------------------

def main():
    args = parse_args()
    args.out = os.path.abspath(args.out)
    t_start = time.time()
    if os.path.abspath(bpy.data.filepath or "") != os.path.abspath(args.blend):
        bpy.ops.wm.open_mainfile(filepath=args.blend)
    with open(args.rig, encoding="utf-8") as f:
        rig = json.load(f)
    setup_render(args)
    src = char_collection()
    src_arm = [o for o in src.objects if o.type == "ARMATURE"][0]
    single = args.camera in ("single",) or args.only_afterflow
    insts = []
    if single:
        insts.append(("afterflow", src_arm, 0.0))
    else:
        coll_b, arm_b = duplicate_character(src, "Character_B")
        insts.append(("standard", src_arm, -SPACING / 2))
        insts.append(("afterflow", arm_b, SPACING / 2))
    for key, arm, x in insts:
        arm.location = (x, 0.0, 0.0)
        arm.rotation_euler = (0, 0, math.radians(YAW_DEG))
    build_studio()
    cam = make_camera(args.camera, len(insts))
    if not args.no_labels and not single and args.camera not in ("face", "side"):
        side = -1.0 if args.camera == "back" else 1.0   # seen from behind, the standard rig is on the right
        add_label(cam, LABELS[0], -0.25 * side, (0.30, 0.31, 0.33))
        add_label(cam, LABELS[1], 0.25 * side, (0.08, 0.08, 0.09), accent=True)
    os.makedirs(args.out, exist_ok=True)
    sc = bpy.context.scene

    for o in bpy.data.objects:   # as build_character.py sets them now (older blends had even offset)
        for m in getattr(o, "modifiers", []):
            if m.type == "SOLIDIFY":
                m.use_even_offset = False
                m.use_quality_normals = True
    heavy = [m for o in bpy.data.objects for m in getattr(o, "modifiers", []) if m.type in ("NODES", "SUBSURF", "SOLIDIFY")]
    for m in heavy:
        m.show_viewport = False
    if args.test_pose:
        for key, arm, x in insts:
            if args.test_pose == "run":
                inside = run_pose(arm, rig, push_out=(key == "afterflow"))
            else:
                for pb in arm.pose.bones:
                    pb.matrix_basis = Matrix.Identity(4)
                inside = []
            # round-trip through the Godot format to exercise the same path as real frames
            snap = pose_snapshot(arm)
            poses = {n: godot_to_blender(blender_to_godot(M)) for n, M in snap.items()}
            apply_pose(arm, poses)
            set_markers(arm, inside, "Inside_" + key)
        for m in heavy:
            m.show_viewport = True
        bpy.context.view_layer.update()
        sc.render.filepath = os.path.join(args.out, args.name or f"test_{args.test_pose}_{args.camera}.png")
        t0 = time.time()
        bpy.ops.render.render(write_still=True)
        log(f"wrote {sc.render.filepath} in {time.time() - t0:.1f}s (total {time.time() - t_start:.1f}s)")
        return

    with open(args.frames, encoding="utf-8") as f:
        fr = json.load(f)
    names = fr["bones"]
    frames = fr["frames"]
    if args.still is not None:
        frames = [min(frames, key=lambda q: abs(q["t"] - args.still))]
    else:
        if args.t0 is not None:
            frames = [q for q in frames if q["t"] >= args.t0 - 1e-6]
        if args.t1 is not None:
            frames = [q for q in frames if q["t"] <= args.t1 + 1e-6]
        frames = frames[::max(1, args.step)]
    times = []
    for i, q in enumerate(frames):
        if args.skip_existing and args.still is None and os.path.exists(
                os.path.join(args.out, f"frame_{i + args.index_offset:05d}.png")):
            continue
        for key, arm, x in insts:
            mats = q["poses"].get(key)
            if mats is None:
                continue
            apply_pose(arm, {n: godot_to_blender(m) for n, m in zip(names, mats)})
            pts = [Vector((p[0], -p[2], p[1])) for p in q.get("inside", {}).get(key, [])]
            set_markers(arm, pts, "Inside_" + key)
        bpy.context.view_layer.update()
        if args.still is not None:
            fn = args.name or f"still_{q['t']:.2f}.png"
        else:
            fn = f"frame_{i + args.index_offset:05d}.png"
        sc.render.filepath = os.path.join(args.out, fn)
        t0 = time.time()
        bpy.ops.render.render(write_still=True)
        times.append(time.time() - t0)
        log(f"{fn} t={q['t']:.3f} {times[-1]:.1f}s")
    if times:
        log(f"{len(times)} frames, mean {sum(times) / len(times):.1f}s per frame")


if __name__ == "__main__":
    main()
