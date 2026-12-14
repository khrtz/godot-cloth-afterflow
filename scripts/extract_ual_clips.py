"""Extracts the body motion of a few clips of Quaternius' Universal Animation Library (CC0) into a small
JSON file the measuring harness retargets onto the figure (bench/character.gd).

    blender -b --python scripts/extract_ual_clips.py -- --glb <UAL1_Standard.glb> --out bench/ual_clips.json

UAL1_Standard.glb is the free "Universal Animation Library [Standard]" from https://quaternius.com
(CC0 1.0). It is not kept in this repository; only the sampled rotations are.

For every clip and every sample (30 per second) and every body bone, the file holds the bone's rotation
relative to its own rest orientation, in the figure's frame (Godot axes: +Y up, the figure faces +Z):
    delta = R_global(t) * R_global_rest^-1
and the pelvis position relative to its rest position (metres). It also holds each bone's rest
direction (head to tail), so the harness can first align the figure's rest pose to the library's
(the library rests in a T-pose, the figure in an A-pose) before applying the deltas.
Runs in the background (-b): no window.
"""
import json
import sys

import bpy
from mathutils import Matrix, Vector

argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []


def arg(name, default=None):
    return argv[argv.index(name) + 1] if name in argv else default


GLB = arg("--glb")
OUT = arg("--out", "bench/ual_clips.json")
RATE = 30.0
CLIPS = ["Idle_Loop", "Walk_Loop", "Jog_Fwd_Loop", "Sprint_Loop", "Jump_Start", "Jump_Loop", "Jump_Land",
         "Crouch_Idle_Loop", "Sword_Idle"]
BONES = ["pelvis", "spine_01", "spine_02", "spine_03", "neck_01", "Head", "clavicle_l", "upperarm_l",
         "lowerarm_l", "hand_l", "clavicle_r", "upperarm_r", "lowerarm_r", "hand_r", "thigh_l", "calf_l",
         "foot_l", "ball_l", "thigh_r", "calf_r", "foot_r", "ball_r"]

# Blender (Z up, the figure faces -Y) -> Godot (Y up, faces +Z): (x, y, z) -> (x, z, -y)
B2G = Matrix(((1, 0, 0), (0, 0, 1), (0, -1, 0)))


def g_rot(m3):
    return (B2G @ m3 @ B2G.transposed()).to_quaternion()


def g_vec(v):
    w = B2G @ Vector(v)
    return [round(w.x, 5), round(w.y, 5), round(w.z, 5)]


def q4(q):
    return [round(q.x, 5), round(q.y, 5), round(q.z, 5), round(q.w, 5)]


bpy.ops.wm.read_factory_settings(use_empty=True)
bpy.ops.import_scene.gltf(filepath=GLB)
arm = next(o for o in bpy.data.objects if o.type == "ARMATURE")
scene = bpy.context.scene
fps = scene.render.fps / scene.render.fps_base
aw = arm.matrix_world.to_3x3()

rest = {}
for name in BONES:
    b = arm.data.bones[name]
    m = aw @ b.matrix_local.to_3x3()
    rest[name] = {
        "dir": g_vec((aw @ (b.tail_local - b.head_local)).normalized()),
        "head": g_vec(arm.matrix_world @ b.head_local),
        "rot": m.normalized(),
    }

out = {"source": "Quaternius Universal Animation Library [Standard] (UAL1_Standard.glb), CC0 1.0, https://quaternius.com",
       "axes": "Godot: +Y up, the figure faces +Z", "rate": RATE,
       "rest": {n: {"dir": rest[n]["dir"], "head": rest[n]["head"]} for n in BONES}, "clips": {}}
arm.animation_data_create()
for clip in CLIPS:
    act = bpy.data.actions.get(clip)
    if act is None:
        print("missing clip", clip)
        continue
    arm.animation_data.action = act
    f0, f1 = act.frame_range
    length = (f1 - f0) / fps
    n = max(2, int(round(length * RATE)) + 1)
    frames = []
    for i in range(n):
        t = min(length, i / RATE)
        scene.frame_set(int(f0 + t * fps), subframe=(f0 + t * fps) % 1.0)
        rec = {}
        for name in BONES:
            pb = arm.pose.bones[name]
            m = (aw @ pb.matrix.to_3x3()).normalized()
            d = g_rot(m @ rest[name]["rot"].inverted())
            rec[name] = q4(d)
        p = arm.matrix_world @ arm.pose.bones["pelvis"].head
        rec["pelvis_pos"] = [round(a - b, 5) for a, b in zip(g_vec(p), rest["pelvis"]["head"])]
        frames.append(rec)
    out["clips"][clip] = {"length": round(length, 5), "frames": frames}
    print(clip, "length %.3f s, %d samples" % (length, n))

with open(OUT, "w") as f:
    json.dump(out, f, separators=(",", ":"))
print("wrote", OUT)
