"""Build the README demo character for Afterflow (Blender, background only).

What it makes
-------------
* A young adult woman generated with MPFB 2 (MakeHuman for Blender, CC0 output), dressed as a light
  fantasy swordswoman: CC0 MakeHuman assets for the inner bodysuit, the leather bodice and the boots,
  plus procedural meshes made here for the pleated skirt, the belt and the cape.
* Strand hair (Blender hair curves) traced from the CC0 MakeHuman "long01" hair cards. The cards stay in
  the file as an invisible driver mesh: they are skinned to the head and the hair chain bones, and a
  Geometry Nodes modifier moves the strands with them.
* Chain bones for the skirt, the back hair and the cape. The swinging parts are weighted only to their
  chain bones plus one anchor bone (pelvis for the skirt top, spine_03 for the cape shoulders, head for the
  hair roots). Leg bones get zero weight on them; the script checks this and prints the numbers.
* ``character_rig.json``: all bones in Godot axes, roles, chains and collision volumes measured from the
  dressed body (see ``measure_volumes``).

Run
---
MPFB 2 must be installed as an extension in a Blender user folder and the CC0 asset packs must be
unpacked in its user data (``fetch_assets.py`` does both, without touching your normal Blender profile)::

    set BLENDER_USER_RESOURCES=<cache>/blender_user
    blender -b --python scripts/character/build_character.py -- \
        --out-blend out/character/character.blend --rig-json bench/character_rig.json

Options: ``--strands N`` (child strands, default 60000), ``--seed N``, ``--quick`` (skip the strands, for
fast look checks), ``--fitted-volumes <rig.json>`` (keep the leg volumes ``fit_colliders.py`` refitted in an
earlier rig: the chain joints are cleared of them), ``--skirt-drivers <rig.json>`` (the skirt reference's
driver shapes ``fit_drivers.py`` fitted into the skin, its ``skirt_drivers``: the rig keeps them. The
skirt is still cut round the solver's volumes of the driver names, which hold them in the standing pose).

Axes
----
Blender: +Z up, the character faces -Y, her left is +X. Godot (JSON): +Y up, faces +Z, left is +X.
Godot (x, y, z) = Blender (x, z, -y). Bone bases get the same change of basis, so a bone's local axes
(+Y from head to tail) are the same numbers in both.

Volumes
-------
Measured on the rest pose of the tight layers (body skin, bodysuit, bodice, boots; never the skirt, cape
or hair). Each vertex belongs to the bone with its largest skin weight. For a limb capsule the vertices
of that bone are moved into the bone's local frame and cut into 1.5 cm slabs along local +Y between 10 %
and 90 % of the bone length. Each slab gives a centre (mean x, z) and a radius (90th percentile of the
distance to that centre). ``a`` and ``b`` lie on a straight line fitted through the slab centres at the
two ends of the range, ``radius`` is the 70th percentile of the slab radii, ``radius_a``/``radius_b`` are
the radii fitted at the two ends (for tapered shapes, optional). Spheres use the centre of the selected
vertices and the 90th percentile distance. The hips capsule runs left-right through the widest part of
the buttocks with the half depth (95th percentile) as radius; the torso capsule runs from waist to chest
with the front-back half depth as radius (so the hair and cape stay outside the back).
"""

import bpy
import bmesh
import json
import math
import os
import sys
import time
import addon_utils
import numpy as np
from mathutils import Matrix, Vector, Quaternion
from mathutils.bvhtree import BVHTree

# --------------------------------------------------------------------------------------------------
# settings

CHAR_NAME = "Heroine"

PHENOTYPE = dict(gender=0.0, age=0.40, muscle=0.62, weight=0.40, proportions=0.9, height=0.66,
                 cupsize=0.42, firmness=0.6, race=dict(asian=0.45, caucasian=0.55, african=0.0))

# MakeHuman face/body targets (value 0..1). Chosen to soften the stock MakeHuman face.
TARGETS = {
    "l-eye-scale-incr": 0.36, "r-eye-scale-incr": 0.36,
    "l-eye-height2-incr": 0.25, "r-eye-height2-incr": 0.25,
    "l-eye-corner1-up": 0.25, "r-eye-corner1-up": 0.25,
    "l-eye-bag-decr": 0.5, "r-eye-bag-decr": 0.5,
    "nose-scale-horiz-decr": 0.30, "nose-scale-vert-decr": 0.15, "nose-point-width-decr": 0.35,
    "nose-flaring-decr": 0.35, "nose-volume-decr": 0.25, "nose-point-up": 0.15,
    "mouth-scale-horiz-decr": 0.10, "mouth-upperlip-volume-incr": 0.25, "mouth-lowerlip-volume-incr": 0.30,
    "mouth-cupidsbow-incr": 0.35, "mouth-angles-up": 0.28,
    "chin-width-decr": 0.45, "chin-prominent-incr": 0.15, "chin-height-decr": 0.10,
    "l-cheek-bones-incr": 0.20, "r-cheek-bones-incr": 0.20, "l-cheek-volume-decr": 0.25, "r-cheek-volume-decr": 0.25,
    "head-oval": 0.45, "head-fat-decr": 0.35, "head-scale-horiz-decr": 0.12,
    "neck-scale-horiz-decr": 0.15, "measure-neck-height-incr": 0.20,
    "measure-waist-circ-decr": 0.25, "measure-shoulder-dist-decr": 0.10,
}

ASSETS = dict(
    eyes="high-poly.mhclo",
    eyebrows="mindfront_eyebrows_09.mhclo",
    eyelashes="mindfront_eyelashes_01.mhclo",
    hair="long01.mhclo",
    skin="toigo_light_skin_with_natural_makeup.mhmat",
    clothes=["culturalibre_heroine_suit_1.mhclo", "toigo_bodice-style_top.mhclo",
             "grinsegold_female_pirate_boots.mhclo"],
)

RIG = "game_engine"
ARM_DOWN_DEG = 14.0          # arm angle from vertical, baked into the rest pose
ARM_FORWARD_DEG = 6.0

# the skirt is a cloth mesh in the bench rig: a lattice of 30 columns x 10 rows of bones (row 0 on the
# belt, row 9 on the hem), one bone per cloth particle. The spacing follows the sag of a straight edge
# over a round leg (docs/DESIGN.md, 3): an edge of length c between two points on a leg of radius r cuts
# c^2 / 8r into it, so 5 mm over a 10 cm thigh takes c <= sqrt(8 r 5 mm) = 6.3 cm. The columns are spaced
# evenly along the hem (the hem cut clear of the standing legs is about 2.0 m round: 30 columns, 6.6 cm, a
# sag of 5.4 mm over a 10 cm thigh, which the reference's margin takes in; spaced by angle they would vary with the oval hem), the rows evenly down the 0.56 m columns (6.2 cm)
SKIRT_COLUMNS, SKIRT_SEGMENTS = 30, 9
SKIRT_CLEAR = 0.025          # rest joints this far outside the shapes the skirt's reference is built round
                             # (its margin: 15 mm particle radius + up to 5 mm sag)
SKIRT_STAND_SLACK = 0.004    # more than SKIRT_CLEAR round the standing legs: the radius is smoothed after
SKIRT_LEAF = 0.012           # the hem row's bones point this far on down (Godot needs no tails; Blender does)
# the waistband above the hip bones: with the roots (fixed to the pelvis) lower, a thigh lifted in a
# sprint or a jump reaches them (measured over the course: 9 cm higher keeps them out of the thigh
# volumes in the run and the jump; a deep crouch still presses the thigh against the belly)
SKIRT_RAISE = 0.09
THIGH_TOP = 0.45             # the thigh volume starts this far down the bone; above it the hips volume
HAIR_COLUMNS, HAIR_SEGMENTS = 9, 6
CAPE_COLUMNS, CAPE_SEGMENTS = 9, 6
SKIRT_LAYER_GAP = 0.03       # cape over skirt: extra room over the skirt's chain joints
CAPE_SURFACE = {}            # set by build_cape for build_hair (not written to the rig JSON)
HAIR_LAYER_GAP = 0.035       # hair over cape: the solver keeps the hair this far off the cape's chains
CAPE_SPAN_DEG = 64.0         # chains stay behind the arms (an edge chain over the arm fights the arm swing)
CAPE_FADE_DEG = (80.0, 106.0)  # past the chains the cloth follows the outer chain, then fades to spine_03 over the shoulder

LEG_BONES = {"thigh_l", "thigh_r", "calf_l", "calf_r", "foot_l", "foot_r", "ball_l", "ball_r"}
ARM_PREFIX = ("upperarm", "lowerarm", "hand", "thumb", "index", "middle", "ring", "pinky")

# Godot (x, y, z) = Blender (x, z, -y)
C3 = Matrix(((1, 0, 0), (0, 0, 1), (0, -1, 0)))
C4 = C3.to_4x4()


def log(*a):
    print("[build]", *a, flush=True)


def parse_args():
    import argparse
    argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
    p = argparse.ArgumentParser()
    p.add_argument("--out-blend", required=True)
    p.add_argument("--rig-json", required=True)
    p.add_argument("--strands", type=int, default=60000)
    p.add_argument("--seed", type=int, default=7)
    p.add_argument("--quick", action="store_true")
    p.add_argument("--fitted-volumes", help="a rig JSON whose leg volumes (fit_colliders.py) replace the measured ones")
    p.add_argument("--skirt-drivers", help="a rig JSON whose skirt_drivers (fit_drivers.py) are the reference's shapes")
    return p.parse_args(argv)


# --------------------------------------------------------------------------------------------------
# small helpers

def override(ob):
    bpy.context.view_layer.objects.active = ob
    for o in bpy.context.view_layer.objects:
        o.select_set(o == ob)
    return bpy.context.temp_override(object=ob, active_object=ob, selected_objects=[ob],
                                     selected_editable_objects=[ob])


def set_mode(ob, mode):
    bpy.context.view_layer.objects.active = ob
    ob.select_set(True)
    with bpy.context.temp_override(object=ob, active_object=ob):
        bpy.ops.object.mode_set(mode=mode)


def smoothstep(e0, e1, x):
    t = np.clip((x - e0) / (e1 - e0), 0.0, 1.0)
    return t * t * (3 - 2 * t)


def circ_smooth(a, k):
    if k <= 0:
        return a
    out = np.zeros_like(a)
    w = 0.0
    for o in range(-k, k + 1):
        g = math.exp(-0.5 * (o / max(k / 2.0, 1e-6)) ** 2)
        out += g * np.roll(a, o)
        w += g
    return out / w


def resample_polyline(pts, n):
    """Resample a polyline (M,3) to n points equally spaced by arc length."""
    pts = np.asarray(pts, float)
    seg = np.linalg.norm(np.diff(pts, axis=0), axis=1)
    s = np.concatenate([[0.0], np.cumsum(seg)])
    t = np.linspace(0.0, s[-1], n)
    return np.stack([np.interp(t, s, pts[:, i]) for i in range(3)], axis=1), s[-1]


def hat_weights(s, n):
    """Weights for a chain of n bones at chain parameter s (segment units; s<0 is the anchor).
    Returns (anchor_weight, [w_0..w_{n-1}]) normalised. Bone k is centred at k+0.5, the anchor at -0.5."""
    w = [max(0.0, 1.0 - abs(s - (k + 0.5))) for k in range(n)]
    wa = max(0.0, 1.0 - abs(s + 0.5))
    if s >= n - 0.5:
        w[n - 1] = 1.0
    if s <= -0.5:
        wa = 1.0
    tot = wa + sum(w)
    return wa / tot, [x / tot for x in w]


# --------------------------------------------------------------------------------------------------
# MPFB

def import_mpfb():
    mod = None
    for m in addon_utils.modules():
        if m.__name__.endswith(".mpfb") or m.__name__ == "mpfb":
            mod = m.__name__
    if mod is None:
        raise RuntimeError("MPFB extension not found. Set BLENDER_USER_RESOURCES to the folder fetch_assets.py made.")
    addon_utils.enable(mod, default_set=False)
    hs = __import__(mod + ".services.humanservice", fromlist=["HumanService"])
    ver = None
    for m in addon_utils.modules():
        if m.__name__ == mod:
            ver = ".".join(str(x) for x in m.bl_info.get("version", ()))
    return hs.HumanService, mod, ver


def build_human(HumanService):
    for o in list(bpy.data.objects):
        bpy.data.objects.remove(o)
    hi = HumanService._create_default_human_info_dict()
    hi["name"] = CHAR_NAME
    hi["phenotype"].update({k: v for k, v in PHENOTYPE.items() if k != "race"})
    hi["phenotype"]["race"] = dict(PHENOTYPE["race"])
    hi["targets"] = [{"target": k, "value": v} for k, v in TARGETS.items()]
    hi["rig"] = RIG
    hi["eyes"] = ASSETS["eyes"]
    hi["eyebrows"] = ASSETS["eyebrows"]
    hi["eyelashes"] = ASSETS["eyelashes"]
    hi["hair"] = ASSETS["hair"]
    hi["clothes"] = list(ASSETS["clothes"])
    hi["skin_mhmat"] = ASSETS["skin"]
    hi["skin_material_type"] = "ENHANCED_SSS"
    hi["eyes_material_type"] = "PROCEDURAL_EYES"
    hi["eyes_material_settings"] = {
        "IrisMajorColor": [0.20, 0.13, 0.07, 1.0], "IrisMinorColor": [0.07, 0.045, 0.025, 1.0],
        "IrisSection4Color": [0.03, 0.025, 0.02, 1.0], "PupilSize": 0.32, "IrisToEyeWhiteRelation": 0.41,
        "EyeWhiteColor": [0.86, 0.84, 0.82, 1.0],
    }
    s = HumanService.get_default_deserialization_settings()
    s["subdiv_levels"] = 0
    basemesh = HumanService.deserialize_from_dict(hi, s)
    return basemesh


def find_parts(arm):
    parts = {}
    for o in arm.children:
        n = o.name
        if o.type != "MESH":
            continue
        if n.endswith(".body") or n == CHAR_NAME + ".body":
            parts["body"] = o
        elif "high-poly" in n:
            parts["eyes"] = o
        elif "eyebrows" in n:
            parts["eyebrows"] = o
        elif "eyelashes" in n:
            parts["eyelashes"] = o
        elif "long01" in n:
            parts["hair_cards"] = o
        elif "heroine_suit" in n:
            parts["suit"] = o
        elif "bodice" in n:
            parts["bodice"] = o
        elif "boots" in n:
            parts["boots"] = o
        else:
            parts.setdefault("other", []).append(o)
    return parts


def open_neckline(arm, body, suit):
    """Cut the bodysuit's turtleneck down to the base of the neck and keep the body's neck skin."""
    z_cut = float(arm.data.bones["neck_01"].head_local.z) + 0.012
    bm = bmesh.new()
    bm.from_mesh(suit.data)
    loc = suit.matrix_world.inverted() @ Vector((0, 0, z_cut))
    geom = bm.verts[:] + bm.edges[:] + bm.faces[:]
    bmesh.ops.bisect_plane(bm, geom=geom, plane_co=loc, plane_no=(0, 0, 1), clear_outer=True)
    bm.to_mesh(suit.data)
    bm.free()
    for m in body.modifiers:
        if m.type == "MASK" and m.vertex_group.startswith("Delete.") and "suit" in m.vertex_group:
            g = body.vertex_groups.get(m.vertex_group)
            if g:
                idx = [v.index for v in body.data.vertices if (body.matrix_world @ v.co).z > z_cut - 0.02
                       and abs((body.matrix_world @ v.co).x) < 0.11]
                g.remove(idx)
    return z_cut


def bake_rest(arm, meshes):
    """Apply shape keys and masks, lower the arms, and make that pose the rest pose."""
    for ob in meshes:
        if ob.data.shape_keys:
            with override(ob):
                bpy.ops.object.shape_key_remove(all=True, apply_mix=True)
        for m in list(ob.modifiers):
            if m.type == "MASK":
                with override(ob):
                    bpy.ops.object.modifier_apply(modifier=m.name)
            elif m.type not in ("ARMATURE",):
                ob.modifiers.remove(m)

    # arms down
    pbs = arm.pose.bones
    bpy.context.view_layer.update()

    def rotate_about_head(pb, q):
        h = pb.head.copy()
        pb.matrix = Matrix.Translation(h) @ q.to_matrix().to_4x4() @ Matrix.Translation(-h) @ pb.matrix
        bpy.context.view_layer.update()

    for side in ("l", "r"):
        pb = pbs["upperarm_" + side]
        d = (pb.tail - pb.head).normalized()
        hz = Vector((d.x, d.y, 0.0)).normalized()
        el = math.radians(ARM_DOWN_DEG)
        t = (hz * math.sin(el) + Vector((0, 0, -1)) * math.cos(el))
        t = (t + Vector((0, -math.tan(math.radians(ARM_FORWARD_DEG)), 0))).normalized()
        rotate_about_head(pb, d.rotation_difference(t))
        pb2 = pbs["lowerarm_" + side]
        d2 = (pb2.tail - pb2.head).normalized()
        t2 = (d2 + Vector((0, -math.tan(math.radians(14)), 0))).normalized()
        rotate_about_head(pb2, d2.rotation_difference(t2))
        for i, a in ((2, 14), (3, 12)):
            pbt = pbs.get(f"thumb_0{i}_{side}")
            if pbt:
                pbt.rotation_mode = "QUATERNION"
                pbt.rotation_quaternion = Quaternion((1, 0, 0), math.radians(a))
        # relaxed fingers: small curl toward the palm (about each bone's local X)
        for f in ("index", "middle", "ring", "pinky"):
            for i, a in ((1, 8), (2, 14), (3, 10)):
                pbf = pbs.get(f"{f}_0{i}_{side}")
                if pbf:
                    pbf.rotation_mode = "QUATERNION"
                    pbf.rotation_quaternion = Quaternion((1, 0, 0), math.radians(a))
        bpy.context.view_layer.update()

    for ob in meshes:
        for m in list(ob.modifiers):
            if m.type == "ARMATURE":
                with override(ob):
                    bpy.ops.object.modifier_apply(modifier=m.name)
    set_mode(arm, "POSE")
    with bpy.context.temp_override(object=arm, active_object=arm):
        bpy.ops.pose.armature_apply(selected=False)
    set_mode(arm, "OBJECT")
    for ob in meshes:
        m = ob.modifiers.new("Armature", "ARMATURE")
        m.object = arm
        while ob.modifiers.find("Armature") > 0:
            ob.modifiers.move(ob.modifiers.find("Armature"), 0)


# --------------------------------------------------------------------------------------------------
# body sampling

class BodySample:
    """Rest positions (armature space == world) of the tight layers, with the dominant bone per vertex."""

    def __init__(self, obs):
        P, dom, src = [], [], []
        for ob in obs:
            names = {g.index: g.name for g in ob.vertex_groups}
            mw = ob.matrix_world
            for v in ob.data.vertices:
                best, bw = None, 0.0
                for g in v.groups:
                    if g.weight > bw and names.get(g.group) in BONE_NAMES:
                        best, bw = names[g.group], g.weight
                P.append(tuple(mw @ v.co))
                dom.append(best or "")
                src.append(ob.name)
        self.P = np.array(P)
        self.dom = np.array(dom)
        self.src = np.array(src)

    def mask(self, bones=None, exclude_arms=False):
        m = np.ones(len(self.P), bool)
        if bones is not None:
            m &= np.isin(self.dom, list(bones))
        if exclude_arms:
            m &= ~np.array([d.startswith(ARM_PREFIX) for d in self.dom])
        return m


BONE_NAMES = set()


def radial_max(P, cxy, z0, z1, nb):
    sel = (P[:, 2] >= z0) & (P[:, 2] <= z1)
    d = P[sel, :2] - cxy
    rmax = np.full(nb, np.nan)
    if len(d) == 0:
        return rmax
    ang = np.arctan2(d[:, 1], d[:, 0])
    r = np.hypot(d[:, 0], d[:, 1])
    b = (((ang + math.pi) / (2 * math.pi)) * nb).astype(int) % nb
    tmp = np.zeros(nb)
    np.maximum.at(tmp, b, r)
    cnt = np.bincount(b, minlength=nb)
    rmax[cnt > 0] = tmp[cnt > 0]
    return rmax


def fill_circular(a):
    a = a.copy()
    n = len(a)
    ok = ~np.isnan(a)
    if ok.sum() == 0:
        return np.zeros(n)
    idx = np.arange(n)
    xs = np.concatenate([idx[ok] - n, idx[ok], idx[ok] + n])
    ys = np.concatenate([a[ok]] * 3)
    a[~ok] = np.interp(idx[~ok], xs, ys)
    return a


def bin_angle(nb):
    """Angle (atan2 convention) at the centre of each radial_max bin."""
    return -math.pi + (np.arange(nb) + 0.5) * 2 * math.pi / nb


def convex_radius(r, ang):
    """The radius per angle of the convex hull of the outline r(ang) (round the origin)."""
    P = np.stack([r * np.cos(ang), r * np.sin(ang)], axis=1)
    order = np.lexsort((P[:, 1], P[:, 0]))
    pts = P[order]

    def half(seq):
        h = []
        for p in seq:
            while len(h) >= 2 and (h[-1][0] - h[-2][0]) * (p[1] - h[-2][1]) - (h[-1][1] - h[-2][1]) * (p[0] - h[-2][0]) <= 0:
                h.pop()
            h.append(p)
        return h
    hull = np.array(half(pts)[:-1] + half(pts[::-1])[:-1])  # counter-clockwise
    out = np.zeros(len(ang))
    for k, a in enumerate(ang):
        d = np.array([math.cos(a), math.sin(a)])
        best = 0.0
        for i in range(len(hull)):
            p, q = hull[i], hull[(i + 1) % len(hull)]
            e = q - p
            den = d[0] * e[1] - d[1] * e[0]
            if abs(den) < 1e-12:
                continue
            t = (p[0] * e[1] - p[1] * e[0]) / den  # the ray's length to the edge's line
            u = (p[0] * d[1] - p[1] * d[0]) / den  # where on the edge
            if t > 0.0 and -1e-9 <= u <= 1.0 + 1e-9:
                best = max(best, t)
        out[k] = best
    return out


def sample_circ(a, ang):
    nb = len(a)
    f = ((ang + math.pi) / (2 * math.pi)) * nb - 0.5
    i0 = np.floor(f).astype(int)
    t = f - i0
    return a[i0 % nb] * (1 - t) + a[(i0 + 1) % nb] * t


# --------------------------------------------------------------------------------------------------
# volumes

def to_local(bone, P):
    inv = np.array(bone.matrix_local.inverted())
    return P @ inv[:3, :3].T + inv[:3, 3]


def capsule_fit(bone, P, y0f=0.1, y1f=0.9, slab=0.015):
    L = bone.length
    Q = to_local(bone, P)
    y0, y1 = y0f * L, y1f * L
    cs, rs, ys = [], [], []
    for y in np.arange(y0, y1 + 1e-6, slab):
        s = Q[np.abs(Q[:, 1] - y) < slab * 0.5]
        if len(s) < 8:
            continue
        c = s[:, [0, 2]].mean(axis=0)
        r = np.percentile(np.hypot(s[:, 0] - c[0], s[:, 2] - c[1]), 90)
        cs.append(c)
        rs.append(r)
        ys.append(y)
    cs, rs, ys = np.array(cs), np.array(rs), np.array(ys)
    fx = np.polyfit(ys, cs[:, 0], 1)
    fz = np.polyfit(ys, cs[:, 1], 1)
    fr = np.polyfit(ys, rs, 1)
    a = [float(np.polyval(fx, y0)), float(y0), float(np.polyval(fz, y0))]
    b = [float(np.polyval(fx, y1)), float(y1), float(np.polyval(fz, y1))]
    return dict(shape="capsule", radius=float(np.percentile(rs, 70)), a=a, b=b,
                radius_a=float(np.polyval(fr, y0)), radius_b=float(np.polyval(fr, y1)))


def sphere_fit(bone, P, pct=90):
    Q = to_local(bone, P)
    c = 0.5 * (Q.min(axis=0) + Q.max(axis=0))
    r = np.percentile(np.linalg.norm(Q - c, axis=1), pct)
    return dict(shape="sphere", radius=float(r), center=[float(x) for x in c])


def r3(v):
    return [round(float(x), 4) for x in v]


def measure_volumes(arm, bs):
    B = arm.data.bones
    vols = []

    def add(name, bone, d):
        d = dict(name=name, bone=bone, **d)
        for k in ("a", "b", "center"):
            if k in d:
                d[k] = r3(d[k])
        for k in ("radius", "radius_a", "radius_b"):
            if k in d:
                d[k] = round(float(d[k]), 4)
        vols.append(d)

    for side in ("l", "r"):
        P = bs.P[bs.mask({"thigh_" + side})]
        add("thigh_" + side, "thigh_" + side, capsule_fit(B["thigh_" + side], P, THIGH_TOP, 0.92))
        P = bs.P[bs.mask({"calf_" + side})]
        add("shin_" + side, "calf_" + side, capsule_fit(B["calf_" + side], P, 0.08, 0.88))
        knee = np.array(B["calf_" + side].head_local)
        m = bs.mask({"thigh_" + side, "calf_" + side})
        P = bs.P[m]
        P = P[np.abs(P[:, 2] - knee[2]) < 0.035]
        add("knee_" + side, "calf_" + side, sphere_fit(B["calf_" + side], P, 92))
        P = bs.P[bs.mask({"upperarm_" + side})]
        add("upperarm_" + side, "upperarm_" + side, capsule_fit(B["upperarm_" + side], P))
        P = bs.P[bs.mask({"lowerarm_" + side})]
        add("forearm_" + side, "lowerarm_" + side, capsule_fit(B["lowerarm_" + side], P))

    # hips: left-right capsule through the widest buttock slab
    pel = B["pelvis"]
    crotch_z = float(min(B["thigh_l"].head_local.z, B["thigh_r"].head_local.z)) - 0.06
    top_z = float(pel.head_local.z) + 0.04
    m = bs.mask({"pelvis", "thigh_l", "thigh_r", "spine_01"})
    P = bs.P[m]
    P = P[(P[:, 2] > crotch_z) & (P[:, 2] < top_z)]
    best = None
    for z in np.arange(crotch_z + 0.02, top_z - 0.01, 0.01):
        s = P[np.abs(P[:, 2] - z) < 0.006]
        if len(s) < 20:
            continue
        depth = np.percentile(s[:, 1], 98) - np.percentile(s[:, 1], 2)
        if best is None or depth > best[0]:
            best = (depth, z, s)
    depth, z, s = best
    yc = 0.5 * (np.percentile(s[:, 1], 98) + np.percentile(s[:, 1], 2))
    r = 0.5 * depth
    half_w = 0.5 * (np.percentile(s[:, 0], 99) - np.percentile(s[:, 0], 1))
    xc = 0.5 * (np.percentile(s[:, 0], 99) + np.percentile(s[:, 0], 1))
    aw = np.array([[xc + max(half_w - r, 0.01), yc, z], [xc - max(half_w - r, 0.01), yc, z]])
    loc = to_local(pel, aw)
    add("hips", "pelvis", dict(shape="capsule", radius=r, a=loc[0], b=loc[1]))

    # waist: left-right capsule round the belt line (the belt and the skirt's waistband sit on it; a
    # cape layer over them, so the bending back does not push the cape through the belt)
    zw0 = float(B["spine_01"].head_local.z) - 0.01
    m = bs.mask({"pelvis", "spine_01"})
    P = bs.P[m]
    s = P[(P[:, 2] > zw0) & (P[:, 2] < zw0 + 0.06)]
    lo, hi = np.percentile(s[:, 1], 2), np.percentile(s[:, 1], 98)
    r = 0.5 * (hi - lo) + 0.012
    half_w = 0.5 * (np.percentile(s[:, 0], 99) - np.percentile(s[:, 0], 1)) + 0.012
    aw = np.array([[max(half_w - r, 0.01), 0.5 * (lo + hi), zw0 + 0.03], [-max(half_w - r, 0.01), 0.5 * (lo + hi), zw0 + 0.03]])
    loc = to_local(pel, aw)
    add("waist", "pelvis", dict(shape="capsule", radius=r, a=loc[0], b=loc[1]))

    # torso: waist -> chest, radius = front-back half depth
    sp = B["spine_02"]
    m = bs.mask({"spine_01", "spine_02", "spine_03"}, exclude_arms=True)
    P = bs.P[m]
    z_w = float(B["spine_01"].head_local.z) + 0.03
    z_c = float(B["spine_03"].tail_local.z) - 0.06
    rows = []
    for z in np.linspace(z_w, z_c, 8):
        s = P[np.abs(P[:, 2] - z) < 0.008]
        if len(s) < 20:
            continue
        lo, hi = np.percentile(s[:, 1], 2), np.percentile(s[:, 1], 98)
        rows.append((z, np.median(s[:, 0]), 0.5 * (lo + hi), 0.5 * (hi - lo)))
    rows = np.array(rows)
    aw = np.array([[rows[0, 1], rows[0, 2], rows[0, 0]], [rows[-1, 1], rows[-1, 2], rows[-1, 0]]])
    loc = to_local(sp, aw)
    add("torso", "spine_02", dict(shape="capsule", radius=float(np.percentile(rows[:, 3], 80)), a=loc[0], b=loc[1]))

    # flanks: the torso is wider than deep; one capsule per side, as deep as the torso, out to its
    # width (the ribs and the bodice under a cape that wraps round the sides)
    fl = []
    for z in np.linspace(z_w, z_c, 8):
        s = P[np.abs(P[:, 2] - z) < 0.008]
        if len(s) < 20:
            continue
        lo, hi = np.percentile(s[:, 1], 2), np.percentile(s[:, 1], 98)
        fl.append((z, np.percentile(s[:, 0], 98), np.percentile(s[:, 0], 2), 0.5 * (lo + hi), 0.5 * (hi - lo)))
    fl = np.array(fl)
    r_f = float(np.percentile(fl[:, 4], 50)) * 0.9
    for side, col in (("l", 1), ("r", 2)):
        sgn = 1.0 if side == "l" else -1.0
        xs = fl[:, col] - sgn * r_f
        aw = np.array([[xs[0], fl[0, 3], fl[0, 0]], [xs[-1], fl[-1, 3], fl[-1, 0]]])
        loc = to_local(sp, aw)
        add("flank_" + side, "spine_02", dict(shape="capsule", radius=r_f, a=loc[0], b=loc[1]))

    # shoulders: left-right capsule across the shoulder blades (extra, for cape and hair)
    sp3 = B["spine_03"]
    m = bs.mask({"spine_03", "clavicle_l", "clavicle_r"})
    P = bs.P[m]
    zs = float(B["upperarm_l"].head_local.z) - 0.03
    s = P[np.abs(P[:, 2] - zs) < 0.01]
    lo, hi = np.percentile(s[:, 1], 2), np.percentile(s[:, 1], 98)
    r = 0.5 * (hi - lo)
    xw = float(B["upperarm_l"].head_local.x) - 0.01
    aw = np.array([[xw - r * 0.5, 0.5 * (lo + hi), zs], [-xw + r * 0.5, 0.5 * (lo + hi), zs]])
    add("shoulders", "spine_03", dict(shape="capsule", radius=r, a=to_local(sp3, aw)[0], b=to_local(sp3, aw)[1]))

    P = bs.P[bs.mask({"neck_01"}) & (bs.src == bs.body_name)]
    if len(P) < 30:
        P = bs.P[bs.mask({"neck_01"})]
    add("neck", "neck_01", capsule_fit(B["neck_01"], P, 0.05, 0.95, 0.01))
    P = bs.P[bs.mask({"head"}) & (bs.src == bs.body_name)]
    P = P[P[:, 2] > float(B["head"].head_local.z) + 0.05]          # cranium and upper face, not the jaw
    add("head", "head", sphere_fit(B["head"], P, 85))
    return vols


# --------------------------------------------------------------------------------------------------
# chain bones

VOLUMES_WORLD = []
VOLUMES = []                 # the volume definitions VOLUMES_WORLD was made from (same order)
SKIRT_DRIVER_VOLUMES = []    # the skirt reference's driver shapes (volume definitions; docs/DESIGN.md 2)


def volumes_world(arm, vols):
    """(kind, a, b, (radius at a, radius at b), name): tapered capsules as the solver sees them."""
    out = []
    for v in vols:
        M = arm.data.bones[v["bone"]].matrix_local
        if v["shape"] == "capsule":
            rr = (v.get("radius_a", v["radius"]), v.get("radius_b", v["radius"]))
            out.append(("c", np.array(M @ Vector(v["a"])), np.array(M @ Vector(v["b"])), rr, v["name"]))
        else:
            out.append(("s", np.array(M @ Vector(v["center"])), None, (v["radius"], v["radius"]), v["name"]))
    return out


def vol_dist(p, v):
    kind, a, b, rr, _ = v
    if kind == "s":
        return float(np.linalg.norm(p - a)) - rr[0]
    ab = b - a
    t = float(np.clip(np.dot(p - a, ab) / max(np.dot(ab, ab), 1e-12), 0.0, 1.0))
    return float(np.linalg.norm(p - (a + ab * t))) - (rr[0] + (rr[1] - rr[0]) * t)


# the volumes each group collides with in the bench rig (bench/setups.gd GROUP_VOLUMES)
GROUP_VOLUMES = {
    "skirt": {"thigh_l", "thigh_r", "shin_l", "shin_r", "knee_l", "knee_r", "hips", "waist", "torso"},
    "hair": {"torso", "flank_l", "flank_r", "shoulders", "neck", "upperarm_l", "upperarm_r"},
    "cape": {"torso", "flank_l", "flank_r", "shoulders", "waist", "hips", "thigh_l", "thigh_r", "shin_l", "shin_r",
             "upperarm_l", "upperarm_r", "forearm_l", "forearm_r"},
}


# the shapes the skirt's reference is built round (docs/DESIGN.md 2; tests/core/gen_figure_data.py SKIRT_DRIVERS):
# these volumes, or the pieces fit_drivers.py fitted for them (named <volume>, <volume>.1, ...)
SKIRT_DRIVERS = ("thigh_l", "thigh_r", "shin_l", "shin_r", "knee_l", "knee_r", "hips", "waist", "torso")
STAND_CLIP = "Idle_Loop"     # the course's standing pose (tests/core/course.h, bench/course.gd)
REPO = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", ".."))


def q_mul(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return np.array([aw * bx + ax * bw + ay * bz - az * by, aw * by - ax * bz + ay * bw + az * bx,
                     aw * bz + ax * by - ay * bx + az * bw, aw * bw - ax * bx - ay * by - az * bz])


def q_inv(q):
    return np.array([-q[0], -q[1], -q[2], q[3]]) / float(np.dot(q, q))


def q_rot(q, v):
    """v (..., 3) turned by the unit quaternion q (x, y, z, w)."""
    u, w = np.asarray(q[:3]), float(q[3])
    v = np.asarray(v, float)
    t = 2.0 * np.cross(u, v)
    return v + w * t + np.cross(u, t)


def q_between(a, b):
    a = np.asarray(a, float) / np.linalg.norm(a)
    b = np.asarray(b, float) / np.linalg.norm(b)
    c, d = np.cross(a, b), float(np.dot(a, b))
    if d < -0.999999:
        p = np.cross(a, (1.0, 0.0, 0.0) if abs(a[0]) < 0.9 else (0.0, 1.0, 0.0))
        return np.array([*(p / np.linalg.norm(p)), 0.0])
    q = np.array([*c, 1.0 + d])
    return q / np.linalg.norm(q)


def standing_poses(arm):
    """The skirt's driver shapes over the course's standing pose (docs/DESIGN.md 3, the rest lattice (C)):
    every frame of the clip, and each frame with her left and right swapped (the skirt is cut symmetric).
    Posed as tests/core/course.h FigurePose poses the measuring figure (the limbs aligned to the
    library's rest directions, then the clip's turns relative to the pelvis), in the pelvis's rest frame
    (skeleton space, Godot axes). Each pose: the shapes (a, b, radius at a, radius at b) and the
    reference's hang there (the turn, in the pelvis's frame, that takes the skirt's axis -Y to the gravity)."""
    lib = json.load(open(os.path.join(REPO, "bench", "ual_clips.json")))
    B = arm.data.bones

    def rest(name):
        g = godot_rest(B[name])
        return np.array(g[3:6]), np.array(g[9:12])  # +Y, origin

    side = {}
    for s in ("l", "r"):
        ty, t0 = rest("thigh_" + s)
        cy, c0 = rest("calf_" + s)
        side[s] = dict(t0=t0, c0=c0, at=q_between(ty, lib["rest"]["thigh_" + s]["dir"]),
                       ac=q_between(cy, lib["rest"]["calf_" + s]["dir"]))
    base = []
    for v, w in zip(VOLUMES, VOLUMES_WORLD):
        if v["name"] not in SKIRT_DRIVERS:
            continue
        a = np.array(to_godot_point(w[1]))
        b = np.array(to_godot_point(w[2])) if w[2] is not None else a.copy()
        base.append((v["bone"], a, b, w[3][0], w[3][1]))
    mirror = np.array([-1.0, 1.0, 1.0])
    out = []
    for f in lib["clips"][STAND_CLIP]["frames"]:
        pinv = q_inv(np.array(f["pelvis"], float))
        hang = q_between((0.0, -1.0, 0.0), q_rot(pinv, (0.0, -1.0, 0.0)))
        shapes = []
        for bone, a, b, ra, rb in base:
            pts = np.stack([a, b])
            if bone[:-2] in ("thigh", "calf") and bone[-2:] in ("_l", "_r"):
                sd = side[bone[-1]]
                R1 = q_mul(q_mul(pinv, np.array(f["thigh_" + bone[-1]], float)), sd["at"])
                if bone.startswith("thigh"):
                    pts = sd["t0"] + q_rot(R1, pts - sd["t0"])
                else:
                    R2 = q_mul(q_mul(pinv, np.array(f["calf_" + bone[-1]], float)), sd["ac"])
                    pts = sd["t0"] + q_rot(R1, sd["c0"] - sd["t0"]) + q_rot(R2, pts - sd["c0"])
            shapes.append((pts[0], pts[1], ra, rb))
        out.append((shapes, hang))
        out.append(([(a * mirror, b * mirror, ra, rb) for a, b, ra, rb in shapes], hang * np.array([1.0, -1.0, -1.0, 1.0])))
    return out


def unhang(shapes, hang, centre):
    """The shapes as a lattice hung by `hang` about `centre` meets them, in the lattice's rest frame."""
    hi = q_inv(hang)
    return [(centre + q_rot(hi, a - centre), centre + q_rot(hi, b - centre), ra, rb) for a, b, ra, rb in shapes]


def stand_clearance(cols, poses):
    """Least distance of the skirt's joints below the roots (Blender) to the standing shapes, each column
    hung about its own root as the reference hangs it (af_reference.cpp, step 2), less the shape's radius."""
    worst, at = 1e9, None
    for shapes, hang in poses:
        for c, pts in enumerate(cols):
            root = np.array(to_godot_point(pts[0]))
            for a, b, ra, rb in unhang(shapes, hang, root):
                ab = b - a
                for k in range(1, len(pts) - 1):
                    p = np.array(to_godot_point(pts[k]))
                    t = float(np.clip(np.dot(p - a, ab) / max(float(np.dot(ab, ab)), 1e-12), 0.0, 1.0))
                    d = float(np.linalg.norm(p - (a + ab * t))) - (ra + (rb - ra) * t)
                    if d < worst:
                        worst, at = d, (c, k, round(float(np.linalg.norm(p - root)), 3))
    return worst, at


def shapes_radial_max(shapes, cxy, zs, nb, grow, band):
    """Per height in zs (Blender z) and angle bin round cxy: the furthest a shape of `shapes` (Godot axes,
    radii grown by `grow`) reaches within `band` of that height (as radial_max over the body)."""
    k = np.arange(800) + 0.5
    phi = np.arccos(1.0 - 2.0 * k / 800.0)
    th = math.pi * (1.0 + 5.0 ** 0.5) * k
    dirs = np.stack([np.cos(th) * np.sin(phi), np.sin(th) * np.sin(phi), np.cos(phi)], axis=1)
    pts = []
    for a, b, ra, rb in shapes:
        a_b = np.array([a[0], -a[2], a[1]])
        b_b = np.array([b[0], -b[2], b[1]])
        n = max(2, int(np.linalg.norm(b_b - a_b) / 0.004) + 1)
        t = np.linspace(0.0, 1.0, n)[:, None]
        c = a_b + (b_b - a_b) * t
        r = ra + (rb - ra) * t + grow
        pts.append((c[:, None, :] + r[:, :, None] * dirs[None, :, :]).reshape(-1, 3))
    P = np.concatenate(pts)
    return np.stack([radial_max(P, cxy, z - band, z + band, nb) for z in zs])


def clear_joints(cols, outs, group, margin=0.025, skip_first=False):
    """Move chain joints outward (along each column's outward vector, horizontal) until they are at least
    `margin` outside every collision volume, so the simulation does not start with joints inside."""
    moved = 0.0
    for c, pts in enumerate(cols):
        o = np.array(outs[c], float)
        o[2] = 0.0
        o /= max(np.linalg.norm(o), 1e-9)
        for k in range(len(pts)):
            if skip_first and k == 0:
                continue
            for _ in range(40):
                dm = min(vol_dist(pts[k], v) for v in VOLUMES_WORLD if v[4] in GROUP_VOLUMES[group])
                if dm >= margin:
                    break
                pts[k] = pts[k] + o * 0.002
                moved = max(moved, 0.002)
    return cols


def add_chain_bones(arm, prefix, columns, parent, outward):
    """columns: list of (n+1, 3) joint arrays (world). Creates bones prefix_cXX_k (k=1..n).
    outward: list of outward vectors per column (bone local Z is aligned to it)."""
    set_mode(arm, "EDIT")
    eb = arm.data.edit_bones
    names = []
    for c, pts in enumerate(columns):
        col = []
        prev = eb[parent]
        for k in range(len(pts) - 1):
            b = eb.new(f"{prefix}_c{c:02d}_{k + 1}")
            b.head = Vector(pts[k])
            b.tail = Vector(pts[k + 1])
            b.align_roll(Vector(outward[c]))
            b.parent = prev
            # not connected: the engine puts a cloth mesh's bones on their particles (a pose moves each
            # head), and a connected bone's head is held at its parent's tail, so Blender redrew a posed
            # skirt whose column edges had shortened at their rest lengths (the hem 14 cm off on the
            # course, drawn 18.6 mm into the boots where the engine's lattice was outside them)
            b.use_connect = False
            b.use_deform = True
            prev = b
            col.append(b.name)
        names.append(col)
    set_mode(arm, "OBJECT")
    return names


def assign_weights(ob, weights):
    """weights: list of dict bone->w per vertex."""
    ob.vertex_groups.clear()
    groups = {}
    for i, wd in enumerate(weights):
        for name, w in wd.items():
            if w <= 1e-4:
                continue
            g = groups.get(name)
            if g is None:
                g = groups[name] = ob.vertex_groups.new(name=name)
            g.add([i], float(w), "REPLACE")


def chain_weight(anchor, cols, colf, s, n):
    """Blend two neighbouring columns (index pair + fraction) of chain bones at chain param s."""
    c0, c1, f = colf
    wa, wk = hat_weights(s, n)
    out = {}
    if wa > 0:
        out[anchor] = wa
    for c, cw in ((c0, 1 - f), (c1, f)):
        if cw <= 0:
            continue
        for k in range(n):
            if wk[k] > 0:
                out[cols[c][k]] = out.get(cols[c][k], 0.0) + wk[k] * cw
    return out


def cloth_weight(cols, c0, u, s, n):
    """Barycentric weights of a point in the cloth lattice (bones cols[c][r] on the lattice points): cell
    (c0, floor(s)), cut into the solver's triangles (af_cloth.h): A B C and B D C where c + r is even,
    A B D and A D C where it is odd (A = (c, r), B = (c + 1, r), C = (c, r + 1), D = (c + 1, r + 1)).
    Above the first row: the first row."""
    nc = len(cols)
    c1 = (c0 + 1) % nc
    s = min(max(s, 0.0), float(n))
    r0 = min(int(math.floor(s)), n - 1)
    v = s - r0
    if (c0 + r0) % 2 == 0:
        if u + v <= 1.0:
            w = {(c0, r0): 1.0 - u - v, (c1, r0): u, (c0, r0 + 1): v}
        else:
            w = {(c1, r0 + 1): u + v - 1.0, (c1, r0): 1.0 - v, (c0, r0 + 1): 1.0 - u}
    elif u >= v:
        w = {(c0, r0): 1.0 - u, (c1, r0): u - v, (c1, r0 + 1): v}
    else:
        w = {(c0, r0): 1.0 - v, (c0, r0 + 1): v - u, (c1, r0 + 1): u}
    out = {}
    for (c, r), x in w.items():
        if x > 1e-5:
            out[cols[c][r]] = out.get(cols[c][r], 0.0) + x
    return out


# --------------------------------------------------------------------------------------------------
# materials

def new_mat(name):
    m = bpy.data.materials.get(name) or bpy.data.materials.new(name)
    m.use_nodes = True
    nt = m.node_tree
    nt.nodes.clear()
    out = nt.nodes.new("ShaderNodeOutputMaterial")
    out.location = (600, 0)
    return m, nt, out


def fabric_material(name, color, sheen=0.6, rough=0.82, weave_scale=900.0, weave_strength=0.25,
                    twill=False, trim=None, attr="sm_v", lining=None):
    """Cloth: base colour with low-frequency tonal variation, sheen, woven micro normal from the UV map
    (UVs are in metres). trim=(v0, v1, colour) adds a band by the float attribute `attr`."""
    m, nt, out = new_mat(name)
    N = nt.nodes
    L = nt.links
    bsdf = N.new("ShaderNodeBsdfPrincipled")
    bsdf.location = (300, 0)
    bsdf.inputs["Roughness"].default_value = rough
    bsdf.inputs["Sheen Weight"].default_value = sheen
    bsdf.inputs["Sheen Roughness"].default_value = 0.35
    bsdf.inputs["Sheen Tint"].default_value = (1, 1, 1, 1)
    bsdf.inputs["Specular IOR Level"].default_value = 0.35
    uv = N.new("ShaderNodeTexCoord")
    uv.location = (-900, 0)
    # weave: two wave textures crossing
    mp = N.new("ShaderNodeMapping")
    mp.location = (-700, 0)
    mp.inputs["Scale"].default_value = (weave_scale, weave_scale, weave_scale)
    if twill:
        mp.inputs["Rotation"].default_value = (0, 0, math.radians(45))
    L.new(uv.outputs["UV"], mp.inputs["Vector"])
    w1 = N.new("ShaderNodeTexWave")
    w1.wave_type = "BANDS"
    w1.bands_direction = "X"
    w1.inputs["Scale"].default_value = 1.0
    w1.inputs["Distortion"].default_value = 1.5
    w1.location = (-500, 100)
    w2 = N.new("ShaderNodeTexWave")
    w2.wave_type = "BANDS"
    w2.bands_direction = "Y"
    w2.inputs["Scale"].default_value = 1.0
    w2.inputs["Distortion"].default_value = 1.5
    w2.location = (-500, -100)
    L.new(mp.outputs["Vector"], w1.inputs["Vector"])
    L.new(mp.outputs["Vector"], w2.inputs["Vector"])
    mx = N.new("ShaderNodeMath")
    mx.operation = "MAXIMUM"
    mx.location = (-300, 0)
    L.new(w1.outputs["Fac"], mx.inputs[0])
    L.new(w2.outputs["Fac"], mx.inputs[1])
    bump = N.new("ShaderNodeBump")
    bump.location = (0, -250)
    bump.inputs["Strength"].default_value = weave_strength
    bump.inputs["Distance"].default_value = 0.0004
    L.new(mx.outputs["Value"], bump.inputs["Height"])
    # tonal variation (large-scale noise)
    nz = N.new("ShaderNodeTexNoise")
    nz.location = (-500, 350)
    nz.inputs["Scale"].default_value = 6.0
    nz.inputs["Detail"].default_value = 3.0
    L.new(uv.outputs["Object"], nz.inputs["Vector"])
    ramp = N.new("ShaderNodeMapRange")
    ramp.location = (-300, 350)
    ramp.inputs["From Min"].default_value = 0.3
    ramp.inputs["From Max"].default_value = 0.7
    ramp.inputs["To Min"].default_value = 0.85
    ramp.inputs["To Max"].default_value = 1.12
    L.new(nz.outputs["Fac"], ramp.inputs["Value"])
    col = N.new("ShaderNodeMix")
    col.data_type = "RGBA"
    col.blend_type = "MULTIPLY"
    col.location = (-100, 300)
    col.inputs["Factor"].default_value = 1.0
    col.inputs["A"].default_value = (*color, 1.0)
    comb = N.new("ShaderNodeCombineColor")
    comb.location = (-250, 200)
    for i in range(3):
        L.new(ramp.outputs["Result"], comb.inputs[i])
    L.new(comb.outputs["Color"], col.inputs["B"])
    base = col.outputs["Result"]
    # micro shading from weave darkens the grooves a bit
    dark = N.new("ShaderNodeMix")
    dark.data_type = "RGBA"
    dark.blend_type = "MULTIPLY"
    dark.location = (100, 250)
    fac = N.new("ShaderNodeMapRange")
    fac.location = (-100, 100)
    fac.inputs["To Min"].default_value = 0.82
    fac.inputs["To Max"].default_value = 1.0
    L.new(mx.outputs["Value"], fac.inputs["Value"])
    comb2 = N.new("ShaderNodeCombineColor")
    comb2.location = (50, 100)
    for i in range(3):
        L.new(fac.outputs["Result"], comb2.inputs[i])
    dark.inputs["Factor"].default_value = 1.0
    L.new(base, dark.inputs["A"])
    L.new(comb2.outputs["Color"], dark.inputs["B"])
    base = dark.outputs["Result"]
    if trim is not None:
        v0, v1, tcol = trim
        at = N.new("ShaderNodeAttribute")
        at.attribute_name = attr
        at.location = (-300, 550)
        a0 = N.new("ShaderNodeMath")
        a0.operation = "GREATER_THAN"
        a0.inputs[1].default_value = v0
        a1 = N.new("ShaderNodeMath")
        a1.operation = "LESS_THAN"
        a1.inputs[1].default_value = v1
        a2 = N.new("ShaderNodeMath")
        a2.operation = "MULTIPLY"
        L.new(at.outputs["Fac"], a0.inputs[0])
        L.new(at.outputs["Fac"], a1.inputs[0])
        L.new(a0.outputs[0], a2.inputs[0])
        L.new(a1.outputs[0], a2.inputs[1])
        tm = N.new("ShaderNodeMix")
        tm.data_type = "RGBA"
        tm.location = (200, 450)
        L.new(a2.outputs[0], tm.inputs["Factor"])
        L.new(base, tm.inputs["A"])
        tm.inputs["B"].default_value = (*tcol, 1.0)
        base = tm.outputs["Result"]
    L.new(base, bsdf.inputs["Base Color"])
    L.new(bump.outputs["Normal"], bsdf.inputs["Normal"])
    if lining is not None:
        # backfaces get the lining colour
        geo = N.new("ShaderNodeNewGeometry")
        geo.location = (100, 600)
        lm = N.new("ShaderNodeMix")
        lm.data_type = "RGBA"
        lm.location = (250, 500)
        L.new(geo.outputs["Backfacing"], lm.inputs["Factor"])
        L.new(base, lm.inputs["A"])
        lm.inputs["B"].default_value = (*lining, 1.0)
        L.new(lm.outputs["Result"], bsdf.inputs["Base Color"])
    L.new(bsdf.outputs["BSDF"], out.inputs["Surface"])
    return m


def leather_material(name, color, rough=0.5, grain=380.0):
    m, nt, out = new_mat(name)
    N = nt.nodes
    L = nt.links
    bsdf = N.new("ShaderNodeBsdfPrincipled")
    bsdf.location = (300, 0)
    tc = N.new("ShaderNodeTexCoord")
    tc.location = (-800, 0)
    vor = N.new("ShaderNodeTexVoronoi")
    vor.location = (-500, -200)
    vor.inputs["Scale"].default_value = grain
    vor.feature = "SMOOTH_F1"
    L.new(tc.outputs["Object"], vor.inputs["Vector"])
    bump = N.new("ShaderNodeBump")
    bump.location = (0, -250)
    bump.inputs["Strength"].default_value = 0.18
    bump.inputs["Distance"].default_value = 0.0003
    L.new(vor.outputs["Distance"], bump.inputs["Height"])
    nz = N.new("ShaderNodeTexNoise")
    nz.location = (-500, 200)
    nz.inputs["Scale"].default_value = 9.0
    nz.inputs["Detail"].default_value = 6.0
    L.new(tc.outputs["Object"], nz.inputs["Vector"])
    cr = N.new("ShaderNodeValToRGB")
    cr.location = (-250, 200)
    cr.color_ramp.elements[0].position = 0.3
    cr.color_ramp.elements[0].color = tuple(c * 0.86 for c in color) + (1.0,)
    cr.color_ramp.elements[1].position = 0.75
    cr.color_ramp.elements[1].color = tuple(min(1.0, c * 1.12) for c in color) + (1.0,)
    L.new(nz.outputs["Fac"], cr.inputs["Fac"])
    L.new(cr.outputs["Color"], bsdf.inputs["Base Color"])
    rr = N.new("ShaderNodeMapRange")
    rr.location = (-250, 0)
    rr.inputs["To Min"].default_value = rough - 0.12
    rr.inputs["To Max"].default_value = rough + 0.12
    L.new(nz.outputs["Fac"], rr.inputs["Value"])
    L.new(rr.outputs["Result"], bsdf.inputs["Roughness"])
    bsdf.inputs["Coat Weight"].default_value = 0.15
    bsdf.inputs["Coat Roughness"].default_value = 0.35
    L.new(bump.outputs["Normal"], bsdf.inputs["Normal"])
    L.new(bsdf.outputs["BSDF"], out.inputs["Surface"])
    return m


def metal_material(name, color=(0.62, 0.62, 0.64), rough=0.28):
    m, nt, out = new_mat(name)
    bsdf = nt.nodes.new("ShaderNodeBsdfPrincipled")
    bsdf.inputs["Base Color"].default_value = (*color, 1)
    bsdf.inputs["Metallic"].default_value = 1.0
    bsdf.inputs["Roughness"].default_value = rough
    nt.links.new(bsdf.outputs["BSDF"], out.inputs["Surface"])
    return m


def hair_material(name):
    m, nt, out = new_mat(name)
    N = nt.nodes
    L = nt.links
    h = N.new("ShaderNodeBsdfHairPrincipled")
    h.location = (300, 0)
    h.parametrization = "MELANIN"
    h.model = "CHIANG"
    h.inputs["Melanin"].default_value = 0.82
    h.inputs["Melanin Redness"].default_value = 0.28
    h.inputs["Roughness"].default_value = 0.28
    h.inputs["Radial Roughness"].default_value = 0.35
    h.inputs["Coat"].default_value = 0.0
    h.inputs["Random Color"].default_value = 0.12
    h.inputs["Random Roughness"].default_value = 0.15
    info = N.new("ShaderNodeHairInfo")
    info.location = (0, 0)
    L.new(info.outputs["Random"], h.inputs["Random"])
    L.new(h.outputs["BSDF"], out.inputs["Surface"])
    return m


def replace_material(ob, mat):
    ob.data.materials.clear()
    ob.data.materials.append(mat)


# --------------------------------------------------------------------------------------------------
# mesh helpers

def mesh_object(name, verts, faces, parent, uvs=None, attrs=None, collection=None):
    me = bpy.data.meshes.new(name)
    me.from_pydata([tuple(v) for v in verts], [], [tuple(f) for f in faces])
    me.update()
    if uvs is not None:
        uvl = me.uv_layers.new(name="UVMap")
        lv = np.array([l.vertex_index for l in me.loops])
        uv = np.asarray(uvs, float)[lv]
        uvl.data.foreach_set("uv", uv.ravel())
    if attrs:
        for an, vals in attrs.items():
            at = me.attributes.new(an, "FLOAT", "POINT")
            at.data.foreach_set("value", np.asarray(vals, float))
    for p in me.polygons:
        p.use_smooth = True
    ob = bpy.data.objects.new(name, me)
    (collection or bpy.context.scene.collection).objects.link(ob)
    ob.parent = parent
    return ob


def grid_faces(nu, nv, wrap_u=False):
    faces = []
    for j in range(nv - 1):
        for i in range(nu if wrap_u else nu - 1):
            i1 = (i + 1) % nu
            faces.append((j * nu + i, j * nu + i1, (j + 1) * nu + i1, (j + 1) * nu + i))
    return faces


def add_mods(ob, arm, solid=None, subsurf=1, mat_offset=0, rim_offset=0):
    m = ob.modifiers.new("Armature", "ARMATURE")
    m.object = arm
    if solid:
        s = ob.modifiers.new("Solidify", "SOLIDIFY")
        s.thickness = solid
        s.offset = 1.0
        s.use_rim = True
        # no even offset: on a sharply folded sheet (a cape blown back on itself) it throws vertices
        # out by metres; high quality normals keep the thickness even enough
        s.use_even_offset = False
        s.use_quality_normals = True
        s.material_offset = mat_offset
        s.material_offset_rim = rim_offset
    if subsurf:
        s = ob.modifiers.new("Subdivision", "SUBSURF")
        s.levels = 0
        s.render_levels = subsurf


# --------------------------------------------------------------------------------------------------
# skirt and belt

def skirt_row_cloth(verts, nu, zs, col_ang, cols):
    """Per column c and joint row r: the length of the skirt's cloth along the row from column c to
    column c + 1 (the base mesh's ring at the joints' height, through the pleats' folds) and the rest
    distance of the two joints. Their ratio summed over a row is how far the pleats let the row's hoop
    open (docs/DESIGN.md 3, step 4 (A)); by column pair it swings with where the 28 folds fall between
    the columns."""
    rings = verts.reshape(len(zs), nu, 3)
    C, R = len(cols), len(cols[0]) - 1
    along, chords = np.zeros((C, R)), np.zeros((C, R))
    for r in range(R):
        z = float(np.mean([cols[c][r][2] for c in range(C)]))
        j = float(np.interp(z, zs[::-1], np.arange(len(zs))[::-1]))
        j0 = int(min(max(math.floor(j), 0), len(zs) - 2))
        t = j - j0
        ring = (1 - t) * rings[j0] + t * rings[j0 + 1]
        loop = np.vstack([ring, ring[:1]])
        s = np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(loop, axis=0), axis=1))])
        # vertex i at angle -pi/2 + i 2pi/nu (build_skirt); the arc length at the columns' angles
        f = (np.asarray(col_ang) + math.pi / 2) / (2 * math.pi) * nu
        i0 = np.floor(f).astype(int)
        sc = s[np.clip(i0, 0, nu)] + (f - i0) * (s[np.clip(i0 + 1, 0, nu)] - s[np.clip(i0, 0, nu)])
        for c in range(C):
            along[c, r] = sc[c + 1] - sc[c]
            chords[c, r] = float(np.linalg.norm(np.array(cols[(c + 1) % C][r]) - np.array(cols[c][r])))
    return along, chords


def build_skirt(arm, bs, coll, info):
    B = arm.data.bones
    pelvis = B["pelvis"]
    # body bands without arms
    m = bs.mask(exclude_arms=True)
    P = bs.P[m]
    # waist / hip / knee heights
    knee_z = float(0.5 * (B["calf_l"].head_local.z + B["calf_r"].head_local.z))
    bod = bs.P[bs.src == bs.bodice_name]
    bodice_bottom = float(np.percentile(bod[:, 2], 3)) if len(bod) else float(pelvis.head_local.z + 0.1)
    # a high-waisted skirt: the belt sits at the natural waist (above the hip joints), so a lifted thigh
    # in a sprint or a crouch meets the skirt below its waistband, not inside it
    z_top = max(bodice_bottom + 0.012, float(B["spine_01"].head_local.z) + 0.045) + SKIRT_RAISE
    belt_h = 0.048
    z0 = z_top - belt_h                      # chains start at the belt bottom
    z_hem = knee_z + 0.035
    hip = P[(P[:, 2] > z0 - 0.15) & (P[:, 2] < z0)]
    cxy = np.array([0.0, 0.5 * (np.percentile(hip[:, 1], 2) + np.percentile(hip[:, 1], 98))])
    NB = 96
    ang_b = bin_angle(NB)

    def body_r(z):
        return fill_circular(radial_max(P, cxy, z - 0.012, z + 0.012, NB))

    # belt radius
    rb = np.nanmax(np.stack([body_r(z) for z in np.linspace(z0, z_top, 5)]), axis=0)
    rb = circ_smooth(rb, 3) + 0.010
    # skirt radius per height: hang from everything above, plus flare
    NV = 30
    zs = np.linspace(z_top - 0.012, z_hem, NV)
    cum = rb.copy() - 0.004
    flare = math.tan(math.radians(14.0))
    R = []
    # the standing legs (docs/DESIGN.md 3, (C)): the skirt is cut clear of the driver shapes over the
    # course's standing pose as its reference meets them (hung toward the gravity), by the joints' margin
    # (the reference hangs each column about its own root; seen from the waistband's centre instead, a
    # shape is off by up to the turn's chord at the roots' radius, which the height band takes in)
    poses = standing_poses(arm)
    centre_g = np.array([cxy[0], z0, -cxy[1]])
    turn = max(2.0 * math.asin(min(1.0, float(np.linalg.norm(h[:3])))) for _, h in poses)
    band = 0.012 + 2.0 * math.sin(0.5 * turn) * float(np.max(rb))
    log(f"standing pose: hang up to {math.degrees(turn):.1f} deg, height band {band * 1000:.1f} mm")
    stand_r = None
    for shapes, hang in poses:
        m_ = shapes_radial_max(unhang(shapes, hang, centre_g), cxy, zs, NB, SKIRT_CLEAR + SKIRT_STAND_SLACK - 0.016, band)
        stand_r = m_ if stand_r is None else np.fmax(stand_r, m_)
    stand_r = np.nan_to_num(stand_r, nan=0.0)
    seg = (z0 - z_hem) / SKIRT_SEGMENTS
    for j, z in enumerate(zs):
        if z < z0:
            cum = np.maximum(cum, body_r(z) + 0.016)
        if z < z0 - 0.5 * seg:
            # (the roots, row 0, keep to the belt: they need no clearance, and the band reaches the shapes
            # under the belt)
            cum = np.maximum(cum, stand_r[j] + 0.016)
        a_line = rb - 0.004 + max(0.0, z0 - z) * flare
        # a cloth hanging over the standing legs spans straight from one to the next: the row's outline is
        # the convex hull of what it hangs over, not a lobe round each leg
        R.append(circ_smooth(convex_radius(np.maximum(cum, a_line), ang_b), 4))
    R = np.array(R)
    # vertical smoothing to remove kinks
    for _ in range(3):
        R[1:-1] = np.maximum(R[1:-1], 0.25 * R[:-2] + 0.5 * R[1:-1] + 0.25 * R[2:])
    # pleated surface
    PLEATS = 28
    PER = 8
    NU = PLEATS * PER
    th = -math.pi / 2 + np.arange(NU) * 2 * math.pi / NU      # start at front centre (-Y), go to +X
    verts, uvs, vparam = [], [], []
    for j, z in enumerate(zs):
        v = j / (NV - 1)
        amp = 0.0015 + 0.010 * smoothstep(0.0, 0.5, v)
        for i in range(NU):
            ph = (i % PER) / PER
            saw = (ph if ph > 0 else 1.0) - 0.5
            r = sample_circ(R[j], th[i]) + amp * saw * 2.0
            verts.append((cxy[0] + r * math.cos(th[i]), cxy[1] + r * math.sin(th[i]), z))
            uvs.append((i / NU * 2 * math.pi * 0.25, -z))
            vparam.append(v)
    faces = grid_faces(NU, NV, wrap_u=True)
    skirt = mesh_object("Skirt", verts, faces, arm, uvs, {"sm_v": vparam}, coll)
    # chains: the columns' angles spaced evenly along the hem
    fine = -math.pi / 2 + np.arange(4096) * 2 * math.pi / 4096
    hem_r = np.array([sample_circ(R[-1], a) for a in fine])
    hem_p = np.stack([hem_r * np.cos(fine), hem_r * np.sin(fine)], axis=1)
    seg = np.linalg.norm(np.diff(np.vstack([hem_p, hem_p[:1]]), axis=0), axis=1)
    arc = np.concatenate([[0.0], np.cumsum(seg)])
    col_ang = np.interp(np.arange(SKIRT_COLUMNS + 1) * arc[-1] / SKIRT_COLUMNS, arc,
                        np.concatenate([fine, [fine[0] + 2 * math.pi]]))
    zj = np.linspace(z0, z_hem, SKIRT_SEGMENTS + 1)
    cols, outs = [], []
    for c in range(SKIRT_COLUMNS):
        a = float(col_ang[c])
        pts = []
        for z in zj:
            j = np.interp(z, zs[::-1], np.arange(NV)[::-1])
            j0 = int(min(max(math.floor(j), 0), NV - 2))
            t = j - j0
            r = (1 - t) * sample_circ(R[j0], a) + t * sample_circ(R[j0 + 1], a)
            pts.append((cxy[0] + r * math.cos(a), cxy[1] + r * math.sin(a), z))
        # one bone per lattice row: the hem row's bone is a short leaf on down the column
        d = np.array(pts[-1]) - np.array(pts[-2])
        pts.append(tuple(np.array(pts[-1]) + d / np.linalg.norm(d) * SKIRT_LEAF))
        cols.append(np.array(pts))
        outs.append((math.cos(a), math.sin(a), 0.0))
    cols = clear_joints(cols, outs, "skirt", margin=SKIRT_CLEAR, skip_first=True)
    sc, sc_at = stand_clearance(cols, poses)
    log(f"skirt joints over the standing pose ({len(poses)} poses): least clearance {sc * 1000:.1f} mm at {sc_at}")
    # the pleats' opening (docs/DESIGN.md 3, step 4 (A)): the cloth's length along each row between two
    # columns, over the rest distance of their joints (the base mesh, through the folds)
    along, chord = skirt_row_cloth(np.array(verts), NU, zs, col_ang, cols)
    pairs = along / chord
    info["skirt_hoop_open_pairs"] = [[round(float(pairs[:, r].min()), 3), round(float(pairs[:, r].max()), 3)]
                                     for r in range(pairs.shape[1])]
    info["skirt_hoop_open"] = [round(float(along[:, r].sum() / chord[:, r].sum()), 4) for r in range(pairs.shape[1])]
    log("skirt pleats open per row: " + ", ".join("%.3f" % x for x in info["skirt_hoop_open"]) +
        " (column pairs, least / most: " + ", ".join("%.2f/%.2f" % tuple(x) for x in info["skirt_hoop_open_pairs"]) + ")")
    names = add_chain_bones(arm, "skirt", cols, "pelvis", outs)
    # weights
    W = []
    for (x, y, z) in verts:
        a = (math.atan2(y - cxy[1], x - cxy[0]) + math.pi / 2) % (2 * math.pi) - math.pi / 2
        f = float(np.interp(a, col_ang, np.arange(SKIRT_COLUMNS + 1)))
        c0 = int(math.floor(f)) % SKIRT_COLUMNS
        s = (z0 - z) / (z0 - z_hem) * SKIRT_SEGMENTS
        W.append(cloth_weight(names, c0, f - math.floor(f), s, SKIRT_SEGMENTS))
    assign_weights(skirt, W)
    mat = fabric_material("Skirt_Wool", (0.050, 0.068, 0.095), sheen=0.7, rough=0.85, weave_scale=1400,
                          weave_strength=0.3, twill=True, trim=(0.952, 0.968, (0.16, 0.17, 0.19)))
    replace_material(skirt, mat)
    add_mods(skirt, arm, solid=0.0028, subsurf=1)

    # belt (rigid to pelvis) with buckle
    NUb = 128
    thb = -math.pi / 2 + np.arange(NUb) * 2 * math.pi / NUb
    bv, buv = [], []
    for z in (z0, z_top):
        for i in range(NUb):
            r = sample_circ(rb, thb[i]) + 0.002
            bv.append((cxy[0] + r * math.cos(thb[i]), cxy[1] + r * math.sin(thb[i]), z))
            buv.append((i / NUb, z))
    belt = mesh_object("Belt", bv, grid_faces(NUb, 2, True), arm, buv, None, coll)
    assign_weights(belt, [{"pelvis": 1.0}] * len(bv))
    replace_material(belt, leather_material("Belt_Leather", (0.045, 0.028, 0.018), rough=0.45))
    add_mods(belt, arm, solid=0.004, subsurf=1)
    # buckle: a rounded rectangle frame at the front
    rf = sample_circ(rb, -math.pi / 2) + 0.007
    bc = Vector((cxy[0], cxy[1] - rf, 0.5 * (z0 + z_top)))
    bm = bmesh.new()
    bmesh.ops.create_cube(bm, size=1.0)
    for v in bm.verts:
        v.co = Vector((v.co.x * 0.052, v.co.y * 0.008, v.co.z * 0.062)) + bc
    me = bpy.data.meshes.new("Buckle")
    bm.to_mesh(me)
    bm.free()
    buckle = bpy.data.objects.new("Buckle", me)
    coll.objects.link(buckle)
    buckle.parent = arm
    assign_weights(buckle, [{"pelvis": 1.0}] * len(me.vertices))
    bv_ = buckle.modifiers.new("Bevel", "BEVEL")
    bv_.width = 0.003
    bv_.segments = 3
    am = buckle.modifiers.new("Armature", "ARMATURE")
    am.object = arm
    replace_material(buckle, metal_material("Buckle_Steel", (0.56, 0.56, 0.58), 0.3))
    info["skirt"] = dict(z_top=z_top, z0=z0, z_hem=z_hem, knee_z=knee_z, center=cxy.tolist(),
                         length=float(z0 - z_hem))
    return names, cols, skirt


# --------------------------------------------------------------------------------------------------
# collar band at the cut neckline

def build_collar(arm, bs, coll, info):
    z = info["neckline_z"]
    nk = bs.P[bs.mask({"neck_01", "spine_03", "clavicle_l", "clavicle_r"})]
    sel = nk[np.abs(nk[:, 2] - z) < 0.01]
    cxy = np.array([0.0, float(np.median(sel[:, 1]))])
    r = circ_smooth(fill_circular(radial_max(sel, cxy, z - 0.01, z + 0.01, 64)), 3) + 0.0035
    NU = 96
    th = np.arange(NU) * 2 * math.pi / NU - math.pi
    verts = []
    for dz in (-0.004, 0.009):
        for t in th:
            rr = float(sample_circ(r, t)) - (0.002 if dz > 0 else 0.0)
            verts.append((cxy[0] + rr * math.cos(t), cxy[1] + rr * math.sin(t), z + dz))
    uvs = [(i / NU * 0.4, v[2]) for i, v in enumerate(verts)]
    ob = mesh_object("Collar", verts, grid_faces(NU, 2, True), arm, uvs, None, coll)
    W = []
    for v in verts:
        W.append({"spine_03": 0.6, "neck_01": 0.4})
    assign_weights(ob, W)
    replace_material(ob, fabric_material("Collar_Knit", (0.026, 0.029, 0.036), sheen=0.5, rough=0.8,
                                         weave_scale=1600, weave_strength=0.35))
    add_mods(ob, arm, solid=0.003, subsurf=1)
    return ob


# --------------------------------------------------------------------------------------------------
# cape

def build_cape(arm, bs, coll, info):
    B = arm.data.bones
    m = bs.mask(exclude_arms=True)
    P_torso = bs.P[m]
    # include the shoulder caps of the upper arms
    sh_z = float(0.5 * (B["upperarm_l"].head_local.z + B["upperarm_r"].head_local.z))
    ua = bs.P[bs.mask({"upperarm_l", "upperarm_r"})]
    ua = ua[ua[:, 2] > sh_z - 0.06]
    # the skirt's chain joints, so the cape hangs outside the skirt it lies over (by the skirt's
    # particle radius more than the body clearance: the solver keeps the cape there)
    sk = np.array([tuple(p) for b in B if b.name.startswith("skirt_c") for p in (b.head_local, b.tail_local)])
    if len(sk):
        rad = sk[:, :2] - np.array([0.0, float(np.median(sk[:, 1]))])
        rad /= np.maximum(np.linalg.norm(rad, axis=1, keepdims=True), 1e-6)
        sk = sk + np.concatenate([rad * SKIRT_LAYER_GAP, np.zeros((len(sk), 1))], axis=1)
    else:
        sk = np.zeros((0, 3))
    P = np.concatenate([P_torso, ua, sk])
    neck = B["neck_01"]
    z_nb = float(neck.head_local.z) + 0.01
    neckpts = bs.P[bs.mask({"neck_01", "spine_03"})]
    neckpts = neckpts[np.abs(neckpts[:, 2] - z_nb) < 0.012]
    cxy = np.array([0.0, float(np.median(neckpts[:, 1]))])
    r_neck = fill_circular(radial_max(neckpts, cxy, z_nb - 0.02, z_nb + 0.02, 72))
    knee_z = float(0.5 * (B["calf_l"].head_local.z + B["calf_r"].head_local.z))
    z_bot = knee_z + 0.02
    PSI_MAX = math.radians(108)
    NUc = 81
    psis = np.linspace(PSI_MAX, -PSI_MAX, NUc)   # left (+X) to right (-X), psi=0 at the back
    zs = np.arange(z_nb, z_bot - 0.01, -0.01)
    clear = 0.016
    flare = math.tan(math.radians(7.0))
    # radius table: cloth hangs outside everything above it (cumulative max going down), then smoothed
    # across columns and heights so shoulder blades and arm caps do not print through as lumps
    Rm = np.zeros((NUc, len(zs)))
    d = P[:, :2] - cxy
    for i, psi in enumerate(psis):
        dirv = np.array([math.sin(psi), math.cos(psi)])
        along = d @ dirv
        perp = np.abs(d[:, 0] * dirv[1] - d[:, 1] * dirv[0])
        sel = (along > 0) & (perp < 0.035)
        pr, pz = along[sel], P[sel, 2]
        rn = float(sample_circ(r_neck, math.atan2(dirv[1], dirv[0]))) + 0.010
        cum = rn
        for k, z in enumerate(zs):
            above = pr[(pz >= z - 0.005) & (pz <= z + 0.04)]
            if len(above):
                cum = max(cum, float(above.max()) + clear)
            Rm[i, k] = cum
    for _ in range(2):
        Rm = np.array([np.convolve(np.pad(Rm[:, k], 6, mode="edge"), np.hanning(13) / np.hanning(13).sum(), "valid")
                       for k in range(Rm.shape[1])]).T
        Rm = np.array([np.convolve(np.pad(Rm[i], 3, mode="edge"), np.hanning(7) / np.hanning(7).sum(), "valid")
                       for i in range(Rm.shape[0])])
        Rm = np.maximum.accumulate(Rm, axis=1)
    profiles = []
    for i, psi in enumerate(psis):
        dirv = np.array([math.sin(psi), math.cos(psi)])
        pts = []
        for k, z in enumerate(zs):
            r = Rm[i, k] + (max(0.0, (z_nb - 0.12) - z)) * flare
            pts.append((cxy[0] + r * dirv[0], cxy[1] + r * dirv[1], z))
        pts = np.array(pts)
        # hem height: long at the back, short over the shoulders
        k = float(smoothstep(math.radians(52), math.radians(100), abs(psi)))
        z_hem = z_bot + (sh_z - 0.10 - z_bot) * k
        # curved front hem shape: slight rise toward the sides
        z_hem += 0.05 * float(smoothstep(0.0, math.radians(52), abs(psi)))
        pts = pts[pts[:, 2] >= z_hem]
        profiles.append(pts)
    # the cape's surface radius around cxy, for the hair that lies over it (build_hair)
    zs_arr = np.asarray(zs)

    def cape_radius(psi, z):
        if abs(psi) > PSI_MAX or z > z_nb or z < z_bot:
            return None
        i = int(np.argmin(np.abs(psis - psi)))
        k = int(np.clip(np.searchsorted(-zs_arr, -z), 0, len(zs_arr) - 1))
        return float(Rm[i, k] + max(0.0, (z_nb - 0.12) - z) * flare)
    CAPE_SURFACE.update(center=cxy.copy(), z_top=z_nb, radius=cape_radius)
    NV = 56
    verts, uvs, vparam, uparam, colinfo = [], [], [], [], []
    for i, pts in enumerate(profiles):
        rp, L = resample_polyline(pts, NV)
        colinfo.append((rp, L))
    for j in range(NV):
        for i in range(NUc):
            rp, L = colinfo[i]
            verts.append(tuple(rp[j]))
            uvs.append((i / (NUc - 1) * 1.2, -j / (NV - 1) * L))
            vparam.append(j / (NV - 1))
            uparam.append(i / (NUc - 1))
    faces = grid_faces(NUc, NV)
    cape = mesh_object("Cape", verts, faces, arm, uvs, {"sm_v": vparam, "sm_u": uparam}, coll)
    # chains: columns at psi in [-CAPE_SPAN, CAPE_SPAN], root where the cloth leaves the shoulder line
    z_root = sh_z - 0.035
    psi_c = np.linspace(math.radians(CAPE_SPAN_DEG), math.radians(-CAPE_SPAN_DEG), CAPE_COLUMNS)
    cols, outs = [], []

    def column_poly(psi):
        i = np.argmin(np.abs(psis - psi))
        return profiles[i]

    for psi in psi_c:
        pts = column_poly(psi)
        below = pts[pts[:, 2] <= z_root]
        root = pts[np.argmin(np.abs(pts[:, 2] - z_root))]
        poly = np.concatenate([[root], below])
        rp, L = resample_polyline(poly, CAPE_SEGMENTS + 1)
        cols.append(rp)
        outs.append((math.sin(psi), math.cos(psi), 0.0))
    cols = clear_joints(cols, outs, "cape")
    names = add_chain_bones(arm, "cape", cols, "spine_03", outs)
    # weights from (psi, own arc position)
    W = []
    root_arc = []
    for i in range(NUc):
        rp, L = colinfo[i]
        zcol = rp[:, 2]
        jr = np.argmin(np.abs(zcol - z_root)) if zcol.min() <= z_root else NV
        root_arc.append(jr)
    # chain parameter from the arc length below the root, in segments of the nearest chain: a short
    # column (the front edges over the shoulders) must not reach the hem bones of the long ones
    seg_len = [float(np.linalg.norm(np.diff(np.asarray(c), axis=0), axis=1).mean()) for c in cols]
    for j in range(NV):
        for i in range(NUc):
            psi = psis[i]
            jr = root_arc[i]
            f = (math.radians(CAPE_SPAN_DEG) - psi) / math.radians(2 * CAPE_SPAN_DEG) * (CAPE_COLUMNS - 1)
            f = min(max(f, 0.0), CAPE_COLUMNS - 1 - 1e-6)
            c0 = int(math.floor(f))
            if jr >= NV - 1:
                s = -1.0 + (j / max(NV - 1, 1)) * 0.6
            else:
                L = colinfo[i][1]
                sl = (1 - (f - c0)) * seg_len[c0] + (f - c0) * seg_len[min(c0 + 1, CAPE_COLUMNS - 1)]
                s = min((j - jr) / (NV - 1) * L / sl, float(CAPE_SEGMENTS))
                # past the outer chains (over the shoulders) the cloth follows the torso, not the edge chain
                fade = 1.0 - float(smoothstep(math.radians(CAPE_FADE_DEG[0]), math.radians(CAPE_FADE_DEG[1]), abs(psi)))
                s = (s + 0.5) * fade - 0.5
            W.append(chain_weight("spine_03", names, (c0, min(c0 + 1, CAPE_COLUMNS - 1), f - c0), s, CAPE_SEGMENTS))
    assign_weights(cape, W)
    outer = fabric_material("Cape_Wool", (0.16, 0.012, 0.018), sheen=0.45, rough=0.86, weave_scale=1100,
                            weave_strength=0.3, twill=False, trim=None, lining=(0.022, 0.022, 0.026))
    cape.data.materials.append(outer)
    add_mods(cape, arm, solid=0.0035, subsurf=1)
    # clasps at the collar front corners
    for side, psi in (("l", PSI_MAX - 0.05), ("r", -PSI_MAX + 0.05)):
        rp = column_poly(psi)
        p = Vector(rp[3]) + Vector((0.0, -1.0, 0.0)) * 0.004
        bm = bmesh.new()
        bmesh.ops.create_cone(bm, cap_ends=True, segments=32, radius1=0.014, radius2=0.010, depth=0.005)
        rot = Vector((0, 0, 1)).rotation_difference(Vector((0.35 * math.sin(psi), -1.0, 0.25)).normalized())
        for v in bm.verts:
            v.co = rot @ v.co + p
        me = bpy.data.meshes.new("Clasp_" + side)
        bm.to_mesh(me)
        bm.free()
        o = bpy.data.objects.new("Clasp_" + side, me)
        coll.objects.link(o)
        o.parent = arm
        assign_weights(o, [{"spine_03": 1.0}] * len(me.vertices))
        bv_ = o.modifiers.new("Bevel", "BEVEL")
        bv_.width = 0.0015
        bv_.segments = 2
        am = o.modifiers.new("Armature", "ARMATURE")
        am.object = arm
        replace_material(o, metal_material("Clasp_Steel", (0.60, 0.60, 0.62), 0.25))
    info["cape"] = dict(z_root=z_root, z_bottom=z_bot, length=float(np.mean([np.linalg.norm(np.diff(c, axis=0), axis=1).sum() for c in cols])))
    return names, cols, cape


# --------------------------------------------------------------------------------------------------
# hair

def build_hair(arm, cards, bs, coll, info, n_strands, seed, quick):
    B = arm.data.bones
    head = B["head"]
    # cut the long01 cards a little below the target length (just below the shoulder blades)
    hair_cut = float(B["upperarm_l"].head_local.z) - 0.17
    bm = bmesh.new()
    bm.from_mesh(cards.data)
    loc = cards.matrix_world.inverted() @ Vector((0, 0, hair_cut - 0.05))
    bmesh.ops.bisect_plane(bm, geom=bm.verts[:] + bm.edges[:] + bm.faces[:], plane_co=loc, plane_no=(0, 0, -1),
                           clear_outer=True)
    bm.to_mesh(cards.data)
    bm.free()
    me = cards.data
    V = np.array([tuple(cards.matrix_world @ v.co) for v in me.vertices])
    # long hair lies over the cape: cards inside the cape's surface (plus the room the solver keeps
    # between the two layers) are moved out, fading in below the top of the cape
    cs = CAPE_SURFACE if CAPE_SURFACE else None
    if cs is not None:
        moved = 0
        inv = cards.matrix_world.inverted()
        for vi in range(len(V)):
            dc = V[vi, :2] - cs["center"]
            rc = float(np.hypot(dc[0], dc[1]))
            if rc < 1e-6:
                continue
            rq = cs["radius"](math.atan2(dc[0], dc[1]), float(V[vi, 2]))
            if rq is None:
                continue
            fade = float(smoothstep(cs["z_top"] + 0.02, cs["z_top"] - 0.04, float(V[vi, 2])))
            need = (rq + HAIR_LAYER_GAP - rc) * fade
            if need > 0:
                V[vi, :2] += dc / rc * need
                me.vertices[vi].co = inv @ Vector(tuple(V[vi]))
                moved += 1
        log(f"hair: {moved} card vertices moved out over the cape")
    hb = bs.P[bs.mask({"head"}) & (bs.src == bs.body_name)]
    cxy = np.array([float(np.median(hb[:, 0])), float(np.median(hb[:, 1]))])
    z_head = float(head.head_local.z)
    z_root = z_head + 0.035
    d = V[:, :2] - cxy
    psi_v = np.arctan2(d[:, 0], d[:, 1])        # 0 at the back (+Y), + toward her left (+X)
    r_v = np.hypot(d[:, 0], d[:, 1])
    HSPAN = 34.0
    psi_c = np.linspace(math.radians(HSPAN), math.radians(-HSPAN), HAIR_COLUMNS)
    cols, outs, ztip = [], [], []
    for psi in psi_c:
        sel = (np.abs(np.angle(np.exp(1j * (psi_v - psi)))) < math.radians(11)) & (V[:, 2] <= z_root + 0.01)
        Z, Rr = V[sel, 2], r_v[sel]
        zt = float(np.percentile(Z, 2))
        pts = []
        for z in np.arange(z_root, zt - 1e-6, -0.015):
            s = np.abs(Z - z) < 0.012
            if s.sum() < 3:
                continue
            r = float(np.mean(Rr[s]))
            pts.append((cxy[0] + r * math.sin(psi), cxy[1] + r * math.cos(psi), z))
        pts.append((pts[-1][0], pts[-1][1], zt))
        rp, L = resample_polyline(np.array(pts), HAIR_SEGMENTS + 1)
        cols.append(rp)
        outs.append((math.sin(psi), math.cos(psi), 0.0))
        ztip.append(zt)
    cols = clear_joints(cols, outs, "hair")
    names = add_chain_bones(arm, "hair", cols, "head", outs)
    ztip = np.array(ztip)
    W = []
    for i in range(len(V)):
        psi = psi_v[i]
        z = V[i, 2]
        f = (math.radians(HSPAN) - psi) / math.radians(2 * HSPAN) * (HAIR_COLUMNS - 1)
        f = min(max(f, 0.0), HAIR_COLUMNS - 1 - 1e-6)
        c0 = int(math.floor(f))
        zt = ztip[c0] * (1 - (f - c0)) + ztip[min(c0 + 1, HAIR_COLUMNS - 1)] * (f - c0)
        s = (z_root - z) / max(z_root - zt, 0.05) * HAIR_SEGMENTS
        w = chain_weight("head", names, (c0, min(c0 + 1, HAIR_COLUMNS - 1), f - c0), s, HAIR_SEGMENTS)
        # side and front locks (beyond ~100 deg from the back) blend to the head
        k = float(smoothstep(math.radians(60), math.radians(95), abs(psi)))
        if k > 0:
            w = {b: x * (1 - k) for b, x in w.items()}
            w["head"] = w.get("head", 0.0) + k
        W.append(w)
    assign_weights(cards, W)
    for m in list(cards.modifiers):
        cards.modifiers.remove(m)
    am = cards.modifiers.new("Armature", "ARMATURE")
    am.object = arm
    cards.add_rest_position_attribute = True
    cards.name = "HairDriver"
    info["hair"] = dict(z_root=z_root, z_cut=hair_cut, length=float(np.mean([np.linalg.norm(np.diff(c, axis=0), axis=1).sum() for c in cols])))
    strands = None
    if not quick:
        strands = make_strands(cards, coll, arm, n_strands, seed, hair_cut)
    return names, cols, strands


def make_strands(cards, coll, arm, n_children, seed, hair_cut):
    """Trace guide strands along the hair cards' texture direction and grow clumped child strands."""
    t0 = time.time()
    rng = np.random.default_rng(seed)
    me = cards.data
    me.calc_loop_triangles()
    uvl = me.uv_layers.active.data
    co = np.array([v.co[:] for v in me.vertices])
    tris = np.array([t.vertices[:] for t in me.loop_triangles])
    tl = np.array([t.loops[:] for t in me.loop_triangles])
    uv = np.array([uvl[i].uv[:] for i in range(len(uvl))])
    p0, p1, p2 = co[tris[:, 0]], co[tris[:, 1]], co[tris[:, 2]]
    u0, u1, u2 = uv[tl[:, 0]], uv[tl[:, 1]], uv[tl[:, 2]]
    e1, e2 = p1 - p0, p2 - p0
    d1, d2 = u1 - u0, u2 - u0
    det = d1[:, 0] * d2[:, 1] - d2[:, 0] * d1[:, 1]
    det[np.abs(det) < 1e-12] = 1e-12
    T = (e1 * d2[:, 1:2] - e2 * d1[:, 1:2]) / det[:, None]      # dP/du
    Bt = (e2 * d1[:, 0:1] - e1 * d2[:, 0:1]) / det[:, None]     # dP/dv
    nrm = np.cross(e1, e2)
    area = 0.5 * np.linalg.norm(nrm, axis=1)
    nrm /= np.maximum(np.linalg.norm(nrm, axis=1, keepdims=True), 1e-12)
    # which texture axis runs along the strands? the one that points down more on long cards
    wt = area * (co[tris].mean(axis=1)[:, 2] < co[:, 2].max() - 0.15)
    dz_u = np.sum(wt * np.abs(T[:, 2]) / np.maximum(np.linalg.norm(T, axis=1), 1e-9))
    dz_v = np.sum(wt * np.abs(Bt[:, 2]) / np.maximum(np.linalg.norm(Bt, axis=1), 1e-9))
    D = Bt if dz_v >= dz_u else T
    sign = -1.0 if np.sum(wt * D[:, 2]) > 0 else 1.0
    D = sign * D / np.maximum(np.linalg.norm(D, axis=1, keepdims=True), 1e-9)   # root -> tip
    bvh = BVHTree.FromPolygons([tuple(x) for x in co], [tuple(t) for t in tris])
    # seeds
    n_guides = max(400, n_children // 14)
    prob = area / area.sum()
    ti = rng.choice(len(tris), size=n_guides, p=prob)
    r1, r2 = rng.random(n_guides), rng.random(n_guides)
    sq = np.sqrt(r1)
    seeds = (1 - sq)[:, None] * p0[ti] + (sq * (1 - r2))[:, None] * p1[ti] + (sq * r2)[:, None] * p2[ti]
    step = 0.005
    guides, gnorm = [], []

    def trace(p, direction):
        pts, nrms = [], []
        p = Vector(p)
        last = p.copy()
        for _ in range(260):
            loc, n, idx, dist = bvh.find_nearest(p)
            if loc is None:
                break
            pts.append(loc.copy())
            nrms.append(n.copy())
            dvec = Vector(D[idx]) * direction
            q = loc + dvec * step
            loc2, _, _, _ = bvh.find_nearest(q)
            if loc2 is None or (loc2 - loc).length < step * 0.35:
                break
            p = loc2
        return pts, nrms

    for sp in seeds:
        up, un = trace(sp, -1.0)
        dn, dnn = trace(sp, 1.0)
        pts = list(reversed(up)) + dn[1:]
        nr = list(reversed(un)) + dnn[1:]
        if len(pts) < 8:
            continue
        arr = np.array([p[:] for p in pts])
        L = np.linalg.norm(np.diff(arr, axis=0), axis=1).sum()
        if L < 0.04:
            continue
        guides.append(arr)
        gnorm.append(np.array([n[:] for n in nr]))
    log(f"hair: {len(guides)} guide strands traced in {time.time() - t0:.1f}s")
    # children
    NP = 18
    k_per = max(1, n_children // max(len(guides), 1))
    all_pts, all_rad = [], []
    for g, gn in zip(guides, gnorm):
        rp, L = resample_polyline(g, NP)
        nn = np.array([gn[min(int(i / (NP - 1) * (len(gn) - 1)), len(gn) - 1)] for i in range(NP)])
        tan = np.gradient(rp, axis=0)
        tan /= np.maximum(np.linalg.norm(tan, axis=1, keepdims=True), 1e-9)
        nn = nn - (nn * tan).sum(1, keepdims=True) * tan
        nn /= np.maximum(np.linalg.norm(nn, axis=1, keepdims=True), 1e-9)
        bn = np.cross(tan, nn)
        t = np.linspace(0, 1, NP)
        clump = 1.0 - 0.72 * smoothstep(0.15, 0.95, t)
        for _ in range(k_per):
            a, b = rng.normal(0, 1.0, 2)
            off_b = b * 0.0055
            off_n = (abs(a) * 0.0045 + 0.0006)        # stay on the outer side of the card
            frq = rng.uniform(4, 9)
            ph = rng.uniform(0, 2 * math.pi)
            wav = 0.0012 * np.sin(frq * t * L * 6.28 / 1.0 + ph) * t
            off = (nn * (off_n * clump)[:, None] + bn * (off_b * clump + wav)[:, None])
            pts = rp + off
            zt = hair_cut + rng.uniform(-0.04, 0.05)
            below = np.nonzero(pts[:, 2] < zt)[0]
            if len(below) and below[0] >= 2:
                i = below[0]
                f = (pts[i - 1, 2] - zt) / max(pts[i - 1, 2] - pts[i, 2], 1e-9)
                pts = np.concatenate([pts[:i], [pts[i - 1] + (pts[i] - pts[i - 1]) * f]])
                pts, _ = resample_polyline(pts, NP)
            elif len(below) and below[0] < 2:
                continue
            cut = 1.0 - 0.30 * rng.random() ** 2.0
            if cut < 0.999:
                pts, _ = resample_polyline(pts[: max(3, int(round(NP * cut)))], NP)
            all_pts.append(pts)
            all_rad.append(0.00011 * (1.0 - 0.85 * t ** 1.5))
    curves = bpy.data.hair_curves.new("HairStrands")
    curves.add_curves([NP] * len(all_pts))
    pos = np.concatenate(all_pts).astype(np.float32)
    curves.position_data.foreach_set("vector", pos.ravel())
    rad = curves.attributes.get("radius") or curves.attributes.new("radius", "FLOAT", "POINT")
    rad.data.foreach_set("value", np.concatenate(all_rad).astype(np.float32))
    ob = bpy.data.objects.new("HairStrands", curves)
    coll.objects.link(ob)
    ob.parent = arm
    curves.materials.append(hair_material("Hair_Strands"))
    # deform with the driver cards
    ng = hair_deform_group()
    mod = ob.modifiers.new("FollowDriver", "NODES")
    mod.node_group = ng
    ident = [s.identifier for s in ng.interface.items_tree if getattr(s, "in_out", "") == "INPUT" and s.socket_type == "NodeSocketObject"][0]
    mod[ident] = cards
    log(f"hair: {len(all_pts)} strands, {len(pos)} points in {time.time() - t0:.1f}s")
    return ob


def hair_deform_group():
    ng = bpy.data.node_groups.get("AF_FollowDriver")
    if ng:
        return ng
    ng = bpy.data.node_groups.new("AF_FollowDriver", "GeometryNodeTree")
    ng.interface.new_socket(name="Geometry", in_out="INPUT", socket_type="NodeSocketGeometry")
    ng.interface.new_socket(name="Driver", in_out="INPUT", socket_type="NodeSocketObject")
    ng.interface.new_socket(name="Geometry", in_out="OUTPUT", socket_type="NodeSocketGeometry")
    N, L = ng.nodes, ng.links
    gi = N.new("NodeGroupInput")
    go = N.new("NodeGroupOutput")
    oi = N.new("GeometryNodeObjectInfo")
    oi.transform_space = "RELATIVE"
    L.new(gi.outputs["Driver"], oi.inputs["Object"])
    rest = N.new("GeometryNodeInputNamedAttribute")
    rest.data_type = "FLOAT_VECTOR"
    rest.inputs["Name"].default_value = "rest_position"
    pos = N.new("GeometryNodeInputPosition")
    sub = N.new("ShaderNodeVectorMath")
    sub.operation = "SUBTRACT"
    L.new(pos.outputs["Position"], sub.inputs[0])
    L.new(rest.outputs["Attribute"], sub.inputs[1])
    store = N.new("GeometryNodeStoreNamedAttribute")
    store.data_type = "FLOAT_VECTOR"
    store.domain = "POINT"
    store.inputs["Name"].default_value = "sm_disp"
    L.new(oi.outputs["Geometry"], store.inputs["Geometry"])
    L.new(sub.outputs["Vector"], store.inputs["Value"])
    setr = N.new("GeometryNodeSetPosition")
    L.new(store.outputs["Geometry"], setr.inputs["Geometry"])
    rest2 = N.new("GeometryNodeInputNamedAttribute")
    rest2.data_type = "FLOAT_VECTOR"
    rest2.inputs["Name"].default_value = "rest_position"
    L.new(rest2.outputs["Attribute"], setr.inputs["Position"])
    disp = N.new("GeometryNodeInputNamedAttribute")
    disp.data_type = "FLOAT_VECTOR"
    disp.inputs["Name"].default_value = "sm_disp"
    sns = N.new("GeometryNodeSampleNearestSurface")
    sns.data_type = "FLOAT_VECTOR"
    L.new(setr.outputs["Geometry"], sns.inputs["Mesh"])
    L.new(disp.outputs["Attribute"], sns.inputs["Value"])
    pos2 = N.new("GeometryNodeInputPosition")
    L.new(pos2.outputs["Position"], sns.inputs["Sample Position"])
    sp = N.new("GeometryNodeSetPosition")
    L.new(gi.outputs["Geometry"], sp.inputs["Geometry"])
    L.new(sns.outputs["Value"], sp.inputs["Offset"])
    L.new(sp.outputs["Geometry"], go.inputs["Geometry"])
    return ng


# --------------------------------------------------------------------------------------------------
# materials for the MPFB parts

def restyle_mpfb_materials(parts):
    if "suit" in parts:
        replace_material(parts["suit"], fabric_material("Inner_Knit", (0.030, 0.034, 0.042), sheen=0.55, rough=0.78,
                                                        weave_scale=1800, weave_strength=0.2))
    if "bodice" in parts:
        replace_material(parts["bodice"], leather_material("Bodice_Leather", (0.085, 0.045, 0.024), rough=0.46))
    if "boots" in parts:
        replace_material(parts["boots"], leather_material("Boot_Leather", (0.040, 0.026, 0.018), rough=0.42))
    body = parts.get("body")
    if body:
        for slot in body.material_slots:
            mat = slot.material
            if not mat or not mat.use_nodes:
                continue
            for n in mat.node_tree.nodes:
                if n.type == "GROUP":
                    for inp in n.inputs:
                        if inp.name == "Roughness" and not inp.is_linked:
                            inp.default_value = 0.5


# --------------------------------------------------------------------------------------------------
# checks and JSON

def leg_weight_report(arm, obs):
    rep = {}
    for ob in obs:
        if ob is None or ob.type != "MESH":
            continue
        names = {g.index: g.name for g in ob.vertex_groups}
        mx, cnt = 0.0, 0
        allowed = set()
        for v in ob.data.vertices:
            for g in v.groups:
                n = names[g.group]
                if n in LEG_BONES and g.weight > 0:
                    mx = max(mx, g.weight)
                    cnt += 1
                allowed.add(n)
        rep[ob.name] = dict(leg_max_weight=mx, leg_weighted_vertices=cnt, vertices=len(ob.data.vertices),
                            groups=sorted(x for x in allowed if not x.startswith(("skirt_", "cape_", "hair_"))))
    return rep


def bone_order(arm):
    out = []

    def rec(b):
        out.append(b)
        for c in b.children:
            rec(c)
    for b in arm.data.bones:
        if b.parent is None:
            rec(b)
    return out


def godot_rest(b):
    M = b.matrix_local
    R = C3 @ M.to_3x3()
    o = C3 @ M.translation
    # orthonormalise
    x = R.col[0].normalized()
    y = R.col[1].normalized()
    z = x.cross(y).normalized()
    x = y.cross(z).normalized()
    return [round(v, 6) for v in (*x, *y, *z, *o)]


def to_godot_point(p):
    return [p[0], p[2], -p[1]]


def write_rig_json(path, arm, chains, volumes, source, info):
    bones = []
    for b in bone_order(arm):
        bones.append(dict(name=b.name, parent=b.parent.name if b.parent else None, rest_global=godot_rest(b),
                          length=round(b.length, 5)))
    roles = dict(hips="pelvis", spine="spine_01", chest="spine_03", neck="neck_01", head="head",
                 upleg_l="thigh_l", leg_l="calf_l", foot_l="foot_l", upleg_r="thigh_r", leg_r="calf_r", foot_r="foot_r",
                 shoulder_l="clavicle_l", upperarm_l="upperarm_l", forearm_l="lowerarm_l", hand_l="hand_l",
                 shoulder_r="clavicle_r", upperarm_r="upperarm_r", forearm_r="lowerarm_r", hand_r="hand_r")
    B = arm.data.bones
    ch = {}
    for key, (names, closed, order) in chains.items():
        last = [B[c[-1]].length for c in names]
        ch[key] = dict(columns=names, end_length=round(float(np.mean(last)), 4), closed=closed, order=order,
                       end_lengths=[round(float(x), 4) for x in last])
        if key + "_hoop_open" in info:
            # per row: the most the row's cloth lets the hoop open, over the rest distance (the pleats'
            # folds; docs/DESIGN.md 3, step 4)
            ch[key]["hoop_open"] = info.pop(key + "_hoop_open")
    data = {
        "units": "m, Godot axes (+Y up, faces +Z, left = +X)",
        "source": source,
        "notes": ("rest_global = basis columns x, y, z then origin, in skeleton space. Bone local +Y points from a "
                  "joint to the next joint of its chain. end_length = length of the last chain bone, from its "
                  "origin to the hem/tip (Godot has no bone tails). 'length' per bone is the Blender bone length. "
                  "Volumes are in the named bone's local frame; radius_a/radius_b are optional taper radii."),
        "measurements": info,
        "bones": bones,
        "roles": roles,
        "chains": ch,
        "volumes": volumes,
        "skirt_drivers": SKIRT_DRIVER_VOLUMES,
    }
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    with open(path, "w", encoding="utf-8") as f:
        json.dump(data, f, indent=1)
    return data


# --------------------------------------------------------------------------------------------------

def main():
    args = parse_args()
    t0 = time.time()
    HumanService, modname, ver = import_mpfb()
    log("MPFB", modname, ver)
    build_human(HumanService)
    arm = [o for o in bpy.data.objects if o.type == "ARMATURE"][0]
    arm.name = CHAR_NAME
    parts = find_parts(arm)
    log("parts", {k: (v.name if hasattr(v, "name") else [x.name for x in v]) for k, v in parts.items()})
    meshes = [o for o in arm.children if o.type == "MESH"]
    neckline_z = open_neckline(arm, parts["body"], parts["suit"])
    bake_rest(arm, meshes)
    BONE_NAMES.update(b.name for b in arm.data.bones)
    assert arm.data.bones["thigh_l"].head_local.x > 0, "expected her left on +X"

    coll = bpy.data.collections.new("Character")
    bpy.context.scene.collection.children.link(coll)
    for o in [arm] + list(arm.children):
        for c in list(o.users_collection):
            c.objects.unlink(o)
        coll.objects.link(o)

    tight = [parts[k] for k in ("body", "suit", "bodice", "boots") if k in parts]
    bs = BodySample(tight)
    bs.body_name = parts["body"].name
    bs.bodice_name = parts["bodice"].name if "bodice" in parts else ""
    info = dict(height=float(bs.P[:, 2].max()), neckline_z=neckline_z)
    log(f"height {info['height']:.3f} m")
    volumes = measure_volumes(arm, bs)
    if args.fitted_volumes:
        # the leg volumes fit_colliders.py refitted over the course (the rest joints are cleared of the
        # shapes the solver will use, and the rig keeps them)
        with open(args.fitted_volumes, encoding="utf-8") as f:
            fitted = {v["name"]: v for v in json.load(f)["volumes"]}
        volumes = [fitted.get(v["name"], v) if v["name"].startswith(("thigh_", "shin_", "knee_")) else v for v in volumes]
        log(f"leg volumes from {args.fitted_volumes}")
    VOLUMES_WORLD[:] = volumes_world(arm, volumes)
    VOLUMES[:] = volumes
    if args.skirt_drivers:
        with open(args.skirt_drivers, encoding="utf-8") as f:
            SKIRT_DRIVER_VOLUMES[:] = json.load(f)["skirt_drivers"]
        log(f"skirt driver shapes from {args.skirt_drivers}")
    else:
        SKIRT_DRIVER_VOLUMES[:] = [v for v in volumes if v["name"] in SKIRT_DRIVERS]

    skirt_names, _, skirt = build_skirt(arm, bs, coll, info)
    cape_names, _, cape = build_cape(arm, bs, coll, info)
    hair_names, _, strands = build_hair(arm, parts["hair_cards"], bs, coll, info, args.strands, args.seed, args.quick)
    restyle_mpfb_materials(parts)
    hcm, nt, out = new_mat("Hair_Under")
    bsdf = nt.nodes.new("ShaderNodeBsdfPrincipled")
    bsdf.inputs["Base Color"].default_value = (0.035, 0.024, 0.017, 1)
    bsdf.inputs["Roughness"].default_value = 0.6
    nt.links.new(bsdf.outputs["BSDF"], out.inputs["Surface"])
    # keep the original card material's alpha so the under layer has the same silhouette
    orig = parts["hair_cards"].material_slots[0].material if parts["hair_cards"].material_slots else None
    if orig and orig.use_nodes:
        tex = [n for n in orig.node_tree.nodes if n.type == "TEX_IMAGE"]
        if tex:
            t = nt.nodes.new("ShaderNodeTexImage")
            t.image = tex[0].image
            nt.links.new(t.outputs["Alpha"], bsdf.inputs["Alpha"])
    replace_material(parts["hair_cards"], hcm)
    sm = parts["hair_cards"].modifiers.new("Shrink", "DISPLACE")
    sm.strength = -0.002
    sm.mid_level = 0.0

    for o in coll.objects:
        if o.type == "MESH" and o.name in (parts["body"].name,):
            s = o.modifiers.new("Subdivision", "SUBSURF")
            s.levels = 0
            s.render_levels = 1
    for k in ("suit", "bodice", "boots"):
        if k in parts:
            s = parts[k].modifiers.new("Subdivision", "SUBSURF")
            s.levels = 0
            s.render_levels = 1

    if "bodice" in parts:
        dm = parts["bodice"].modifiers.new("Lift", "DISPLACE")
        dm.strength = 0.0045
        dm.mid_level = 0.0
        while parts["bodice"].modifiers.find("Lift") > 0:
            parts["bodice"].modifiers.move(parts["bodice"].modifiers.find("Lift"), 0)
    build_collar(arm, bs, coll, info)

    rep = leg_weight_report(arm, [skirt, cape, parts["hair_cards"]])
    for k, v in rep.items():
        log(f"weights {k}: leg max {v['leg_max_weight']:.3f}, leg-weighted verts {v['leg_weighted_vertices']}/"
            f"{v['vertices']}, non-chain groups {v['groups']}")
    assert all(v["leg_max_weight"] == 0.0 for v in rep.values()), "leg weights on a swinging part"
    info["leg_weight_check"] = rep

    source = (f"MPFB {ver} ({RIG} rig), female, age 0.40 (~20 y), phenotype {PHENOTYPE}; MakeHuman CC0 assets: "
              f"{ASSETS['eyes']}, {ASSETS['eyebrows']}, {ASSETS['eyelashes']}, {ASSETS['hair']} (traced to strands), "
              f"skin {ASSETS['skin']}, clothes {', '.join(ASSETS['clothes'])}; skirt, belt, cape made procedurally "
              f"by scripts/character/build_character.py; arms lowered {ARM_DOWN_DEG} deg and baked into the rest pose")
    chains = {"skirt": (skirt_names, True, "front centre, then counter-clockwise seen from above (toward her left)"),
              "hair": (hair_names, False, "her left (+X) to her right"),
              "cape": (cape_names, False, "her left (+X) to her right")}
    write_rig_json(args.rig_json, arm, chains, volumes, source, info)
    os.makedirs(os.path.dirname(os.path.abspath(args.out_blend)), exist_ok=True)
    bpy.ops.wm.save_as_mainfile(filepath=os.path.abspath(args.out_blend), compress=True)
    log(f"saved {args.out_blend} and {args.rig_json} in {time.time() - t0:.1f}s")


if __name__ == "__main__":
    main()
