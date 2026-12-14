"""Bake the reference motion (the "手本") of the cloth with Blender's cloth simulation (background only).

The reference is the yardstick for the quality of the sway (DESIGN.md, chapter 1, "揺れの質"): the same
figure, cloth and course as the Godot bench, solved offline by Blender's cloth on fine meshes, with
collisions against the body meshes and self collisions. Hair is left out.

Everything that depends on the figure (meshes, pins, colliders, fabrics, lattices) is in
bake_figures.py; this script is the same for every figure.

Run
---
    set BLENDER_USER_RESOURCES=<cache>/blender_user
    blender -b --python scripts/character/bake_reference.py -- [--figure mpfb2] [--rec <record>] \
        [--out out/bake] [--name reference] [--t0 0 --t1 15.2] [--quality 12] [--set skirt.bending=2]

Input: a bench record at 60 fps (``rec_*.json``: bones, frames with ``t``, ``phase``, ``root`` = [x, y, z,
yaw] in Godot world axes and ``pose`` = 12 floats per bone, the skeleton-space transform as in
character_rig.json). The bones the bench solves (the figure's ``solver_bone_prefixes``) are not used.
Output: ``<out>/<name>.npz`` (format in out/bake/README.md) and ``<out>/<name>_log.json``.

How it runs
-----------
* Each piece is a copy of the figure's cloth mesh (optionally resampled), moved before the cloth by its
  anchor bone (or its own skin weights), pinned where the figure says, with collisions against the
  figure's collider meshes and the pieces solved before it, and self collision.
* The body is posed frame by frame from the record and the armature object follows the root motion, so
  the cloth feels the real accelerations. Before the course a pre-roll blends from the rest pose into
  the first pose (0.75 s) and holds it (1.5 s) so the cloth starts at rest.
* Teleports and camera cuts are taken out of the root motion (the body stays where it was): a cloth
  cannot follow a 6 m jump, and Afterflow resets to its reference there anyway. Positions are written in
  skeleton space, as the bench records are.

Units and calibration (measured in Blender 5.1, background)
-----------------------------------------------------------
* Blender's cloth ignores the scene fps: at time_scale 1 one frame is 1.9/60 s. With time_scale 0.5262
  a free fall covers 1.226 m in 30 frames and 4.897 m in 60 (0.5 g t^2 at 60 fps: 1.226, 4.905).
* Vertex masses far below 0.01 kg make the solver fall wrongly (the result depends on the quality), so
  the cloth runs with a mass scale K: Blender mass per vertex = areal density x mean vertex area x K, and
  every force set here (air, wind) is scaled by the same K. Gravity is an acceleration, so the motion is
  that of the physical fabric. Blender's mass is per vertex, so where a mesh's vertices are farther
  apart the fabric is lighter per area (on the skirt the hem by ~30 % against the middle).
* Air: Blender has only a uniform drag (force = -c v per vertex: rate k = 0.317 air_damping / mass, 1/s,
  measured) and wind effectors that push along the face normal by the normal component of the wind
  (0.832 N/m^2 per unit of strength, measured; independent of the cloth's own velocity). The reference
  uses both: a weak uniform drag for the cloth's own swing, and a "relative wind" effector blowing
  against the body's motion through the air (minus the wind bone's velocity, smoothed over 0.1 s,
  capped at 5 m/s) with pressure 0.5 rho Cd v^2. The wind makes the hem trail in the run, presses the
  front onto the thighs and lifts the hem in the jump's fall.
* Fabric values and why: see FABRICS in bake_figures.py and out/bake/README.md.
"""

import bpy
import json
import math
import os
import sys
import time

import numpy as np
from mathutils import Matrix, Quaternion, Vector
from mathutils.bvhtree import BVHTree

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, "..", ".."))
sys.path.insert(0, HERE)
import render_frames as RF  # noqa: E402  (posing helpers, Godot <-> Blender axes)
import bake_figures as BF  # noqa: E402

C4 = RF.C4
C4i = RF.C4i

# ---- calibration (see the docstring) ----
TIME_SCALE = 0.5262           # one Blender cloth frame = 1/60 s
DRAG_RATE_PER_AIR = 0.317     # drag rate (1/s) = 0.317 * air_damping / vertex mass
WIND_PA_PER_STRENGTH = 0.832  # wind pressure (N/m^2 along the face normal) per unit of effector strength
VERTEX_MASS = 0.15            # Blender mass per vertex (the mass scale K follows from it)
RHO_AIR = 1.225
WIND_SMOOTH = 0.1             # s
WIND_MAX = 5.0                # m/s
PRE_BLEND = 45                # frames, rest pose -> first pose
PRE_HOLD = 90                 # frames holding the first pose


def log(*a):
    print("[bake]", *a, flush=True)


def parse_args():
    import argparse
    argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
    p = argparse.ArgumentParser()
    p.add_argument("--figure", default="mpfb2", choices=list(BF.FIGURES))
    p.add_argument("--rec")
    p.add_argument("--rig")
    p.add_argument("--blend")
    p.add_argument("--out", default=os.path.join(REPO, "out", "bake"))
    p.add_argument("--name", default="reference")
    p.add_argument("--t0", type=float, default=None)
    p.add_argument("--t1", type=float, default=None)
    p.add_argument("--quality", type=int, default=20)
    p.add_argument("--collision-quality", type=int, default=8)
    p.add_argument("--no-wind", action="store_true")
    p.add_argument("--checkpoint", type=int, default=150, help="write the frames baked so far every N frames (0: off)")
    p.add_argument("--no-self", action="store_true", help="(tests) no self collision")
    p.add_argument("--no-collision", action="store_true", help="(tests) no collision with the body")
    p.add_argument("--pieces", help="(tests) comma separated pieces to bake, default all")
    p.add_argument("--collider-thickness", type=float, help="(tests) override the figure's collider thickness")
    p.add_argument("--culling", action="store_true", help="(tests) colliders ignore the back of their faces")
    p.add_argument("--only-colliders", help="(tests) comma separated parts of collider names to keep")
    p.add_argument("--pre", type=int, nargs=2, metavar=("BLEND", "HOLD"), help="pre-roll frames (default 45 90)")
    p.add_argument("--set", action="append", default=[], help="fabric override for a piece, e.g. skirt.bending=2.0")
    return p.parse_args(argv)


# --------------------------------------------------------------------------------------------------
# root motion (Godot world axes), teleports taken out

def root_matrix(r):
    x, y, z, yaw = r
    c, s = math.cos(yaw), math.sin(yaw)
    return Matrix(((c, 0, s, x), (0, 1, 0, y), (-s, 0, c, z), (0, 0, 0, 1)))   # yaw about +Y


def continuous_roots(frames, jump_m=0.5, jump_deg=30.0):
    """Root transforms with the teleports taken out: at a jump the root stays where it was."""
    out = []
    corr = Matrix.Identity(4)
    prev = None
    for q in frames:
        R = root_matrix(q["root"])
        if prev is not None:
            d = (Vector(q["root"][:3]) - Vector(prev["root"][:3])).length
            a = abs(math.degrees((q["root"][3] - prev["root"][3] + math.pi) % (2 * math.pi) - math.pi))
            if d > jump_m or a > jump_deg:
                corr = out[-1] @ R.inverted()
                log(f"teleport at t={q['t']:.3f}: {d:.2f} m, {a:.0f} deg taken out")
        out.append(corr @ R)
        prev = q
    return out


# --------------------------------------------------------------------------------------------------
# pieces

def point_attrs(me):
    out = {}
    for a in me.attributes:
        if a.domain == "POINT" and a.data_type == "FLOAT" and not a.name.startswith((".", "position")):
            v = np.zeros(len(me.vertices), np.float32)
            a.data.foreach_get("value", v)
            out[a.name] = v.astype(np.float64)
    return out


def mesh_coords(me):
    co = np.empty(len(me.vertices) * 3, np.float32)
    me.vertices.foreach_get("co", co)
    return co.reshape(-1, 3).astype(np.float64)


def grid_faces(nu, nv, wrap_u):
    f = []
    for j in range(nv - 1):
        for i in range(nu if wrap_u else nu - 1):
            i1 = (i + 1) % nu
            f.append((j * nu + i, j * nu + i1, (j + 1) * nu + i1, (j + 1) * nu + i))
    return f


def resample_grid(P, nu, nv, nu2, nv2, wrap_u):
    """Bilinear resampling of a lattice stored row by row (P[j * nu + i])."""
    G = P.reshape(nv, nu, -1)
    us = np.arange(nu2) * (nu / nu2 if wrap_u else (nu - 1) / (nu2 - 1))
    vs = np.linspace(0, nv - 1, nv2)
    i0 = np.floor(us).astype(int)
    fu = (us - i0)[None, :, None]
    i1 = (i0 + 1) % nu if wrap_u else np.minimum(i0 + 1, nu - 1)
    j0 = np.minimum(np.floor(vs).astype(int), nv - 2)
    fv = (vs - j0)[:, None, None]
    j1 = j0 + 1
    a = G[j0][:, i0] * (1 - fu) + G[j0][:, i1] * fu
    b = G[j1][:, i0] * (1 - fu) + G[j1][:, i1] * fu
    return (a * (1 - fv) + b * fv).reshape(nu2 * nv2, -1)


def resample_columns(P, nu, nv, spacing, col_step=1):
    """A lattice stored row by row whose columns have their own lengths (the cape: long at the back, short
    over the shoulders) -> each column resampled at about `spacing` along its own arc, neighbouring
    columns joined by a strip of triangles (advancing on the side with the lower relative arc position).
    Returns the resampled per-vertex data and the triangles."""
    G = P.reshape(nv, nu, -1)[:, ::col_step]
    nu = G.shape[1]
    cols, rel, start = [], [], []
    n0 = 0
    for i in range(nu):
        c = G[:, i]
        s = np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(c[:, :3], axis=0), axis=1))])
        n = max(2, int(round(s[-1] / spacing)) + 1)
        t = np.linspace(0.0, s[-1], n)
        cols.append(np.stack([np.interp(t, s, c[:, k]) for k in range(c.shape[1])], axis=1))
        rel.append(t / s[-1])
        start.append(n0)
        n0 += n
    tris = []
    for i in range(nu - 1):
        a, b = 0, 0
        ra, rb = rel[i], rel[i + 1]
        A, Bs = start[i], start[i + 1]
        while a < len(ra) - 1 or b < len(rb) - 1:
            if b == len(rb) - 1 or (a < len(ra) - 1 and ra[a + 1] <= rb[b + 1]):
                tris.append((A + a, A + a + 1, Bs + b))
                a += 1
            else:
                tris.append((A + a, Bs + b + 1, Bs + b))
                b += 1
    return np.concatenate(cols, axis=0), tris


def geodesic_within(P, tris, seed, dist):
    """Vertices within `dist` (along the mesh edges) of the seed vertices."""
    import heapq
    if dist <= 0:
        return seed.copy()
    nb = [[] for _ in range(len(P))]
    for a, b in np.concatenate([tris[:, [0, 1]], tris[:, [1, 2]], tris[:, [2, 0]]]):
        L = float(np.linalg.norm(P[a] - P[b]))
        nb[a].append((b, L))
        nb[b].append((a, L))
    d = np.full(len(P), np.inf)
    h = []
    for i in np.nonzero(seed)[0]:
        d[i] = 0.0
        h.append((0.0, int(i)))
    heapq.heapify(h)
    while h:
        di, i = heapq.heappop(h)
        if di > d[i] or di > dist:
            continue
        for j, L in nb[i]:
            if di + L < d[j]:
                d[j] = di + L
                heapq.heappush(h, (d[j], j))
    return d <= dist


def build_piece(spec, arm, coll, rig):
    src = bpy.data.objects[spec["source"]]
    M = arm.matrix_world.inverted() @ src.matrix_world
    if spec.get("resample"):
        r = spec["resample"]
        P = mesh_coords(src.data) @ np.array(M.to_3x3()).T + np.array(M.translation)
        uv = np.zeros((len(P), 2))
        lay = src.data.uv_layers.active
        for l in src.data.loops:
            uv[l.vertex_index] = lay.data[l.index].uv
        attrs = point_attrs(src.data)
        an = sorted(attrs)
        nv = len(P) // r["nu_src"]
        data = np.concatenate([P, uv] + [attrs[k][:, None] for k in an], axis=1)
        if r.get("spacing"):
            R, faces = resample_columns(data, r["nu_src"], nv, r["spacing"], r.get("col_step", 1))
        else:
            R = resample_grid(data, r["nu_src"], nv, r["nu"], r["nv"], r["wrap_u"])
            faces = grid_faces(r["nu"], r["nv"], r["wrap_u"])
        verts = R[:, :3]
        me = bpy.data.meshes.new("Ref_" + spec["name"])
        me.from_pydata([tuple(v) for v in verts], [], faces)
        me.update()
        lay2 = me.uv_layers.new(name="UVMap")
        lv = np.array([l.vertex_index for l in me.loops])
        lay2.data.foreach_set("uv", R[:, 3:5].astype(np.float32)[lv].ravel())
        for j, k in enumerate(an):
            at = me.attributes.new(k, "FLOAT", "POINT")
            at.data.foreach_set("value", R[:, 5 + j].astype(np.float32))
        me.polygons.foreach_set("use_smooth", [True] * len(me.polygons))
        for m in src.data.materials:
            me.materials.append(m)
        ob = bpy.data.objects.new("Ref_" + spec["name"], me)
    else:
        me = src.data.copy()
        me.name = "Ref_" + spec["name"]
        me.transform(M)
        ob = bpy.data.objects.new("Ref_" + spec["name"], me)
        if me.shape_keys:
            ob.shape_key_clear()
    coll.objects.link(ob)
    ob.parent = arm
    ob.matrix_parent_inverse = Matrix.Identity(4)
    ob.matrix_basis = Matrix.Identity(4)
    me = ob.data
    P = mesh_coords(me)
    attrs = point_attrs(me)
    # pin weights (from the source's vertex group, or the figure's function)
    pin = spec["pin"]
    if isinstance(pin, dict):
        if spec.get("resample"):
            raise ValueError("a vertex group pin needs the source mesh as it is (no resample)")
        g = src.vertex_groups[pin["group"]].index
        w = np.zeros(len(P))
        for v in src.data.vertices:
            for e in v.groups:
                if e.group == g:
                    w[v.index] = e.weight
    else:
        w = np.asarray(pin(P, attrs, rig), np.float64)
    # deformation before the cloth
    if not spec.get("resample"):
        for vg in src.vertex_groups:      # the copied mesh keeps the weights by group index
            ob.vertex_groups.new(name=vg.name)
    if spec["anchor"] != "source":
        ob.vertex_groups.clear()          # removes the copied weights too
        ob.vertex_groups.new(name=spec["anchor"]).add(list(range(len(P))), 1.0, "REPLACE")
    vp = ob.vertex_groups.new(name="AF_pin")
    for i in np.nonzero(w > 1e-4)[0]:
        vp.add([int(i)], float(w[i]), "REPLACE")
    # no self collision on the pinned band and a margin below it (spec "self_margin", along the cloth):
    # there the cloth lies on the body under the belt or the collar, the body collision presses the pleats
    # together and the self collision pushes them apart again, stretching the edges by up to 60 %
    me.calc_loop_triangles()
    tris_ = np.array([tuple(t.vertices) for t in me.loop_triangles], np.int32)
    near = geodesic_within(P, tris_, w > 0.5, spec.get("self_margin", 0.0))
    vx = ob.vertex_groups.new(name="AF_noself")
    vx.add([int(i) for i in np.nonzero(near)[0]], 1.0, "REPLACE")
    am = ob.modifiers.new("Armature", "ARMATURE")
    am.object = arm
    me.calc_loop_triangles()
    tris = np.array([tuple(t.vertices) for t in me.loop_triangles], np.int32)
    return ob, dict(rest=P, pin=w, attrs=attrs, tris=tris)


def surface_area(P, tris):
    return float(0.5 * np.linalg.norm(np.cross(P[tris[:, 1]] - P[tris[:, 0]], P[tris[:, 2]] - P[tris[:, 0]]), axis=1).sum())


def setup_cloth(ob, info, fab, coll, quality, cquality, n_frames):
    cm = ob.modifiers.new("Cloth", "CLOTH")
    s = cm.settings
    area = surface_area(info["rest"], info["tris"])
    area_v = area / len(info["rest"])
    K = VERTEX_MASS / (fab["density"] * area_v)
    drag_coef = 0.5 * RHO_AIR * fab["drag_cd"] * fab["drag_v"] * 0.5      # N s / m^3
    drag_rate = drag_coef / fab["density"]                                  # 1/s
    s.quality = quality
    s.time_scale = TIME_SCALE
    s.mass = VERTEX_MASS
    s.air_damping = drag_rate * VERTEX_MASS / DRAG_RATE_PER_AIR
    s.bending_model = "ANGULAR"
    s.tension_stiffness = s.tension_stiffness_max = fab["tension"]
    s.compression_stiffness = s.compression_stiffness_max = fab["compression"]
    s.shear_stiffness = s.shear_stiffness_max = fab["shear"]
    s.bending_stiffness = s.bending_stiffness_max = fab["bending"]
    s.tension_damping = s.compression_damping = fab["tension_damping"]
    s.shear_damping = fab["shear_damping"]
    s.bending_damping = fab["bending_damping"]
    s.vertex_group_mass = "AF_pin"
    s.pin_stiffness = 5.0
    s.effector_weights.gravity = 1.0
    s.effector_weights.all = 1.0
    c = cm.collision_settings
    c.use_collision = True
    c.collection = coll
    c.distance_min = fab["distance"]
    c.collision_quality = cquality
    c.friction = fab["friction"]
    c.use_self_collision = True
    c.self_distance_min = fab["self_distance"]
    c.self_friction = fab["self_friction"]
    c.vertex_group_self_collisions = "AF_noself"
    c.impulse_clamp = fab.get("impulse_clamp", 0.0)
    c.self_impulse_clamp = fab.get("self_impulse_clamp", 0.0)
    pc = cm.point_cache
    pc.frame_start = 1
    pc.frame_end = n_frames + 2
    return cm, dict(K=K, area_m2=area, mass_kg=fab["density"] * area, mean_vertex_area_m2=area_v,
                    drag_rate_per_s=drag_rate, air_damping=s.air_damping, vertices=len(info["rest"]))


def collider_object(entry, arm, coll):
    """A collider: an object of the figure by name, or a proxy made from one:
    dict(source=<mesh>, decimate=<ratio>, bones=<prefixes>): a copy skinned like the source, keeping only
    the vertices whose strongest weight is on a bone starting with one of the prefixes, decimated."""
    if isinstance(entry, str):
        return bpy.data.objects[entry]
    src = bpy.data.objects[entry["source"]]
    name = "AF_Collider_" + entry.get("name", src.name)
    ob = bpy.data.objects.get(name)
    if ob:
        return ob
    me = src.data.copy()
    me.name = name
    ob = bpy.data.objects.new(name, me)
    coll.objects.link(ob)
    ob.parent = src.parent
    ob.matrix_parent_inverse = src.matrix_parent_inverse.copy()
    ob.matrix_basis = src.matrix_basis.copy()
    for vg in src.vertex_groups:
        ob.vertex_groups.new(name=vg.name)
    if entry.get("bones"):
        names = [vg.name for vg in src.vertex_groups]
        bones = set(b.name for b in arm.data.bones)
        drop = []
        for v in me.vertices:
            gs = [e for e in v.groups if names[e.group] in bones]   # skin weights only
            if not gs:
                drop.append(v.index)
                continue
            g = max(gs, key=lambda e: e.weight)
            if not names[g.group].startswith(tuple(entry["bones"])):
                drop.append(v.index)
        import bmesh
        bm = bmesh.new()
        bm.from_mesh(me)
        bm.verts.ensure_lookup_table()
        bmesh.ops.delete(bm, geom=[bm.verts[i] for i in drop], context="VERTS")
        bm.to_mesh(me)
        bm.free()
    for m in src.modifiers:
        if m.type == "ARMATURE":
            am = ob.modifiers.new("Armature", "ARMATURE")
            am.object = m.object
    if entry.get("decimate"):
        d = ob.modifiers.new("Decimate", "DECIMATE")
        d.ratio = entry["decimate"]
    ob.hide_render = True
    return ob


def add_collision(ob, thickness, friction=2.0):
    if not any(m.type == "COLLISION" for m in ob.modifiers):
        ob.modifiers.new("Collision", "COLLISION")
    cs = ob.collision
    cs.thickness_outer = thickness
    cs.thickness_inner = 0.02
    cs.cloth_friction = friction
    cs.damping = 0.1
    # culling (ignore the back of faces) crumples the skirt onto the legs within 0.5 s of standing still
    # (hem radius 23.6 -> 14.9 cm, edges stretched 2.5x): the bodysuit is an open mesh; both sides it is
    cs.use_culling = False


# --------------------------------------------------------------------------------------------------
# lattice points on the simulated surface

def lattice_rest_points(arm, rig, lat):
    B = arm.data.bones
    cols = rig["chains"][lat["chain"]]["columns"]
    rows = lat["rows"]
    heads = np.array([[tuple(B[n].head_local) for n in col] for col in cols])
    if rows == "heads":
        return heads
    if rows == "heads+tip":
        tips = np.array([[tuple(B[col[-1]].tail_local)] for col in cols])
        return np.concatenate([heads, tips], axis=1)
    out = []
    for col in heads:
        s = np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(col, axis=0), axis=1))])
        tgt = np.linspace(0.0, s[-1], int(rows))
        out.append(np.stack([np.interp(tgt, s, col[:, k]) for k in range(3)], axis=1))
    return np.array(out)


def embed(points, verts, tris):
    """Closest point of the rest surface: triangle vertex indices, barycentric weights, and the signed
    rest offset along the surface normal (reported, not applied)."""
    tree = BVHTree.FromPolygons([tuple(v) for v in verts], [tuple(int(i) for i in t) for t in tris])
    shp = points.shape[:-1]
    idx = np.zeros(shp + (3,), np.int32)
    w = np.zeros(shp + (3,), np.float64)
    off = np.zeros(shp, np.float64)
    for k in np.ndindex(*shp):
        p = Vector(points[k])
        loc, nrm, ti, _ = tree.find_nearest(p)
        t = tris[ti]
        a, b, c = verts[t[0]], verts[t[1]], verts[t[2]]
        v0, v1, v2 = b - a, c - a, np.array(loc) - a
        d00, d01, d11, d20, d21 = v0 @ v0, v0 @ v1, v1 @ v1, v2 @ v0, v2 @ v1
        den = d00 * d11 - d01 * d01
        wv = (d11 * d20 - d01 * d21) / den
        ww = (d00 * d21 - d01 * d20) / den
        idx[k] = t
        w[k] = (1 - wv - ww, wv, ww)
        off[k] = (p - loc).dot(nrm)
    return idx, w, off


# --------------------------------------------------------------------------------------------------

def blend_basis(target, w):
    if w >= 1.0:
        return target
    loc, rot, sca = target.decompose()
    return Matrix.LocRotScale(loc * w, Quaternion().slerp(rot, w), Vector((1, 1, 1)).lerp(sca, w))


def main():
    a = parse_args()
    fig = BF.FIGURES[a.figure]
    fabrics = {p["name"]: dict(BF.FABRICS[p["fabric"]]) for p in fig["pieces"]}
    for kv in a.set:
        k, v = kv.split("=")
        g, p = k.split(".")
        fabrics[g][p] = float(v)
    global PRE_BLEND, PRE_HOLD
    if a.pre:
        PRE_BLEND, PRE_HOLD = a.pre
    specs = [p for p in fig["pieces"] if not a.pieces or p["name"] in a.pieces.split(",")]
    rec_path = a.rec or fig["record"]
    blend = a.blend or fig["blend"]
    t_start = time.time()
    bpy.ops.wm.open_mainfile(filepath=os.path.abspath(blend))
    with open(a.rig or fig["rig"], encoding="utf-8") as f:
        rig = json.load(f)
    log("reading", rec_path)
    with open(rec_path, encoding="utf-8") as f:
        rec = json.load(f)
    names = rec["bones"]
    frames = rec["frames"]
    if a.t0 is not None:
        frames = [q for q in frames if q["t"] >= a.t0 - 1e-6]
    if a.t1 is not None:
        frames = [q for q in frames if q["t"] <= a.t1 + 1e-6]
    body_idx = [i for i, n in enumerate(names) if not n.startswith(tuple(fig["solver_bone_prefixes"]))]
    body_names = [names[i] for i in body_idx]
    n_rec = len(frames)
    n_total = PRE_BLEND + PRE_HOLD + n_rec

    sc = bpy.context.scene
    sc.render.fps = 60
    sc.render.fps_base = 1.0
    arm = bpy.data.objects[fig["armature"]]
    for n in fig["hide"]:
        o = bpy.data.objects.get(n)
        if o:
            o.hide_viewport = True
            o.hide_render = True
    for o in bpy.data.objects:
        for m in getattr(o, "modifiers", []):
            if m.type in ("SUBSURF", "SOLIDIFY", "NODES"):
                m.show_viewport = False
    sim_coll = bpy.data.collections.new("AF_Sim")
    sc.collection.children.link(sim_coll)
    collider_sets = {}
    for set_name, entries in fig["collider_sets"].items():
        pairs = [(e, collider_object(e, arm, sim_coll)) for e in entries]
        if a.only_colliders:
            pairs = [(e, o) for e, o in pairs if any(k in o.name for k in a.only_colliders.split(","))]
        collider_sets[set_name] = [o for _, o in pairs]
        for e, o in pairs:
            th = e.get("thickness") if isinstance(e, dict) else None
            add_collision(o, th or a.collider_thickness or fig["collider_thickness"])
            o.collision.use_culling = a.culling
            log(f"collider {o.name}: {len(o.data.vertices)} vertices"
                + (f", decimated to {o.modifiers['Decimate'].ratio:.2f}" if "Decimate" in o.modifiers else ""))
    pieces = {}
    for spec in specs:
        ob, info = build_piece(spec, arm, sim_coll, rig)
        cc = bpy.data.collections.new("AF_Colliders_" + spec["name"])
        for c in spec["colliders"]:
            if c in collider_sets:
                for o in collider_sets[c]:
                    cc.objects.link(o)
            elif c in pieces:
                cc.objects.link(pieces[c]["ob"])
        cm, phys = setup_cloth(ob, info, fabrics[spec["name"]], cc, a.quality, a.collision_quality, n_total)
        cm.collision_settings.use_self_collision = not a.no_self
        cm.collision_settings.use_collision = not a.no_collision
        if spec.get("collide_as"):
            add_collision(ob, spec["collide_as"])   # after the cloth: later pieces see the solved piece
        tri = info["tris"]
        e = np.unique(np.sort(np.concatenate([tri[:, [0, 1]], tri[:, [1, 2]], tri[:, [2, 0]]]), axis=1), axis=0)
        e_rest = info["rest"]
        pieces[spec["name"]] = dict(ob=ob, info=info, cm=cm, phys=phys, spec=spec, e=e,
                                    e_len=np.linalg.norm(e_rest[e[:, 0]] - e_rest[e[:, 1]], axis=1),
                                    out=np.zeros((n_rec, len(info["rest"]), 3), np.float32))
        log(f"{spec['name']}: {phys['vertices']} vertices, {phys['area_m2']:.3f} m^2, {phys['mass_kg']:.3f} kg, "
            f"K {phys['K']:.0f}, drag {phys['drag_rate_per_s']:.2f}/s")

    # relative wind: one effector; each piece's weight = (K, Cd) against the first piece's
    first = specs[0]["name"]
    K_ref, cd_ref = pieces[first]["phys"]["K"], fabrics[first]["wind_cd"]
    wind = None
    if not a.no_wind:
        bpy.ops.object.effector_add(type="WIND", location=(0, 0, 0))
        wind = bpy.context.object
        wind.name = "AF_RelativeWind"
        wind.field.flow = 0.0
        wind.field.strength = 0.0
        for n, p in pieces.items():
            p["cm"].settings.effector_weights.wind = p["phys"]["K"] / K_ref * fabrics[n]["wind_cd"] / cd_ref

    roots_sim = continuous_roots(frames)
    wb = names.index(fig["wind_bone"])
    wpos = np.array([np.array(Rg @ Vector(q["pose"][wb * 12 + 9: wb * 12 + 12])) for q, Rg in zip(frames, roots_sim)])
    dt = 1.0 / 60.0
    vel = np.gradient(wpos, dt, axis=0) if n_rec > 1 else np.zeros_like(wpos)
    k = max(1, int(round(WIND_SMOOTH / dt)))
    ker = np.ones(2 * k + 1) / (2 * k + 1)
    vel = np.stack([np.convolve(np.pad(vel[:, j], k, mode="edge"), ker, "valid") for j in range(3)], axis=1)

    def pose_dict(q):
        P = q["pose"]
        return {n: RF.godot_to_blender(P[i * 12: i * 12 + 12]) for i, n in zip(body_idx, body_names)}

    to_g = np.array(C4.to_3x3())

    def godot(P):
        return (np.asarray(P) @ to_g.T).astype(np.float32)

    def save(n_done, bake_s):
        """Write the frames baked so far (a checkpoint, or all of them at the end)."""
        arrays = {}
        lat_names = []
        for lat in fig["lattices"]:
            if lat["piece"] not in pieces:
                continue
            p = pieces[lat["piece"]]
            pts = lattice_rest_points(arm, rig, lat)
            idx, w, off = embed(pts, p["info"]["rest"], p["info"]["tris"])
            X = (p["out"][:n_done, idx.reshape(-1, 3)] * w.reshape(1, -1, 3, 1)).sum(axis=2)
            n = f"{lat['chain']}_{pts.shape[0]}x{pts.shape[1]}"
            lat_names.append(n)
            arrays[f"grid_{n}"] = X.reshape((n_done,) + pts.shape).astype(np.float32)
            arrays[f"grid_rest_{n}"] = godot(pts)
            arrays[f"embed_{n}_tri"] = idx
            arrays[f"embed_{n}_w"] = w.astype(np.float32)
            arrays[f"embed_{n}_offset"] = off.astype(np.float32)
            log(f"lattice {n}: {pts.shape[0]} x {pts.shape[1]}, rest offset from the surface median "
                f"{np.median(np.abs(off)) * 1000:.1f} mm, max {np.abs(off).max() * 1000:.1f} mm")
        for n, p in pieces.items():
            me = p["ob"].data
            sizes = np.array([len(f.vertices) for f in me.polygons], np.int32)
            fv = np.empty(len(me.loops), np.int32)
            me.loops.foreach_get("vertex_index", fv)
            uv = np.empty(len(me.loops) * 2, np.float32)
            me.uv_layers.active.data.foreach_get("uv", uv)
            mi = np.empty(len(me.polygons), np.int32)
            me.polygons.foreach_get("material_index", mi)
            arrays[n] = p["out"][:n_done]
            arrays[f"{n}_rest"] = godot(p["info"]["rest"])
            arrays[f"{n}_face_sizes"] = sizes
            arrays[f"{n}_face_verts"] = fv
            arrays[f"{n}_loop_uv"] = uv.reshape(-1, 2)
            arrays[f"{n}_material_index"] = mi
            arrays[f"{n}_materials"] = np.array([m.name for m in me.materials])
            arrays[f"{n}_pin"] = p["info"]["pin"].astype(np.float32)
            arrays[f"{n}_tris"] = p["info"]["tris"]
            for an, v in p["info"]["attrs"].items():
                arrays[f"{n}_attr_{an}"] = v.astype(np.float32)
        params = dict(figure=a.figure, fabrics=fabrics, time_scale=TIME_SCALE, vertex_mass=VERTEX_MASS, quality=a.quality,
                      collision_quality=a.collision_quality, collider_thickness=fig["collider_thickness"],
                      pre_blend=PRE_BLEND, pre_hold=PRE_HOLD, wind=not a.no_wind, wind_smooth_s=WIND_SMOOTH,
                      wind_max=WIND_MAX, pieces={n: dict(p["phys"], source=p["spec"]["source"], anchor=p["spec"]["anchor"],
                                                         colliders=p["spec"]["colliders"], solidify=p["spec"].get("solidify", 0.0))
                                                 for n, p in pieces.items()},
                      rec=os.path.relpath(rec_path, REPO), blender=bpy.app.version_string, bake_seconds=bake_s,
                      frames=n_done, frames_planned=n_rec, preroll_frames=PRE_BLEND + PRE_HOLD)
        os.makedirs(a.out, exist_ok=True)
        path = os.path.join(a.out, a.name + ".npz")
        np.savez_compressed(
            path, t=np.array([q["t"] for q in frames[:n_done]]), phase=np.array([q["phase"] for q in frames[:n_done]]),
            root=np.array([q["root"] for q in frames[:n_done]], np.float64),
            root_sim=np.array([[R[0][3], R[1][3], R[2][3], math.atan2(R[0][2], R[2][2])] for R in roots_sim[:n_done]]),
            pieces=np.array(list(pieces)), lattices=np.array(lat_names),
            body_bones=np.array(body_names),
            body_pose=np.array([[q["pose"][i * 12: i * 12 + 12] for i in body_idx] for q in frames[:n_done]], np.float32),
            step_seconds=np.array(step_times, np.float32), params=np.array(json.dumps(params)), **arrays)
        with open(os.path.join(a.out, a.name + "_log.json"), "w", encoding="utf-8") as f:
            json.dump(dict(params=params, frames=stats), f, indent=1)
        log(f"wrote {path} ({n_done}/{n_rec} frames, {os.path.getsize(path) / 1e6:.1f} MB), "
            f"total {(time.time() - t_start) / 60:.1f} min")




    RF.apply_pose(arm, pose_dict(frames[0]))
    first_basis = {pb.name: pb.matrix_basis.copy() for pb in arm.pose.bones}
    step_times, stats = [], []
    sc.frame_start = 1
    sc.frame_end = n_total
    sc.frame_set(1)
    t_loop = time.time()
    for bf in range(1, n_total + 1):
        k_rec = bf - 1 - PRE_BLEND - PRE_HOLD
        if k_rec < 0:
            w = min(1.0, (bf - 1) / PRE_BLEND)
            w = w * w * (3 - 2 * w)
            for pb in arm.pose.bones:
                pb.matrix_basis = blend_basis(first_basis[pb.name], w)
            Rg = roots_sim[0]
            v = np.zeros(3)
        else:
            RF.apply_pose(arm, pose_dict(frames[k_rec]))
            Rg = roots_sim[k_rec]
            v = vel[k_rec]
        arm.matrix_world = C4i @ Rg @ C4
        if wind is not None:
            vg = Vector(v)
            sp = min(vg.length, WIND_MAX)
            if sp > 1e-3:
                dirb = (C4i.to_3x3() @ (-vg)).normalized()       # against the motion, Blender axes
                wind.rotation_euler = dirb.to_track_quat("Z", "Y").to_euler()
                wind.location = (arm.matrix_world @ Vector((0, 0, 1.0))) - dirb * 3.0
                wind.field.strength = 0.5 * RHO_AIR * cd_ref * sp * sp * K_ref / WIND_PA_PER_STRENGTH
            else:
                wind.field.strength = 0.0
        t0 = time.time()
        sc.frame_set(bf)
        step_times.append(time.time() - t0)
        if k_rec < 0:
            if bf % 10 == 0:
                log(f"pre-roll {bf}/{PRE_BLEND + PRE_HOLD} step {step_times[-1]:.2f}s")
            continue
        dg = bpy.context.evaluated_depsgraph_get()
        Mg = Rg.inverted() @ C4                       # world (Blender) -> skeleton space (Godot)
        st = dict(t=frames[k_rec]["t"], step_s=step_times[-1])
        for n, p in pieces.items():
            ev = p["ob"].evaluated_get(dg)
            me = ev.to_mesh()
            co = mesh_coords(me)
            ev.to_mesh_clear()
            M = np.array(Mg @ ev.matrix_world)
            p["out"][k_rec] = co @ M[:3, :3].T + M[:3, 3]
            st[f"max_speed_{n}"] = float(np.linalg.norm(p["out"][k_rec] - p["out"][k_rec - 1], axis=1).max() * 60) \
                if k_rec else 0.0
            X = p["out"][k_rec]
            st[f"stretch_{n}"] = float((np.linalg.norm(X[p["e"][:, 0]] - X[p["e"][:, 1]], axis=1) / p["e_len"]).max())
        stats.append(st)
        bad = [n for n in pieces if st[f"stretch_{n}"] > 3.0 or st[f"max_speed_{n}"] > 15.0]
        if bad:
            log(f"WARNING t={st['t']:.3f}: " + ", ".join(
                f"{n} stretch {st['stretch_' + n]:.1f} speed {st['max_speed_' + n]:.1f} m/s" for n in bad))
        if a.checkpoint and k_rec and k_rec % a.checkpoint == 0:
            save(k_rec + 1, time.time() - t_loop)
        if k_rec % 30 == 0:
            el = time.time() - t_loop
            sp_s = " ".join(f"{n} {st['max_speed_' + n]:5.2f} (stretch {st['stretch_' + n]:.2f})" for n in pieces)
            log(f"t={st['t']:6.3f} {frames[k_rec]['phase']:8s} step {step_times[-1]:.2f}s max speed {sp_s} m/s "
                f"elapsed {el / 60:.1f} min")
    bake_s = time.time() - t_loop
    log(f"baked {n_total} frames in {bake_s / 60:.1f} min ({bake_s / n_total:.2f} s per frame)")
    save(n_rec, bake_s)


if __name__ == "__main__":
    main()
