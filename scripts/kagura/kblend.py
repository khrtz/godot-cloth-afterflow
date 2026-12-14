"""Blender side of the KAGURA scripts (imported by render.py and check_mesh_pen.py; Blender 5.1).

* load_figure(): imports UnityCHanKAGURA.fbx with Blender's FBX importer and puts the release's PNG
  textures on the materials (the FBX points at PSDs that are not shipped);
* Rec: a recording of bench/kagura/run.gd (global transform of every bone in Godot's skeleton space);
* Poser: maps those transforms onto the Blender armature. Blender's importer gives the bones its own
  orientations, so the mapping is measured, not assumed: a similarity transform from Godot's skeleton
  space to the armature space (fitted on the 250 rest heads), then per bone the constant rotation
  between Godot's rest frame and Blender's rest bone (pose = Conv * G * Corr).

(c) Unity Technologies Japan/UCL (the figure).
"""

import json
import os

import bpy
import numpy as np
from mathutils import Matrix, Quaternion, Vector

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, "..", ".."))
CREDIT = "© Unity Technologies Japan/UCL"
TEXTURES = {"Cloth": "Body_Base.png", "FSD": "Body_Base.png", "Skin": "Skin_Base.png", "Face": "Face_Base.png",
            "Eyes": "Face_Base.png", "Headgear": "Headfgear_Base.png"}
HAIR = (0.93, 0.80, 0.52, 1.0)


def data_dir():
    return os.environ.get("AF_KAGURA_DIR") or os.path.join(REPO, "out", "kagura", "data")


def out_dir():
    return os.path.join(REPO, "out", "kagura")


def load_figure(materials=True):
    bpy.ops.wm.read_factory_settings(use_empty=True)
    bpy.ops.wm.fbx_import(filepath=os.path.join(data_dir(), "src", "Models", "FBX", "UnityCHanKAGURA.fbx"))
    arm = [o for o in bpy.data.objects if o.type == "ARMATURE"][0]
    if materials:
        tex = os.path.join(data_dir(), "src", "Models", "FBX", "Materials", "TEX", "PNG")
        for mat in bpy.data.materials:
            mat.use_nodes = True
            nt = mat.node_tree
            nt.nodes.clear()
            out = nt.nodes.new("ShaderNodeOutputMaterial")
            bsdf = nt.nodes.new("ShaderNodeBsdfPrincipled")
            bsdf.inputs["Roughness"].default_value = 0.85
            nt.links.new(bsdf.outputs[0], out.inputs[0])
            if mat.name in TEXTURES:
                t = nt.nodes.new("ShaderNodeTexImage")
                t.image = bpy.data.images.load(os.path.join(tex, TEXTURES[mat.name]), check_existing=True)
                nt.links.new(t.outputs["Color"], bsdf.inputs["Base Color"])
                nt.links.new(t.outputs["Color"], bsdf.inputs["Emission Color"])
                bsdf.inputs["Emission Strength"].default_value = 0.45
                if mat.name == "Eyes":
                    nt.links.new(t.outputs["Alpha"], bsdf.inputs["Alpha"])
            elif mat.name == "Hair":
                bsdf.inputs["Base Color"].default_value = HAIR
                bsdf.inputs["Emission Color"].default_value = HAIR
                bsdf.inputs["Emission Strength"].default_value = 0.4
            elif mat.name == "Eyes_HL":
                bsdf.inputs["Alpha"].default_value = 0.0
            if hasattr(mat, "surface_render_method"):
                mat.surface_render_method = "DITHERED"
    return arm


class Rec:
    def __init__(self, path):
        with open(path + ".json", encoding="utf-8") as f:
            self.info = json.load(f)
        n = len(self.info["bones"])
        self.data = np.fromfile(path + ".f32", dtype="<f4").reshape(-1, n, 7)
        self.bones = self.info["bones"]
        self.times = self.info["times"]

    def frame_at(self, t):
        return int(np.argmin(np.abs(np.asarray(self.times) - t)))


def _m(p, q):
    return Matrix.Translation(Vector(p)) @ Quaternion((q[3], q[0], q[1], q[2])).to_matrix().to_4x4()


class Poser:
    def __init__(self, arm, rig_json=None):
        self.arm = arm
        with open(rig_json or os.path.join(out_dir(), "rig.json"), encoding="utf-8") as f:
            rig = json.load(f)
        self.rest = {b["name"]: _m(b["global"][:3], b["global"][3:]) for b in rig["bones"]}
        names = [b.name for b in arm.data.bones if b.name in self.rest]
        src = np.array([self.rest[n].translation for n in names])
        dst = np.array([arm.data.bones[n].head_local for n in names])
        self.conv, self.fit_err = _similarity(src, dst)
        self.corr = {}
        for n in names:
            self.corr[n] = (self.conv @ self.rest[n]).inverted() @ arm.data.bones[n].matrix_local
        self.order = []
        stack = [b for b in arm.data.bones if b.parent is None]
        while stack:
            b = stack.pop(0)
            self.order.append(b.name)
            stack.extend(b.children)

    def pose(self, rec, k):
        """Pose the armature at recorded frame k."""
        idx = {n: i for i, n in enumerate(rec.bones)}
        d = rec.data[k]
        P = {}
        pb = self.arm.pose.bones
        for n in self.order:
            b = self.arm.data.bones[n]
            if n in self.corr and n in idx:
                g = d[idx[n]]
                P[n] = self.conv @ _m(g[:3], g[3:]) @ self.corr[n]
            else:
                par = P.get(b.parent.name) if b.parent else None
                P[n] = (par @ (b.parent.matrix_local.inverted() @ b.matrix_local)) if par is not None else b.matrix_local.copy()
            if b.parent is not None:
                basis = (b.matrix_local.inverted() @ b.parent.matrix_local) @ P[b.parent.name].inverted() @ P[n]
            else:
                basis = b.matrix_local.inverted() @ P[n]
            pb[n].matrix_basis = basis
        return P

    def godot_to_world(self, p):
        """A point in Godot's skeleton space -> Blender world."""
        return self.arm.matrix_world @ (self.conv @ Vector(p))


def _similarity(src, dst):
    """Least squares s, R, t with dst = s R src + t (Umeyama); returns a Matrix and the rms error."""
    ms = src.mean(0)
    md = dst.mean(0)
    a = src - ms
    b = dst - md
    U, S, Vt = np.linalg.svd(b.T @ a / len(src))
    D = np.eye(3)
    if np.linalg.det(U @ Vt) < 0:
        D[2, 2] = -1
    R = U @ D @ Vt
    s = float(np.trace(np.diag(S) @ D) / (a * a).sum(1).mean())
    t = md - s * R @ ms
    M = Matrix.Identity(4)
    for i in range(3):
        for j in range(3):
            M[i][j] = s * R[i, j]
        M[i][3] = t[i]
    err = float(np.sqrt((((s * (R @ a.T)).T + md - dst) ** 2).sum(1).mean()))
    return M, err
