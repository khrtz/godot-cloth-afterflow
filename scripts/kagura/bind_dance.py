"""Bind the KAGURA dance to the figure's bones, and check the whole dance.

    godot --headless --path . -s bench/kagura/dump_rig.gd      (writes rig.json, dance.json, dance_raw.f32)
    python scripts/kagura/bind_dance.py [--out out/kagura]

Why not copy the rotations. The dance file holds 50 nodes with the same names as the figure's body
bones, and for most of them the same local axes: the offset of every child, in its parent's frame, is
the same in both files to 1e-6 m (so the frames agree, roll included). A few do not: the thighs (the
knee is along +Y in the dance, along +X on the figure), the first segments of the right fingers (turned
half a turn), the right thumb's middle segment, and slightly the neck and the shoulders. The dance file
has no rest pose: its default pose is the dance's first frame (the hips 7 cm off the figure's, arms
lowered), so a correction measured against it (bind2.py's way: default pose against the figure's rest)
carries that pose difference into every frame.

So the correction K_b of each bone is a change of local axes, measured from the skeleton itself:

* the children's offsets agree: K = identity;
* they differ by less than 30 degrees (neck, shoulders): the shortest rotation that takes the figure's
  child offset to the dance's;
* more (thighs, right finger segments): the rotation that takes the child offset across, turned about
  it by the angle that leaves the least twist of the child joint over the whole dance (knees and
  finger joints are hinges; the figure's rest has them straight, so its twist from rest is ~0).

Then on every frame, with A_b the dance node's global transform: global rotation of the figure's bone
= A_b * K_b; positions are the figure's own bone offsets, the hips' from the dance. K only changes the
bone's own roll: the child joint lands where the dance puts it whatever the roll (the child offset is
mapped exactly).

Writes <out>/dance_bound.f32 (per 60 Hz frame and per bound bone a local rotation of the figure's bone,
x y z w, then the CH_Hips local position; float32) and dance_bound.json (bone names, the corrections,
the checks below).

Checks over all 17,256 frames:
* joint positions against the dance's own (they differ only by the offsets the figure has differently);
* twist of every limb joint from the figure's rest (a wrong roll shows as a steady twist);
* the lowest foot and toe heights (floor) and the facing (hips forward axis, yaw).

Floor: the dance's planted foot joints stand about 3.5 cm higher than the figure's rest foot joints,
but the figure's rest is not standing on y = 0: its platform sandals reach 3.5 cm below the origin (the
FBX's bounding box goes to -5.6 cm). With the dance as it is, the soles meet y = 0 (check_mesh_pen.py
measures the feet against the floor), so the dance is not moved (--floor-offset to change it).
"""

import argparse
import json
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import kq  # noqa: E402

REPO = os.path.abspath(os.path.join(HERE, "..", ".."))
MATCH_M = 0.001
SMALL_DEG = 30.0
LIMB_JOINTS = ["CH_Shin_L", "CH_Shin_R", "CH_Foot_L", "CH_Foot_R", "CH_For_L", "CH_For_R", "CH_Hand_L",
               "CH_Hand_R", "CH_Uppe_L", "CH_Uppe_R", "CH_Thigh_L", "CH_Thigh_R"]


def load(out):
    with open(os.path.join(out, "rig.json"), encoding="utf-8") as f:
        rig = json.load(f)
    with open(os.path.join(out, "dance.json"), encoding="utf-8") as f:
        dance = json.load(f)
    n = len(dance["nodes"])
    raw = np.fromfile(os.path.join(out, "dance_raw.f32"), dtype="<f4").reshape(dance["frames"], n * 4 + 3)
    rot = raw[:, :n * 4].reshape(-1, n, 4).astype(np.float64)
    hips = raw[:, n * 4:].astype(np.float64)
    return rig, dance, rot, hips


def anim_globals(dance, rot, hips):
    nodes = dance["nodes"]
    F, n = rot.shape[:2]
    gp = np.zeros((F, n, 3))
    gq = np.zeros((F, n, 4))
    for i, nd in enumerate(nodes):
        p, _ = kq.xf(nd["default"])
        lp = np.broadcast_to(p, (F, 3)).copy()
        if nd["name"] == "CH_Hips":
            lp = hips
        par = nd["parent"]
        if par < 0:
            gp[:, i] = lp
            gq[:, i] = rot[:, i]
        else:
            gp[:, i] = gp[:, par] + kq.qrot(gq[:, par], lp)
            gq[:, i] = kq.qmul(gq[:, par], rot[:, i])
    return gp, gq


def planted_foot_height(rig, dance, gp):
    """10th percentile of the lower foot joint's height while it is still, and the figure's rest foot
    joint height (for the report: the dance's floor against the figure's)."""
    idx = {n["name"]: i for i, n in enumerate(dance["nodes"])}
    bidx = {b["name"]: i for i, b in enumerate(rig["bones"])}
    fl = gp[:, idx["CH_Foot_L"]]
    fr = gp[:, idx["CH_Foot_R"]]
    vl = np.linalg.norm(np.diff(fl, axis=0), axis=1) * dance["rate"]
    vr = np.linalg.norm(np.diff(fr, axis=0), axis=1) * dance["rate"]
    still = np.where(fl[1:, 1] < fr[1:, 1], vl, vr) < 0.05
    low = np.minimum(fl[1:, 1], fr[1:, 1])[still]
    rest_y = 0.5 * (kq.xf(rig["bones"][bidx["CH_Foot_L"]]["global"])[0][1] + kq.xf(rig["bones"][bidx["CH_Foot_R"]]["global"])[0][1])
    return float(np.percentile(low, 10)), float(rest_y), int(still.sum())


def corrections(rig, dance, rot):
    bones = {b["name"]: i for i, b in enumerate(rig["bones"])}
    nodes = dance["nodes"]
    kids = {i: [] for i in range(len(nodes))}
    for i, nd in enumerate(nodes):
        if nd["parent"] >= 0:
            kids[nd["parent"]].append(i)
    K = {}
    report = {}
    for i, nd in enumerate(nodes):
        name = nd["name"]
        ch = kids[i]
        if not ch or name not in bones:
            K[name] = np.array([0.0, 0.0, 0.0, 1.0])
            report[name] = {"kind": "no child in the dance: identity"}
            continue
        oa = np.array([kq.xf(nodes[c]["default"])[0] for c in ch])
        om = np.array([kq.xf(rig["bones"][bones[nodes[c]["name"]]]["rest"])[0] for c in ch])
        diff = float(np.max(np.linalg.norm(oa - om, axis=1)))
        if diff < MATCH_M:
            K[name] = np.array([0.0, 0.0, 0.0, 1.0])
            report[name] = {"kind": "same axes", "offset_diff_mm": round(diff * 1000, 3)}
            continue
        if len(ch) > 1:
            raise SystemExit(f"{name}: several children with different offsets; not handled")
        c = ch[0]
        k0 = kq.qfrom_to(om[0], oa[0])
        ang = float(np.degrees(kq.qangle(k0)))
        if ang < SMALL_DEG:
            K[name] = k0
            report[name] = {"kind": "shortest rotation", "deg": round(ang, 2), "offset_diff_mm": round(diff * 1000, 2)}
            continue
        # roll about the child offset: least twist of the child joint from the figure's rest
        cname = nodes[c]["name"]
        rest_c = kq.xf(rig["bones"][bones[cname]]["rest"])[1]
        grand = kids[c]
        if grand:
            u = kq.xf(rig["bones"][bones[nodes[grand[0]]["name"]]]["rest"])[0]
        else:
            u = kq.qrot(kq.qinv(rest_c), om[0])
        u = u / np.linalg.norm(u)
        la = rot[::4, c]
        axis = oa[0] / np.linalg.norm(oa[0])
        best = None
        for deg in np.arange(0.0, 360.0, 0.5):
            k = kq.qmul(kq.qaxis_angle(axis, np.radians(deg)), k0)
            rel = kq.qmul(kq.qinv(rest_c), kq.qmul(kq.qinv(k), la))
            tw = kq.twist_angle(rel, u)
            cost = float(np.mean(tw * tw))
            if best is None or cost < best[0]:
                best = (cost, deg, k, tw)
        cost, deg, k, tw = best
        K[name] = k
        report[name] = {"kind": "least child twist", "deg": round(float(np.degrees(kq.qangle(k))), 2),
                        "roll_deg": float(deg), "child": cname,
                        "child_twist_rms_deg": round(float(np.degrees(np.sqrt(cost))), 2),
                        "child_twist_p99_deg": round(float(np.degrees(np.percentile(np.abs(tw), 99))), 2),
                        "offset_diff_mm": round(diff * 1000, 2)}
    return K, report


def bind(rig, dance, gp, gq, K):
    """Global poses of the figure's bound bones, then their local rotations (and the hips position)."""
    bones = rig["bones"]
    bidx = {b["name"]: i for i, b in enumerate(bones)}
    nidx = {nd["name"]: i for i, nd in enumerate(dance["nodes"])}
    F = gp.shape[0]
    names = [nd["name"] for nd in dance["nodes"] if nd["name"] in bidx and nd["name"] != "Character1_Reference"]
    # the figure's global rotation for every bone on the path (bound bones from the dance, others at rest)
    G_q = {}
    G_p = {}
    root = bidx["Character1_Reference"]
    rp, rq = kq.xf(bones[root]["rest"])
    G_q[root] = np.broadcast_to(rq, (F, 4))
    G_p[root] = np.broadcast_to(rp, (F, 3))
    local_q = {}
    order = sorted(range(len(bones)), key=lambda i: _depth(bones, i))
    bound = set(names)
    for i in order:
        if i == root:
            continue
        b = bones[i]
        par = b["parent"]
        if par not in G_q:
            continue  # below a bone we do not pose (not needed)
        lp, lq = kq.xf(b["rest"])
        if b["name"] in bound:
            j = nidx[b["name"]]
            g = kq.qnorm(kq.qmul(gq[:, j], K[b["name"]]))
            lq_t = kq.qnorm(kq.qmul(kq.qinv(G_q[par]), g))
            local_q[b["name"]] = lq_t
            G_q[i] = g
            if b["name"] == "CH_Hips":
                G_p[i] = gp[:, j]
                hips_local = kq.qrot(kq.qinv(G_q[par]), gp[:, j] - G_p[par])
            else:
                G_p[i] = G_p[par] + kq.qrot(G_q[par], lp)
        elif b["name"].startswith("CH_"):
            G_q[i] = kq.qmul(G_q[par], np.broadcast_to(lq, (F, 4)))
            G_p[i] = G_p[par] + kq.qrot(G_q[par], lp)
    # sign continuity (quaternion double cover) for smooth interpolation
    for n in names:
        q = local_q[n]
        s = np.sign(np.sum(q[1:] * q[:-1], axis=1))
        s[s == 0] = 1
        local_q[n] = q * np.concatenate([[1.0], np.cumprod(s)])[:, None]
    return names, local_q, hips_local, G_p, G_q


def _depth(bones, i):
    d = 0
    while bones[i]["parent"] >= 0:
        i = bones[i]["parent"]
        d += 1
    return d


def checks(rig, dance, gp, names, G_p, G_q, local_q, K):
    bones = rig["bones"]
    bidx = {b["name"]: i for i, b in enumerate(bones)}
    nidx = {nd["name"]: i for i, nd in enumerate(dance["nodes"])}
    out = {}
    pos = {}
    for n in names:
        d = np.linalg.norm(G_p[bidx[n]] - gp[:, nidx[n]], axis=1)
        pos[n] = {"max_mm": round(float(d.max() * 1000), 1), "rms_mm": round(float(np.sqrt(np.mean(d * d)) * 1000), 1)}
    out["joint_position_vs_dance"] = pos
    tw = {}
    for n in LIMB_JOINTS:
        b = bones[bidx[n]]
        _, rest_q = kq.xf(b["rest"])
        kids = [c for c in bones if c["parent"] == bidx[n] and c["name"].startswith("CH_")]
        if not kids:
            continue
        u = kq.xf(kids[0]["rest"])[0]
        u = u / np.linalg.norm(u)
        rel = kq.qmul(kq.qinv(rest_q), local_q[n])
        a = np.degrees(np.abs(kq.twist_angle(rel, u)))
        tw[n] = {"p50_deg": round(float(np.percentile(a, 50)), 1), "p99_deg": round(float(np.percentile(a, 99)), 1),
                 "max_deg": round(float(a.max()), 1)}
    out["twist_from_rest"] = tw
    floor = {}
    for n in ("CH_Foot_L", "CH_Foot_R", "CH_Toe_L", "CH_Toe_R"):
        y = G_p[bidx[n]][:, 1]
        floor[n] = {"rest_y_m": round(float(kq.xf(bones[bidx[n]]["global"])[0][1]), 4), "min_y_m": round(float(y.min()), 4),
                    "p1_y_m": round(float(np.percentile(y, 1)), 4), "min_t_s": round(float(np.argmin(y) / dance["rate"]), 2)}
    out["floor"] = floor
    hq = G_q[bidx["CH_Hips"]]
    rest_hq = kq.xf(bones[bidx["CH_Hips"]]["global"])[1]
    fwd_rest = np.array([0.0, 0.0, 1.0])
    fwd = kq.qrot(kq.qmul(hq, kq.qinv(rest_hq)), fwd_rest)
    yaw = np.degrees(np.arctan2(fwd[:, 0], fwd[:, 2]))
    out["facing"] = {"yaw_first_deg": round(float(yaw[0]), 1), "yaw_p5_deg": round(float(np.percentile(yaw, 5)), 1),
                     "yaw_p95_deg": round(float(np.percentile(yaw, 95)), 1)}
    return out


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--out", default=os.path.join(REPO, "out", "kagura"))
    p.add_argument("--floor-offset", type=float, default=0.0, help="metres to lower the dance by (default 0)")
    a = p.parse_args()
    rig, dance, rot, hips = load(a.out)
    gp, gq = anim_globals(dance, rot, hips)
    planted, rest_y, n_still = planted_foot_height(rig, dance, gp)
    off = a.floor_offset
    gp[:, :, 1] -= off
    print(f"[bind] floor: planted foot joint {planted * 1000:.1f} mm (p10 of {n_still} still frames), the figure's rest foot joint "
          f"{rest_y * 1000:.1f} mm; the dance is lowered by {off * 1000:.1f} mm")
    K, rep = corrections(rig, dance, rot)
    names, local_q, hips_local, G_p, G_q = bind(rig, dance, gp, gq, K)
    chk = checks(rig, dance, gp, names, G_p, G_q, local_q, K)
    F = gp.shape[0]
    buf = np.zeros((F, len(names) * 4 + 3), dtype="<f4")
    for i, n in enumerate(names):
        buf[:, i * 4:i * 4 + 4] = local_q[n]
    buf[:, len(names) * 4:] = hips_local
    buf.tofile(os.path.join(a.out, "dance_bound.f32"))
    meta = {"floor_offset_m": off, "planted_foot_y_m": planted, "rest_foot_y_m": rest_y, "bones": names, "frames": F, "rate": dance["rate"], "layout": "per frame: per bone local quaternion xyzw, then CH_Hips local position",
            "corrections": {k: v for k, v in rep.items() if v["kind"] != "same axes"},
            "corrections_q": {k: [round(float(x), 7) for x in K[k]] for k in K}, "checks": chk}
    with open(os.path.join(a.out, "dance_bound.json"), "w", encoding="utf-8") as f:
        json.dump(meta, f, indent=1)
    for k, v in rep.items():
        if v["kind"] not in ("same axes",):
            print("[bind]", k, v)
    worst = max(chk["joint_position_vs_dance"].items(), key=lambda kv: kv[1]["max_mm"])
    print("[bind] joint position vs the dance: worst", worst)
    print("[bind] twist from rest:", json.dumps(chk["twist_from_rest"]))
    print("[bind] floor:", json.dumps(chk["floor"]))
    print("[bind] facing:", chk["facing"])
    print(f"[bind] {len(names)} bones, {F} frames -> dance_bound.f32")


if __name__ == "__main__":
    main()
