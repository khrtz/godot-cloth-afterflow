"""Quality of the sway: compare a record with the reference bake (DESIGN.md chapter 1, "揺れの質").

    python scripts/sway_quality.py --ref out/bake/reference.npz --cmp out/bench/frames_render.json \
        [--key afterflow] [--group skirt] [--group cape] [--out out/bake/quality.json]

--cmp is a bench record (render_frames.py format: ``poses[key]``, or rec_*.json: ``pose``) or another
reference bake (``.npz``; the self test: every ratio 1, every difference 0). Both are read in skeleton
space; the reference is sampled at the times of the compared record (nearest frame, they must agree to
1 ms), so the finite differences use the same rate on both sides.

Lattice: the compared record's chain bones give the lattice (``skirt_cCC_R``: columns x rows, the bone
origins). The reference lattice of the same shape is used (``grid_<group>_<C>x<R>`` in the bake; for the
cape the bake has 9 x 7, the 6 bone origins and the tip, and the first 6 rows are used). The first row is the root (the belt, the shoulders), the last
the hem.

Metrics (per group; "scene" = a run of frames with the same ``phase``, the teleport and cut phases left
out). Positions "in the pelvis frame" are the skeleton-space positions moved into the pelvis bone's frame.

* amplitude   per scene: RMS over the scene of the hem points' displacement from their scene mean, in
              the pelvis frame, averaged over the hem points. Ratio cmp / ref (0.7 to 1.3).
* lag         per scene: the delay of the hem behind the root row, from the cross-correlation of their
              velocities (skeleton space, summed over the columns, high-passed by a 0.5 s moving mean),
              the first peak in 0..0.5 s at half the highest or more (a gait repeats the correlation one
              stride later), refined by a parabola. Difference cmp - ref (|d| <= 0.05 s). Scenes shorter
              than 0.4 s or where the root row hardly moves (RMS speed < 2 cm/s) are not measured.
* propagation per scene: the same delay for every row against the root row; monotonic when it does
              not decrease from one row to the next by more than a quarter frame (both must be).
* settling    from the start of the stop phase to the end of the idle after it: the hem points'
              displacement from their final position (mean of the last 0.2 s), in the pelvis frame;
              settle time = from the stop's start until it stays under 5 % of its peak (ratio 0.7 to
              1.3); overshoots = sign changes of the forward component of the hem centre's displacement
              between the peak and the settle time, counting only swings over 5 % of the peak (1 to 3).
* at_limit    share of particles at the maximum distance or backstop limit in walk and run, if the
              record has it (``limit[key][group]``: 0/1 per particle, column-major); "n/a" otherwise.
* jerk_p99    99th percentile of the particles' jerk (third difference, skeleton space, root row left
              out), frames within 3 samples of a phase change, teleports and the cut left out. Ratio
              (<= 1.5).
* hemline     jaggedness of the hem: per frame the unit direction of each column's last two segments;
              RMS over the columns of the second difference around the hem (closed groups wrap), mean
              over the frames. Ratio (<= 1.5).
* balloon     (closed groups) growth of the hem ring radius (pelvis frame, around the hem centre) in the
              jump's fall (apex to landing + 0.15 s; apex = highest pelvis), over the mean of the 0.3 s
              before the jump phase. Ratio (0.7 to 1.3).
"""

import argparse
import json
import math
import re
import sys

import numpy as np

SKIP_PHASES = ("teleport", "cut")
CRITERIA = {"amplitude": (0.7, 1.3), "lag_diff": 0.05, "settle_ratio": (0.7, 1.3), "overshoots": (1, 3),
            "at_limit": {"walk": 0.02, "run": 0.10}, "jerk_ratio": 1.5, "hemline_ratio": 1.5, "balloon": (0.7, 1.3)}


# --------------------------------------------------------------------------------------------------
# reading

def basis_to_mat(m12):
    M = np.eye(4)
    M[:3, 0] = m12[0:3]
    M[:3, 1] = m12[3:6]
    M[:3, 2] = m12[6:9]
    M[:3, 3] = m12[9:12]
    return M


def lattice_from_bones(bones, group):
    pat = re.compile(rf"^{group}_c(\d+)_(\d+)$")
    cells = {}
    for i, n in enumerate(bones):
        m = pat.match(n)
        if m:
            cells[(int(m.group(1)), int(m.group(2)))] = i
    if not cells:
        return None
    nc = max(c for c, _ in cells) + 1
    nr = max(r for _, r in cells)
    idx = np.zeros((nc, nr), int)
    for (c, r), i in cells.items():
        idx[c, r - 1] = i
    return idx


def load_record(path, key):
    """-> dict(t, phase, pelvis (N,4,4), groups {name: (N,C,R,3)}, limit {name: (N,C,R)} or None, root)"""
    if path.endswith(".npz"):
        z = np.load(path)
        names = [str(n) for n in z["body_bones"]]
        pel = z["body_pose"][:, names.index("pelvis")]
        out = dict(t=z["t"], phase=np.array([str(p) for p in z["phase"]]),
                   pelvis=np.array([basis_to_mat(m) for m in pel]), root=z["root"], groups={}, limit={},
                   grids={k[5:]: z[k] for k in z.files if k.startswith("grid_") and not k.startswith("grid_rest")})
        return out
    with open(path, encoding="utf-8") as f:
        d = json.load(f)
    bones = d["bones"]
    fr = d["frames"]
    if "poses" in fr[0]:
        P = np.array([q["poses"][key] for q in fr], np.float64)
    else:
        P = np.array([q["pose"] for q in fr], np.float64).reshape(len(fr), len(bones), 12)
    pel = P[:, bones.index("pelvis")]
    out = dict(t=np.array([q["t"] for q in fr]), phase=np.array([q.get("phase", "") for q in fr]),
               pelvis=np.array([basis_to_mat(m) for m in pel]),
               root=np.array([q.get("root", [0, 0, 0, 0]) for q in fr], np.float64), groups={}, limit={})
    for g in ("skirt", "cape", "hair"):
        idx = lattice_from_bones(bones, g)
        if idx is None:
            continue
        out["groups"][g] = P[:, idx, 9:12]
        if "limit" in fr[0] and g in fr[0]["limit"].get(key, {}):
            out["limit"][g] = np.array([np.asarray(q["limit"][key][g]).reshape(idx.shape) for q in fr], bool)
    return out


def ref_lattice(ref, group, shape):
    """The reference lattice that matches a compared lattice of shape (C, R)."""
    C, R = shape
    cands = [k for k in ref["grids"] if k.startswith(group)]
    for k in cands:
        g = ref["grids"][k]
        if g.shape[1] == C and g.shape[2] == R:
            return g, k
    for k in cands:   # the cape: 6 bone origins of the 7 reference rows
        g = ref["grids"][k]
        if g.shape[1] == C and g.shape[2] > R:
            return g[:, :, :R], k + f"[:{R}]"
    raise SystemExit(f"no reference lattice of {group} with {C} x {R} points (have {cands})")


def align(ref, cmp_):
    """Indices into the reference for each compared frame (nearest time), and the compared frames kept."""
    keep = (cmp_["t"] >= ref["t"][0] - 1e-3) & (cmp_["t"] <= ref["t"][-1] + 1e-3)
    tk = cmp_["t"][keep]
    k = np.clip(np.searchsorted(ref["t"], tk), 1, len(ref["t"]) - 1)
    k = np.where(np.abs(ref["t"][k - 1] - tk) < np.abs(ref["t"][k] - tk), k - 1, k)
    err = np.abs(ref["t"][k] - tk).max()
    if err > 1e-3:
        raise SystemExit(f"times do not match (worst {err * 1000:.1f} ms): the reference must cover the record's frames")
    return k, np.nonzero(keep)[0]


# --------------------------------------------------------------------------------------------------
# helpers

def in_pelvis(X, pelvis):
    """X (N, ..., 3) skeleton space -> pelvis frame."""
    inv = np.linalg.inv(pelvis)
    sh = X.shape
    Y = X.reshape(sh[0], -1, 3)
    Y = np.einsum("nij,nkj->nki", inv[:, :3, :3], Y) + inv[:, None, :3, 3]
    return Y.reshape(sh)


def scenes(phase):
    out = []
    s = 0
    for i in range(1, len(phase) + 1):
        if i == len(phase) or phase[i] != phase[s]:
            if phase[s] not in SKIP_PHASES:
                out.append((str(phase[s]), s, i))
            s = i
    return out


def moving_mean(x, n):
    if n <= 1:
        return x
    k = np.ones(n) / n
    pad = n // 2
    xp = np.pad(x, [(pad, n - 1 - pad)] + [(0, 0)] * (x.ndim - 1), mode="edge")
    return np.apply_along_axis(lambda v: np.convolve(v, k, "valid"), 0, xp)


def lag_of(a, b, dt, max_lag=0.5):
    """Delay of b behind a: a, b (N, C, 3) velocities. Peak of sum_c sum_t a(t).b(t+tau), tau >= 0."""
    N = len(a)
    L = min(int(round(max_lag / dt)), N - 2)
    if L < 2:
        return None
    c = np.array([np.sum(a[: N - k] * b[k:]) / (N - k) for k in range(L + 1)])
    top = c.max()
    if top <= 0:
        return None
    # the first peak (a periodic gait repeats the correlation one stride later)
    peaks = [k for k in range(L + 1) if c[k] >= 0.5 * top and (k == 0 or c[k] >= c[k - 1]) and (k == L or c[k] >= c[k + 1])]
    k = peaks[0]
    if 0 < k < L:
        y0, y1, y2 = c[k - 1], c[k], c[k + 1]
        den = y0 - 2 * y1 + y2
        off = 0.5 * (y0 - y2) / den if den != 0 else 0.0
        return (k + off) * dt
    return k * dt


def velocities(X, dt, hp_s=0.5):
    V = np.gradient(X, dt, axis=0)
    n = max(1, int(round(hp_s / dt)))
    return V - moving_mean(V, n)


def ratio(a, b):
    if b is None or a is None:
        return None
    if b == 0:
        return 1.0 if a == 0 else math.inf
    return a / b


# --------------------------------------------------------------------------------------------------
# metrics on one side

def side_metrics(X, pelvis, t, phase, closed, limit=None):
    """X (N, C, R, 3) skeleton space."""
    N, C, R, _ = X.shape
    dt = float(np.median(np.diff(t)))
    Yp = in_pelvis(X, pelvis)
    hem = Yp[:, :, -1]
    res = {"dt": dt, "scenes": {}}
    vel = velocities(X, dt)
    for name, s, e in scenes(phase):
        label = f"{name}@{t[s]:.2f}"
        h = hem[s:e]
        amp = float(np.sqrt(((h - h.mean(axis=0)) ** 2).sum(axis=2).mean(axis=0)).mean())
        d = {"amplitude": amp}
        v0 = vel[s:e, :, 0]
        if np.sqrt((v0 ** 2).sum(axis=2).mean()) >= 0.02 and (e - s) * dt >= 0.4:
            lags = [0.0] + [lag_of(v0, vel[s:e, :, r], dt) for r in range(1, R)]
            d["lag"] = lags[-1]
            d["row_lags"] = lags
            ok = all(x is not None for x in lags)
            d["monotonic"] = bool(ok and all(lags[r] >= lags[r - 1] - 0.25 * dt for r in range(1, R)))
        res["scenes"][label] = d
    # settling after the stop
    st = [i for i in range(N) if phase[i] == "stop"]
    if st:
        s = st[0]
        e = s
        while e < N and phase[e] in ("stop", "idle"):
            e += 1
        h = hem[s:e]
        fin = h[-max(2, int(round(0.2 / dt))):].mean(axis=0)
        dsp = h - fin
        env = np.linalg.norm(dsp, axis=2).mean(axis=1)
        pk = int(np.argmax(env))
        thr = 0.05 * env[pk]
        above = np.nonzero(env > thr)[0]
        last = int(above[-1]) if len(above) else pk
        settled = last + 1 < len(env)
        fwd = dsp.mean(axis=1)[:, 2]
        n_os = 0
        sign = 0
        for x in fwd[pk: last + 1]:
            if abs(x) < thr:
                continue
            sg = 1 if x > 0 else -1
            if sign and sg != sign:
                n_os += 1
            sign = sg
        res["settle"] = {"time": (last + 1) * dt if settled else None, "window": len(env) * dt,
                         "peak": float(env[pk]), "peak_at": float(t[s + pk]), "overshoots": n_os, "settled": settled}
    # jerk
    J = np.diff(X[:, :, 1:], n=3, axis=0) / dt ** 3
    ok = np.ones(len(J), bool)
    ch = [i for i in range(1, N) if phase[i] != phase[i - 1]]
    for i in range(len(J)):
        fr = range(i, i + 4)
        if any(phase[j] in SKIP_PHASES for j in fr) or any(abs(j - c) <= 3 for c in ch for j in (i, i + 3)):
            ok[i] = False
    res["jerk_p99"] = float(np.percentile(np.linalg.norm(J[ok], axis=-1), 99)) if ok.any() else None
    # hem line
    good = np.array([p not in SKIP_PHASES for p in phase])
    u = X[:, :, -1] - X[:, :, max(0, R - 3)]
    u /= np.maximum(np.linalg.norm(u, axis=2, keepdims=True), 1e-9)
    if closed:
        lap = np.roll(u, 1, axis=1) - 2 * u + np.roll(u, -1, axis=1)
    else:
        lap = u[:, :-2] - 2 * u[:, 1:-1] + u[:, 2:]
    res["hemline"] = float(np.sqrt((np.linalg.norm(lap, axis=2) ** 2).mean(axis=1))[good].mean())
    # balloon in the jump's fall
    jp = [i for i in range(N) if phase[i] == "jump"]
    if closed and jp:
        s = jp[0]
        base = range(max(0, s - int(round(0.3 / dt))), s)
        c = hem.mean(axis=1, keepdims=True)
        rad = np.linalg.norm((hem - c)[..., [0, 2]], axis=2).mean(axis=1)
        r0 = rad[list(base)].mean() if len(base) else rad[s]
        res["balloon_base"] = float(r0)
        res["_ring"] = rad
    # limits
    if limit is not None:
        res["at_limit"] = {}
        for ph in ("walk", "run"):
            m = phase == ph
            if m.any():
                res["at_limit"][ph] = float(limit[m][:, :, 1:].mean())
    return res


def balloon(res, t, phase, pelvis_world_y):
    jp = np.nonzero(phase == "jump")[0]
    if "_ring" not in res or not len(jp):
        return None
    s, e = jp[0], jp[-1] + 1
    apex = s + int(np.argmax(pelvis_world_y[s:e]))
    # landing: the first frame after the apex where the pelvis stops falling
    dy = np.diff(pelvis_world_y[apex:e])
    land = apex + (int(np.nonzero(dy >= 0)[0][0]) if (dy >= 0).any() else e - apex - 1)
    dt = float(np.median(np.diff(t)))
    w1 = min(e, land + int(round(0.15 / dt)) + 1)
    return {"growth": float(res["_ring"][apex:w1].max() - res["balloon_base"]), "apex_t": float(t[apex]),
            "landing_t": float(t[land])}


def pelvis_world_height(d):
    return d["root"][:, 1] + d["pelvis"][:, 1, 3]


# --------------------------------------------------------------------------------------------------

def compare(ref, cmp_, groups):
    k, keep = align(ref, cmp_)
    t = cmp_["t"][keep]
    phase = cmp_["phase"][keep]
    out = {"frames": int(len(t)), "groups": {}}
    for g in groups:
        if g not in cmp_["groups"] and not cmp_.get("grids"):
            continue
        if not any(n.startswith(g + "_") for n in ref["grids"]):
            continue
        if cmp_.get("grids"):        # a bake against a bake: its first lattice of the group
            names = [n for n in cmp_["grids"] if n.startswith(g + "_")]
            if not names:
                continue
            Xc = cmp_["grids"][names[0]][keep]
        else:
            Xc = cmp_["groups"][g][keep]
        Xr, rk = ref_lattice(ref, g, Xc.shape[1:3])
        Xr = Xr[k].astype(np.float64)
        Xc = Xc.astype(np.float64)
        closed = g == "skirt"
        lim = cmp_["limit"].get(g)
        mr = side_metrics(Xr, ref["pelvis"][k], t, phase, closed)
        mc = side_metrics(Xc, cmp_["pelvis"][keep], t, phase, closed, lim[keep] if lim is not None else None)
        br = balloon(mr, t, phase, pelvis_world_height(ref)[k])
        bc = balloon(mc, t, phase, pelvis_world_height(cmp_)[keep])
        res = {"lattice": f"{Xc.shape[1]} x {Xc.shape[2]} (reference {rk})", "scenes": {}}
        for sc_, dr in mr["scenes"].items():
            dc = mc["scenes"][sc_]
            r = {"amplitude": {"ref": dr["amplitude"], "cmp": dc["amplitude"], "ratio": ratio(dc["amplitude"], dr["amplitude"])}}
            if "lag" in dr or "lag" in dc:
                lr, lc = dr.get("lag"), dc.get("lag")
                r["lag"] = {"ref": lr, "cmp": lc, "diff": (lc - lr) if (lr is not None and lc is not None) else None}
                r["propagation"] = {"ref_monotonic": dr.get("monotonic"), "cmp_monotonic": dc.get("monotonic"),
                                    "ref_row_lags": dr.get("row_lags"), "cmp_row_lags": dc.get("row_lags")}
            res["scenes"][sc_] = r
        if "settle" in mr:
            sr, sc2 = mr["settle"], mc["settle"]
            res["settle"] = {"ref": sr, "cmp": sc2,
                             "time_ratio": ratio(sc2["time"], sr["time"]) if (sr["time"] and sc2["time"]) else None}
        res["at_limit"] = mc.get("at_limit", "n/a (the record has no limit flags)")
        res["jerk_p99"] = {"ref": mr["jerk_p99"], "cmp": mc["jerk_p99"], "ratio": ratio(mc["jerk_p99"], mr["jerk_p99"])}
        res["hemline"] = {"ref": mr["hemline"], "cmp": mc["hemline"], "ratio": ratio(mc["hemline"], mr["hemline"])}
        if br and bc:
            res["balloon"] = {"ref": br, "cmp": bc, "ratio": ratio(bc["growth"], br["growth"])}
        out["groups"][g] = res
    return out


def verdicts(res):
    lines = []
    ok_all = True
    for g, r in res["groups"].items():
        lines.append(f"== {g}: {r['lattice']}")
        lines.append(f"   {'scene':16s} {'amp ref':>8s} {'amp cmp':>8s} {'ratio':>6s}  {'lag ref':>7s} {'lag cmp':>7s} {'diff':>6s}  mono ref/cmp")
        for s, d in r["scenes"].items():
            a = d["amplitude"]
            okA = a["ratio"] is not None and CRITERIA["amplitude"][0] <= a["ratio"] <= CRITERIA["amplitude"][1]
            row = f"   {s:16s} {a['ref'] * 100:7.2f}c {a['cmp'] * 100:7.2f}c {a['ratio']:6.2f}{'' if okA else '!'}"
            ok_all &= okA
            if "lag" in d:
                L = d["lag"]
                f = lambda x: f"{x:7.3f}" if x is not None else "    n/a"
                okL = L["diff"] is not None and abs(L["diff"]) <= CRITERIA["lag_diff"]
                ok_all &= okL
                p = d["propagation"]
                okP = bool(p["cmp_monotonic"])
                ok_all &= okP
                diff = f"{L['diff']:6.3f}" if L["diff"] is not None else "   n/a"
                row += f"  {f(L['ref'])} {f(L['cmp'])} {diff}{'' if okL else '!'}" \
                       f"  {p['ref_monotonic']}/{p['cmp_monotonic']}{'' if okP else '!'}"
            lines.append(row)
        if "settle" in r:
            s = r["settle"]
            tr = s["time_ratio"]
            okS = tr is not None and CRITERIA["settle_ratio"][0] <= tr <= CRITERIA["settle_ratio"][1]
            okO = CRITERIA["overshoots"][0] <= s["cmp"]["overshoots"] <= CRITERIA["overshoots"][1]
            ok_all &= okS and okO
            ft = lambda x: f"{x:.2f} s" if x is not None else f"> window"
            lines.append(f"   settling after the stop: ref {ft(s['ref']['time'])} ({s['ref']['overshoots']} overshoots), "
                         f"cmp {ft(s['cmp']['time'])} ({s['cmp']['overshoots']}), ratio "
                         f"{tr if tr is None else round(tr, 2)}{'' if okS else '!'}{'' if okO else ' overshoots!'}")
        lines.append(f"   at limit: {r['at_limit']}")
        j = r["jerk_p99"]
        okJ = j["ratio"] is not None and j["ratio"] <= CRITERIA["jerk_ratio"]
        h = r["hemline"]
        okH = h["ratio"] <= CRITERIA["hemline_ratio"]
        ok_all &= okJ and okH
        lines.append(f"   jerk p99: ref {j['ref']:.1f} cmp {j['cmp']:.1f} m/s^3, ratio {j['ratio']:.2f}{'' if okJ else '!'}")
        lines.append(f"   hem line: ref {h['ref']:.4f} cmp {h['cmp']:.4f}, ratio {h['ratio']:.2f}{'' if okH else '!'}")
        if "balloon" in r:
            b = r["balloon"]
            okB = b["ratio"] is not None and CRITERIA["balloon"][0] <= b["ratio"] <= CRITERIA["balloon"][1]
            ok_all &= okB
            lines.append(f"   balloon in the fall: ref {b['ref']['growth'] * 100:.2f} cm, cmp {b['cmp']['growth'] * 100:.2f} cm, "
                         f"ratio {b['ratio']:.2f}{'' if okB else '!'} (apex {b['ref']['apex_t']:.2f} s, landing {b['ref']['landing_t']:.2f} s)")
    lines.append(f"all within the criteria: {ok_all}  ('!' marks a value outside)")
    return "\n".join(lines), ok_all


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    p.add_argument("--ref", required=True)
    p.add_argument("--cmp", required=True)
    p.add_argument("--key", default="afterflow")
    p.add_argument("--group", action="append")
    p.add_argument("--out")
    a = p.parse_args(argv)
    ref = load_record(a.ref, a.key)
    if not a.ref.endswith(".npz"):
        raise SystemExit("--ref must be a reference bake (.npz)")
    cmp_ = load_record(a.cmp, a.key)
    res = compare(ref, cmp_, a.group or ["skirt", "cape"])
    text, ok = verdicts(res)
    print(text)
    if a.out:
        with open(a.out, "w", encoding="utf-8") as f:
            json.dump(res, f, indent=1, default=lambda o: o.tolist() if hasattr(o, "tolist") else str(o))
    return 0


if __name__ == "__main__":
    sys.exit(main())
