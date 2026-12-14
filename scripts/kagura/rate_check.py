"""How the baseline's skirt depends on the display rate (UnityChanSpringBone steps once per displayed
frame with a fixed 1/60 s, so a faster display runs its springs faster in the dance's time).

    python scripts/kagura/rate_check.py [--from 205] [--to 211] [--window 207 209.5] [--hz 30 60 120 240]
        [--godot <exe>]   (or GODOT; else godot / godot4 on PATH)

Runs bench/kagura/run.gd for the rigid figure and for the baseline at each --hz over [from, to]
(out/kagura/rate/), then per skirt column (from its first spring to its last bone, in the hips' frame)
the angle from the rigid figure's column, over --window: the largest, the 95th percentile, and the
mean over the columns. The 60 Hz run is the baseline as recorded for the video.
"""

import argparse
import json
import os
import shutil
import subprocess
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, "..", ".."))
sys.path.insert(0, HERE)
import kq  # noqa: E402


def load(path):
    with open(path + ".json", encoding="utf-8") as f:
        info = json.load(f)
    rec = np.fromfile(path + ".f32", dtype=np.float32).reshape(info["frames"], len(info["bones"]), 7).astype(np.float64)
    return info, rec


def columns(info, cfg):
    names = info["bones"]
    parents = info["parents"]
    springs = {b["name"] for b in cfg["bones"]}
    cols = []
    for i, n in enumerate(names):
        if n.startswith("DB_Skirt_") and n in springs and names[parents[i]] not in springs:
            end = i
            while True:
                kids = [k for k, p in enumerate(parents) if p == end]
                if not kids:
                    break
                end = kids[0]
            cols.append((n, i, end))
    return cols


def directions(rec, cols, hips):
    q = rec[:, hips, 3:]
    out = []
    for _, a, b in cols:
        d = rec[:, b, :3] - rec[:, a, :3]
        d = kq.qrot(kq.qinv(q), d)
        out.append(d / np.linalg.norm(d, axis=1, keepdims=True))
    return np.stack(out, 1)   # frames, columns, 3


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--from", dest="t0", type=float, default=205.0)
    p.add_argument("--to", dest="t1", type=float, default=211.0)
    p.add_argument("--window", nargs=2, type=float, default=[207.0, 209.5])
    p.add_argument("--hz", nargs="+", type=int, default=[30, 60, 120, 240])
    p.add_argument("--godot", default=os.environ.get("GODOT") or shutil.which("godot") or shutil.which("godot4"))
    p.add_argument("--reuse", action="store_true", help="use the records already in out/kagura/rate")
    a = p.parse_args()
    out = os.path.join(REPO, "out", "kagura", "rate")
    os.makedirs(out, exist_ok=True)
    runs = [("rigid", 60)] + [("springbone", hz) for hz in a.hz]
    for rig, hz in runs:
        path = os.path.join(out, f"{rig}_{hz}")
        if a.reuse and os.path.isfile(path + ".json"):
            continue
        if not a.godot:
            raise SystemExit("[rate] no Godot executable: pass --godot <exe> or set GODOT")
        cmd = [a.godot, "--headless", "--path", REPO, "-s", "bench/kagura/run.gd", "--", "--rig", rig, "--hz", str(hz),
               "--fps", "30", "--from", str(a.t0), "--to", str(a.t1), "--out", path]
        r = subprocess.run(cmd, capture_output=True, text=True)
        if r.returncode != 0 or not os.path.isfile(path + ".json"):
            print(r.stdout[-2000:], r.stderr[-2000:])
            raise SystemExit(f"[rate] run failed: {rig} {hz}")
    with open(os.path.join(REPO, "out", "kagura", "springbone.json"), encoding="utf-8") as f:
        cfg = json.load(f)
    info, rigid = load(os.path.join(out, "rigid_60"))
    cols = columns(info, cfg)
    hips = info["bones"].index("CH_Hips")
    t = np.array(info["times"])
    sel = (t >= a.window[0] - 1e-6) & (t <= a.window[1] + 1e-6)
    d0 = directions(rigid, cols, hips)[sel]
    rows = []
    for hz in a.hz:
        inf, rec = load(os.path.join(out, f"springbone_{hz}"))
        assert np.allclose(np.array(inf["times"]), t, atol=1e-4)
        d = directions(rec, cols, hips)[sel]
        ang = np.degrees(np.arccos(np.clip((d * d0).sum(-1), -1.0, 1.0)))   # frames, columns
        worst = ang.max(0)
        rows.append({"hz": hz, "max_deg": float(ang.max()), "p95_deg": float(np.percentile(ang, 95)),
                     "mean_deg": float(ang.mean()), "worst_column": cols[int(worst.argmax())][0],
                     "worst_t": float(t[sel][int(ang.max(1).argmax())]),
                     "per_column_max_deg": {c[0]: round(float(w), 1) for c, w in zip(cols, worst)}})
    print(f"[rate] skirt columns against the rigid figure, {a.window[0]:.1f}..{a.window[1]:.1f} s ({len(cols)} columns; "
          "UnityChanSpringBone steps 1/60 s once per displayed frame)")
    print(f"[rate] {'display Hz':>10} {'max deg':>8} {'p95 deg':>8} {'mean deg':>9}  worst column (time)")
    for r in rows:
        print(f"[rate] {r['hz']:>10} {r['max_deg']:8.1f} {r['p95_deg']:8.1f} {r['mean_deg']:9.1f}  {r['worst_column']} ({r['worst_t']:.2f} s)")
    with open(os.path.join(out, "rate_check.json"), "w", encoding="utf-8") as f:
        json.dump({"window": a.window, "columns": [c[0] for c in cols], "rows": rows,
                   "credit": "(c) Unity Technologies Japan/UCL"}, f, indent=1)
    return 0


if __name__ == "__main__":
    sys.exit(main())
