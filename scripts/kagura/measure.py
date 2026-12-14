"""Measures of a KAGURA run from its bone recordings (bench/kagura/run.gd), in the bench's terms, and the
summary table with the mesh measures of check_mesh_pen.py.

    python scripts/kagura/measure.py [--rig springbone] [--rec60 out/kagura/rec60_<rig>] \
        [--rigid60 out/kagura/rec60_rigid] [--pen out/kagura/mesh_pen_<rig>.json] \
        [--scenes out/kagura/scenes.json] [--out out/kagura/summary_<rig>.json]

Per group of the author's swinging bones (by name):
  idle jitter   in the still windows of the dance (scenes.json: every body joint under 6 cm/s for
                0.7 s or more), the energy above 8 Hz of the mean joint speed, over the same of the
                dance alone (the bench's "idle_jitter_ratio", scripts/run_bench.py high_band_energy);
                with the dance alone nearly still there, the ratio is large; the 8 Hz+ RMS of the
                joints' positions (mm) is given too, which does not divide by it
  ring stretch  skirt only: distance between neighbouring columns at the same row over the rest
                distance (the lattice the bench measures as "tri" across the rows), p99 and max over
                the dance
  pushed        share of steps where some tip of the group was pushed by a collider or the ground
The mesh measures (penetration of the drawn meshes into the body, mesh edge stretch) are read from the
check_mesh_pen.py output and also written in the layout of the measuring figure's out/bench/mesh_pen.json
("<rig>.<group>": max_m, worst_t, frames_over_5mm, frames_over_15mm, phases), with the dance's scenes as
phases: turn, jump, swing, stop (1 s around each picked moment of scenes.json), still (the still
windows), dance (the rest).
"""

import argparse
import json
import os
import re
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, ".."))
from run_bench import high_band_energy  # noqa: E402

REPO = os.path.abspath(os.path.join(HERE, "..", ".."))
OUT = os.path.join(REPO, "out", "kagura")
GROUPS = {
    "skirt": r"^DB_Skirt_[A-F]_\d\d_[LRC]$",
    "sleeves": r"^DB_Sode_",
    "wing": r"^DB_Wing_",
    "ribbon": r"^DB_Ribbon_",
    "ponytail": r"^DB_HairPonny_",
    "hair": r"^DB_Hair_",
    "bust": r"^DB_Bust_",
    "others": r"^DB_(Se_A|Hontai|Leg|Yui)_",
}
SKIRT_RING = ["F_C", "A_L", "B_L", "C_L", "D_L", "E_L", "E_R", "D_R", "C_R", "B_R", "A_R"]


def load(path):
    with open(path + ".json", encoding="utf-8") as f:
        info = json.load(f)
    n = len(info["bones"])
    d = np.fromfile(path + ".f32", dtype="<f4").reshape(-1, n, 7).astype(np.float64)
    return info, d


def members(names, rx):
    r = re.compile(rx)
    return [i for i, n in enumerate(names) if r.search(n)]


def hp_rms(x, fps, cutoff=8.0):
    """RMS of the part of x (frames, k) above cutoff Hz (FFT, trend removed)."""
    n = len(x)
    t = np.arange(n)
    xm = x - x.mean(0)
    slope = ((t - t.mean())[:, None] * xm).sum(0) / ((t - t.mean()) ** 2).sum()
    xm = xm - slope * (t - t.mean())[:, None]
    F = np.fft.rfft(xm * np.hanning(n)[:, None], axis=0)
    f = np.fft.rfftfreq(n, 1.0 / fps)
    F[f < cutoff] = 0
    y = np.fft.irfft(F, n=n, axis=0)
    return float(np.sqrt((y ** 2).mean()))


def phase_of(t, scenes):
    for kind in ("turn", "jump", "swing", "stop"):
        for x in scenes[kind]:
            if abs(t - x["t"]) <= 1.0:
                return kind
    for t0, t1 in scenes["still"]:
        if t0 <= t <= t1:
            return "still"
    return "dance"


def bench_layout(rig, pj, scenes):
    out = {}
    for g, rows in pj["frames"].items():
        if g == "feet" or not rows:
            continue
        d = np.array([r["depth"] for r in rows])
        s = {"max_m": float(d.max()), "worst_t": rows[int(d.argmax())]["t"],
             "frames_over_5mm": float((d > 0.005).mean()), "frames_over_15mm": float((d > 0.015).mean()), "phases": {}}
        ph = {}
        for r in rows:
            ph.setdefault(phase_of(r["t"], scenes), []).append(r["depth"])
        for k, v in ph.items():
            v = np.array(v)
            s["phases"][k] = {"max_m": float(v.max()), "over_5mm": float((v > 0.005).mean()), "frames": int(len(v))}
        out[f"{rig}.{g}"] = s
    return out


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--rig", default="springbone")
    p.add_argument("--rec60")
    p.add_argument("--rigid60", default=os.path.join(OUT, "rec60_rigid"))
    p.add_argument("--pen")
    p.add_argument("--scenes", default=os.path.join(OUT, "scenes.json"))
    p.add_argument("--out")
    a = p.parse_args()
    rec60 = a.rec60 or os.path.join(OUT, f"rec60_{a.rig}")
    pen = a.pen or os.path.join(OUT, f"mesh_pen_{a.rig}.json")
    out = a.out or os.path.join(OUT, f"summary_{a.rig}.json")
    info, d = load(rec60)
    rinfo, r = load(a.rigid60)
    names = info["bones"]
    fps = info["fps"]
    t = np.asarray(info["times"])
    with open(a.scenes, encoding="utf-8") as f:
        scenes = json.load(f)
    windows = scenes["still"]
    res = {"rig": a.rig, "fps": fps, "still_windows": windows, "groups": {}}
    for g, rx in GROUPS.items():
        idx = members(names, rx)
        if not idx:
            continue
        e_run = 0.0
        e_rig = 0.0
        rms = []
        for t0, t1 in windows:
            sel = (t >= t0) & (t <= t1)
            if sel.sum() < 8:
                continue
            for arr, acc in ((d, "run"), (r, "rigid")):
                pos = arr[sel][:, idx, :3]
                sp = np.linalg.norm(np.diff(pos, axis=0), axis=2).mean(1) * fps
                e = high_band_energy(list(sp), fps)
                if acc == "run":
                    e_run += e
                    rms.append(hp_rms(pos.reshape(pos.shape[0], -1), fps))
                else:
                    e_rig += e
        gres = {"bones": len(idx), "idle_energy": e_run, "idle_energy_rigid": e_rig,
                "idle_jitter_ratio": e_run / e_rig if e_rig > 0 else None,
                "idle_8hz_rms_mm": 1000.0 * float(np.sqrt(np.mean(np.square(rms)))) if rms else None}
        res["groups"][g] = gres
    # skirt ring stretch
    col = {}
    for i, n in enumerate(names):
        m = re.match(r"^DB_Skirt_([A-F])_(\d\d)_([LRC])$", n)
        if m:
            col.setdefault(m.group(1) + "_" + m.group(3), {})[int(m.group(2))] = i
    with open(os.path.join(OUT, "rig.json"), encoding="utf-8") as f:
        rig = json.load(f)
    rest = np.array([b["global"][:3] for b in rig["bones"]])
    ratios = []
    worst = (0.0, None, None)
    for k in range(len(SKIRT_RING)):
        c0 = col[SKIRT_RING[k]]
        c1 = col[SKIRT_RING[(k + 1) % len(SKIRT_RING)]]
        for row in sorted(set(c0) & set(c1)):
            i, j = c0[row], c1[row]
            r0 = np.linalg.norm(rest[i] - rest[j])
            dd = np.linalg.norm(d[:, i, :3] - d[:, j, :3], axis=1) / r0
            ratios.append(dd)
            if dd.max() > worst[0]:
                worst = (float(dd.max()), f"{SKIRT_RING[k]}-{SKIRT_RING[(k + 1) % len(SKIRT_RING)]} row {row}", float(t[int(dd.argmax())]))
    ratios = np.stack(ratios, 1)
    res["groups"]["skirt"]["ring_stretch_p99"] = float(np.percentile(ratios, 99))
    res["groups"]["skirt"]["ring_stretch_max"] = worst[0]
    res["groups"]["skirt"]["ring_stretch_max_at"] = worst[1]
    res["groups"]["skirt"]["ring_stretch_max_t"] = worst[2]
    res["groups"]["skirt"]["ring_compress_p1"] = float(np.percentile(ratios, 1))
    res["tips_pushed_mean"] = float(np.mean(info.get("tips_pushed", [0])))
    res["step_usec_mean"] = info.get("step_usec_mean")
    if os.path.exists(pen):
        with open(pen, encoding="utf-8") as f:
            pj = json.load(f)
        res["mesh_every"] = pj["every"]
        for g, s in pj["summary"].items():
            if g == "feet":
                continue
            res["groups"].setdefault(g, {}).update({"pen_max_mm": s["max_m"] * 1000, "pen_max_t": s["worst_t"], "pen_p99_mm": s["p99_m"] * 1000,
                                                    "pen_frames_over_5mm": s["frames_over_5mm"], "pen_frames_over_15mm": s["frames_over_15mm"],
                                                    "mesh_stretch_p99": s["stretch_p99"], "mesh_stretch_max": s["stretch_max"]})
        res["mesh_pen"] = bench_layout(a.rig, pj, scenes)
        res["feet_below_floor"] = pj["summary"].get("feet")
    res["credit"] = "(c) Unity Technologies Japan/UCL"
    with open(out, "w", encoding="utf-8") as f:
        json.dump(res, f, indent=1)
    print(f"[measure] {a.rig}: still windows {len(windows)} ({sum(b - a for a, b in windows):.1f} s), step {res['step_usec_mean']:.0f} us")
    print(f"[measure] {'group':9s} {'pen max':>8s} {'at s':>6s} {'p99':>6s} {'>5mm':>6s} {'>15mm':>6s} {'str p99':>8s} {'str max':>8s} {'jit ratio':>10s} {'8Hz rms':>8s}")
    for g, s in res["groups"].items():
        jr = s.get("idle_jitter_ratio")
        print(f"[measure] {g:9s} {s.get('pen_max_mm', float('nan')):8.1f} {s.get('pen_max_t', float('nan')):6.1f} {s.get('pen_p99_mm', float('nan')):6.1f} "
              f"{100 * s.get('pen_frames_over_5mm', float('nan')):5.1f}% {100 * s.get('pen_frames_over_15mm', float('nan')):5.1f}% "
              f"{s.get('mesh_stretch_p99', float('nan')):8.3f} {s.get('mesh_stretch_max', float('nan')):8.3f} "
              f"{(jr if jr is not None else float('nan')):10.3g} {s.get('idle_8hz_rms_mm') or float('nan'):8.3f}")
    sk = res["groups"]["skirt"]
    print(f"[measure] skirt ring stretch p99 {sk['ring_stretch_p99']:.3f}, max {sk['ring_stretch_max']:.3f} ({sk['ring_stretch_max_at']}, t={sk['ring_stretch_max_t']:.2f} s), compression p1 {sk['ring_compress_p1']:.3f}")


if __name__ == "__main__":
    main()
