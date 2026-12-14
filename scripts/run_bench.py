"""Runs the measuring course (bench/measure.gd) for every condition of docs/DESIGN.md chapter 1 and
writes one summary.

    python scripts/run_bench.py --godot <godot executable> [--out out/bench] [--quick] [--check]

Runs (each headless, on the same figure and course):

* this addon and the standard SpringBoneSimulator3D (godot-springbone-rigkit settings) at 60 fps,
* this addon at 30 and 144 fps and at 60 fps with frame times jittered by +-30 % (frame-rate RMS),
* this addon twice more at 60 fps (bit-for-bit reproducibility) and the bare animation ("rigid",
  for the idle jitter ratio),
* this addon with Reset teleports (the DESIGN teleport measure: distance from the animated pose in the
  teleport frame),
* timing of 1 and 50 figures,
* this addon at 60 fps under the small perturbations of bench/setups.gd PERTURBATIONS (collider radii
  and the course's position): the solver is chaotic, so pen_max and the idle jitter ratio are judged
  on the worst of them (perturbation 0 is the plain run).

Writes <out>/summary.json and prints a table. With --check, exits with code 1 when a threshold of
THRESHOLDS is exceeded (used by CI).
"""

import argparse
import json
import math
import os
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, ".."))
GROUPS = ("skirt", "hair", "cape")

# CI thresholds: the regressions that must not come back (values reached on the bench figure, with
# some room). The DESIGN targets that are not met are reported, not enforced; see the README.
THRESHOLDS = {
    "pen_max_m": 0.03,             # any group, this addon, 60 fps
    "edge_p99_m": 0.03,            # the first segment counted beyond the depth of its animated root
    "fps_rms_m": 0.01,             # 30 / 144 / jitter against 60 fps, all joints
    "teleport_from_anim_m": 0.01,  # Reset mode
    "teleport_pop_m": 0.01,        # Keep mode
    "reproducible": True,
    "idle_jitter_ratio": 1.05,
}


def run(godot, args, report=True, timeout=900):
    cmd = [godot, "--headless", "--path", REPO, "-s", "bench/measure.gd", "--"] + args
    fixed = None
    if "--fixed-fps" in args:
        i = args.index("--fixed-fps")
        fixed = args[i + 1]
        cmd = [godot, "--headless", "--fixed-fps", fixed, "--path", REPO, "-s", "bench/measure.gd", "--"] + args[:i] + args[i + 2:]
    p = subprocess.run(cmd, capture_output=True, text=True, timeout=timeout)
    for line in p.stdout.splitlines():
        if line.startswith("REPORT "):
            return json.loads(line[7:])
    if report:
        raise SystemExit("no REPORT from: " + " ".join(cmd) + "\n" + p.stdout[-2000:] + p.stderr[-2000:])
    return None


def load_frames(path):
    with open(path, encoding="utf-8") as f:
        return json.load(f)["frames"]


def positions_at(frames, times):
    """Joint positions (figure frame) linearly interpolated at the given times."""
    ts = [f["t"] for f in frames]
    out = []
    k = 0
    for t in times:
        while k + 1 < len(ts) and ts[k + 1] < t:
            k += 1
        if k + 1 >= len(ts):
            out.append(frames[-1]["pos"])
            continue
        t0, t1 = ts[k], ts[k + 1]
        u = 0.0 if t1 <= t0 else min(1.0, max(0.0, (t - t0) / (t1 - t0)))
        a, b = frames[k]["pos"], frames[k + 1]["pos"]
        out.append([x + (y - x) * u for x, y in zip(a, b)])
    return out


def rms_between(fa, fb, t0=0.5, t1=13.1, dt=1.0 / 30.0):
    """RMS distance of all joints between two runs, sampled every dt from t0 to t1 (before the
    teleport: after it the runs are compared from a reset)."""
    times = []
    t = t0
    while t <= t1:
        times.append(t)
        t += dt
    pa = positions_at(fa, times)
    pb = positions_at(fb, times)
    s = 0.0
    n = 0
    for a, b in zip(pa, pb):
        for i in range(0, min(len(a), len(b)) - 2, 3):
            d2 = (a[i] - b[i]) ** 2 + (a[i + 1] - b[i + 1]) ** 2 + (a[i + 2] - b[i + 2]) ** 2
            s += d2
            n += 1
    return math.sqrt(s / max(1, n))


def high_band_energy(values, fps, cutoff=8.0):
    """Energy above cutoff (Hz) of a sampled signal: linear trend removed and a Hann window, so a slow
    swing that dies out does not leak into the high band."""
    n = len(values)
    if n < 8:
        return 0.0
    ts = list(range(n))
    tm = (n - 1) / 2.0
    vm = sum(values) / n
    slope = sum((t - tm) * (v - vm) for t, v in zip(ts, values)) / max(1e-12, sum((t - tm) ** 2 for t in ts))
    x = [(v - vm - slope * (t - tm)) * (0.5 - 0.5 * math.cos(2 * math.pi * t / (n - 1))) for t, v in zip(ts, values)]
    e = 0.0
    for k in range(1, n // 2 + 1):
        f = k * fps / n
        if f < cutoff:
            continue
        re = sum(x[i] * math.cos(2 * math.pi * k * i / n) for i in range(n))
        im = sum(x[i] * math.sin(2 * math.pi * k * i / n) for i in range(n))
        e += re * re + im * im
    return e


IDLE_WINDOWS = ((13.4, 14.1), (14.35, 15.1))  # standing still after the teleport and after the cut


def idle_energy(frames, fps):
    return sum(high_band_energy(idle_tip_speeds(frames, t0, t1), fps) for t0, t1 in IDLE_WINDOWS)


def idle_tip_speeds(frames, t0, t1):
    """Per frame, the mean speed of all joints (figure frame) between t0 and t1."""
    sel = [f for f in frames if t0 <= f["t"] <= t1]
    out = []
    for a, b in zip(sel, sel[1:]):
        dt = b["t"] - a["t"]
        if dt <= 0:
            continue
        s = 0.0
        n = 0
        for i in range(0, len(a["pos"]) - 2, 3):
            s += math.sqrt(sum((b["pos"][i + c] - a["pos"][i + c]) ** 2 for c in range(3))) / dt
            n += 1
        out.append(s / max(1, n))
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--godot", required=True)
    ap.add_argument("--out", default=os.path.join(REPO, "out", "bench"))
    ap.add_argument("--quick", action="store_true", help="skip the 50-figure timing")
    ap.add_argument("--check", action="store_true")
    ap.add_argument("--perturbations", type=int, default=8,
                    help="run the first n perturbations of bench/setups.gd (1 = the plain run only)")
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    o = lambda name: os.path.join(a.out, name)  # noqa: E731
    S = {"conditions": {}}

    print("[bench] 60 fps, both rigs", flush=True)
    rep_af = run(a.godot, ["--fixed-fps", "60", "--rig", "afterflow", "--frames", o("frames_afterflow_60.json")])
    rep_st = run(a.godot, ["--fixed-fps", "60", "--rig", "standard", "--frames", o("frames_standard_60.json")])
    S["afterflow_60"] = rep_af
    S["standard_60"] = rep_st
    print("[bench] frame rates", flush=True)
    for name, args in (("30", ["--fixed-fps", "30"]), ("144", ["--fixed-fps", "144"]),
                       ("jitter", ["--fixed-fps", "60", "--manual", "60", "--jitter", "0.3"])):
        for rig in ("afterflow", "standard"):
            S[f"{rig}_{name}"] = run(a.godot, args + ["--rig", rig, "--frames", o(f"frames_{rig}_{name}.json")])
    print("[bench] reproducibility, rigid, reset teleports", flush=True)
    run(a.godot, ["--fixed-fps", "60", "--rig", "afterflow", "--frames", o("frames_afterflow_60b.json")])
    run(a.godot, ["--fixed-fps", "60", "--rig", "rigid", "--frames", o("frames_rigid_60.json")])
    S["afterflow_reset"] = run(a.godot, ["--fixed-fps", "60", "--rig", "afterflow", "--set", "teleport_mode=0"])
    print("[bench] perturbations", flush=True)
    perturbed = {0: rep_af}
    for k in range(1, a.perturbations):
        perturbed[k] = run(a.godot, ["--fixed-fps", "60", "--rig", "afterflow", "--perturb", str(k),
                                     "--frames", o(f"frames_afterflow_60_p{k}.json")])
    if not a.quick:
        print("[bench] 50 figures", flush=True)
        S["afterflow_perf50"] = run(a.godot, ["--fixed-fps", "60", "--rig", "afterflow", "--perf", "50"])["perf"]
        S["standard_perf50"] = run(a.godot, ["--fixed-fps", "60", "--rig", "standard", "--perf", "50"])["perf"]

    # derived values
    F = {k: load_frames(o(f"frames_{k}.json")) for k in
         ("afterflow_60", "standard_60", "afterflow_30", "afterflow_144", "afterflow_jitter",
          "standard_30", "standard_144", "standard_jitter", "afterflow_60b", "rigid_60")}
    D = {}
    for rig in ("afterflow", "standard"):
        # walk and turn (1.5 - 5.6 s): steady motion. The whole course: the run, the jump and the crouch
        # are chaotic (small input differences grow), for any solver.
        D[f"{rig}_fps_rms"] = {c: rms_between(F[f"{rig}_60"], F[f"{rig}_{c}"], 1.5, 5.6) for c in ("30", "144", "jitter")}
        D[f"{rig}_fps_rms_course"] = {c: rms_between(F[f"{rig}_60"], F[f"{rig}_{c}"]) for c in ("30", "144", "jitter")}
    D["reproducible"] = all(x["pos"] == y["pos"] for x, y in zip(F["afterflow_60"], F["afterflow_60b"])) and \
        len(F["afterflow_60"]) == len(F["afterflow_60b"])
    e_anim = idle_energy(F["rigid_60"], 60.0)
    # the ratio is of the mean speeds over the same joints: a rigid record of another rig (fewer bones)
    # gave 2.10 for a run whose ratio is 3.48
    for rig in ("afterflow", "standard"):
        if len(F[f"{rig}_60"][0]["pos"]) != len(F["rigid_60"][0]["pos"]):
            raise SystemExit(f"[bench] the rigid record and {rig}_60 have different joints")
    for rig in ("afterflow", "standard"):
        e = idle_energy(F[f"{rig}_60"], 60.0)
        D[f"{rig}_idle_jitter_ratio"] = e / e_anim if e_anim > 0 else float("inf")
    # the worst over the perturbations (perturbation 0 = the plain run)
    worst_pen = {g: max(perturbed[k][g]["pen_max"] for k in perturbed) for g in GROUPS}
    jit = {0: D["afterflow_idle_jitter_ratio"]}
    for k in perturbed:
        if k > 0:
            jit[k] = idle_energy(load_frames(o(f"frames_afterflow_60_p{k}.json")), 60.0) / e_anim if e_anim > 0 else float("inf")
    D["perturbed_pen_max"] = {g: [perturbed[k][g]["pen_max"] for k in sorted(perturbed)] for g in GROUPS}
    D["perturbed_idle_jitter_ratio"] = [jit[k] for k in sorted(jit)]
    S["derived"] = D

    # table
    rows = []
    for g in GROUPS:
        ra, rs = rep_af[g], rep_st[g]
        rows.append((g, ra, rs))
    print()
    print("| group | metric | Afterflow | standard |")
    print("| --- | --- | --- | --- |")
    for g, ra, rs in rows:
        for k, unit, scale in (("pen_max", "mm", 1000), ("edge_p99", "mm", 1000), ("root_in_max", "mm", 1000), ("under_p95", "mm", 1000), ("under_frames", "share", 1), ("corner_max", "", 1),
                               ("shape_walk_deg", "deg", 1), ("teleport_jump", "mm", 1000),
                               ("stop_overshoot", "mm", 1000), ("stop_settle_s", "s", 1)):
            if k.startswith("under") and g != "cape":
                continue
            nd = 2 if unit == "share" else 1
            print(f"| {g} | {k} {unit} | {ra.get(k, 0) * scale:.{nd}f} | {rs.get(k, 0) * scale:.{nd}f} |")
    print(f"| all | teleport, Reset: solver state - animated pose in that frame mm | "
          f"{S['afterflow_reset']['teleport_state'] * 1000:.2f} | - |")
    print(f"| all | teleport, Reset: shown pose - animated pose (colliders push) mm | "
          f"{max(S['afterflow_reset'][g]['teleport_from_anim'] for g in GROUPS) * 1000:.1f} | "
          f"{max(rep_st[g]['teleport_from_anim'] for g in GROUPS) * 1000:.1f} |")
    for key, what in (("fps_rms", "walk, turn"), ("fps_rms_course", "whole course")):
        ra, rs = D[f"afterflow_{key}"], D[f"standard_{key}"]
        print(f"| all | fps RMS vs 60, {what} mm | 30: {ra['30'] * 1000:.1f} 144: {ra['144'] * 1000:.1f} "
              f"jitter: {ra['jitter'] * 1000:.1f} | 30: {rs['30'] * 1000:.1f} 144: {rs['144'] * 1000:.1f} "
              f"jitter: {rs['jitter'] * 1000:.1f} |")
    print(f"| all | idle >8 Hz energy / animation | {D['afterflow_idle_jitter_ratio']:.3f} | "
          f"{D['standard_idle_jitter_ratio']:.3f} |")
    print(f"| all | worst of {len(perturbed)} perturbations: pen_max mm | "
          + " ".join(f"{g} {worst_pen[g] * 1000:.1f}" for g in GROUPS) + " | - |")
    print(f"| all | worst of {len(perturbed)} perturbations: idle >8 Hz energy / animation | {max(jit.values()):.3f} | - |")
    print(f"| all | reproducible | {D['reproducible']} | - |")
    print(f"| 1 figure | usec per frame (median) | {rep_af['perf']['usec_median']:.0f} | {rep_st['perf']['usec_median']:.0f} |")
    if "afterflow_perf50" in S:
        print(f"| 50 figures | usec per frame (median) | {S['afterflow_perf50']['usec_median']:.0f} | "
              f"{S['standard_perf50']['usec_median']:.0f} |")
    with open(o("summary.json"), "w", encoding="utf-8") as f:
        json.dump(S, f, indent=1)

    if a.check:
        bad = []
        for g in GROUPS:
            if worst_pen[g] > THRESHOLDS["pen_max_m"]:
                bad.append(f"{g} pen_max {worst_pen[g]:.4f} (worst of {len(perturbed)} perturbations)")
            if rep_af[g]["edge_p99"] > THRESHOLDS["edge_p99_m"]:
                bad.append(f"{g} edge_p99 {rep_af[g]['edge_p99']:.4f}")
            if rep_af[g]["teleport_jump"] > THRESHOLDS["teleport_pop_m"]:
                bad.append(f"{g} teleport pop {rep_af[g]['teleport_jump']:.4f}")
        if S["afterflow_reset"]["teleport_state"] > THRESHOLDS["teleport_from_anim_m"]:
            bad.append(f"teleport reset state {S['afterflow_reset']['teleport_state']:.4f}")
        for c, v in D["afterflow_fps_rms"].items():
            if v > THRESHOLDS["fps_rms_m"]:
                bad.append(f"fps rms {c} {v:.4f}")
        if not D["reproducible"]:
            bad.append("not reproducible")
        if max(jit.values()) > THRESHOLDS["idle_jitter_ratio"]:
            bad.append(f"idle jitter ratio {max(jit.values()):.3f} (worst of {len(perturbed)} perturbations)")
        if bad:
            print("[bench] FAILED: " + "; ".join(bad))
            sys.exit(1)
        print("[bench] thresholds OK")


if __name__ == "__main__":
    main()
