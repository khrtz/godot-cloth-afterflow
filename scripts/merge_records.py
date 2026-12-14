"""Merge two recordings of bench/measure.gd (--record) into the frames file of render_frames.py.

    python scripts/merge_records.py --standard out/bench/rec_standard.json \
        --afterflow out/bench/rec_afterflow.json --out out/bench/frames_render.json [--fps 30]

Both recordings must come from the same course at the same frame rate. ``--fps`` keeps every n-th frame
so the result has about that rate.
"""

import argparse
import json


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--standard", required=True)
    p.add_argument("--afterflow", required=True)
    p.add_argument("--out", required=True)
    p.add_argument("--fps", type=float, default=30.0)
    a = p.parse_args()
    recs = {}
    for key, path in (("standard", a.standard), ("afterflow", a.afterflow)):
        with open(path, encoding="utf-8") as f:
            recs[key] = json.load(f)
    names = recs["standard"]["bones"]
    if recs["afterflow"]["bones"] != names:
        raise SystemExit("the two recordings have different bones")
    fs, fa = recs["standard"]["frames"], recs["afterflow"]["frames"]
    n = min(len(fs), len(fa))
    dt = (fs[-1]["t"] - fs[0]["t"]) / max(1, len(fs) - 1)
    step = max(1, round(1.0 / (a.fps * dt))) if dt > 0 else 1
    out = []
    for i in range(0, n, step):
        s, f = fs[i], fa[i]
        if abs(s["t"] - f["t"]) > 1e-3:
            raise SystemExit(f"frame {i}: times differ ({s['t']} / {f['t']})")
        poses = {}
        for key, q in (("standard", s), ("afterflow", f)):
            flat = q["pose"]
            poses[key] = [flat[12 * b:12 * b + 12] for b in range(len(names))]
        out.append({"t": s["t"], "phase": s["phase"], "poses": poses,
                    "inside": {"standard": s["inside"], "afterflow": f["inside"]}})
    with open(a.out, "w", encoding="utf-8") as f:
        json.dump({"bones": names, "fps": 1.0 / (dt * step) if dt > 0 else a.fps, "frames": out}, f)
    print(f"{len(out)} frames, every {step}. frame -> {a.out}")


if __name__ == "__main__":
    main()
