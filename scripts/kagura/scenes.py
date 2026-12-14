"""Pick the scenes of the KAGURA dance to look at: turns, jumps, arm swings, sudden stops; and the still
windows (for the idle jitter). From the recording of the dance alone (bench/kagura/run.gd --rig rigid).

    python scripts/kagura/scenes.py [--rec out/kagura/rec_rigid] [--out out/kagura/scenes.json]

turn   fastest yaw of the hips (deg/s, over 0.2 s)
jump   highest rise of both feet above their planted height (both off the floor)
swing  fastest hand (m/s)
stop   largest drop of the body's speed (hips and hands) to nearly still within 0.25 s
still  windows of 0.7 s or more where every body joint moves less than 6 cm/s (figure frame)
Each kind gives its best moments at least 8 s apart. Times are in seconds of the dance.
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
GAP_S = 8.0


def load(path):
    with open(path + ".json", encoding="utf-8") as f:
        info = json.load(f)
    n = len(info["bones"])
    d = np.fromfile(path + ".f32", dtype="<f4").reshape(-1, n, 7).astype(np.float64)
    return info, d


def peaks(score, times, k, gap=GAP_S):
    order = np.argsort(-score)
    out = []
    for i in order:
        if not np.isfinite(score[i]):
            continue
        if all(abs(times[i] - times[j]) >= gap for j in out):
            out.append(i)
        if len(out) >= k:
            break
    return out


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--rec", default=os.path.join(REPO, "out", "kagura", "rec_rigid"))
    p.add_argument("--out", default=os.path.join(REPO, "out", "kagura", "scenes.json"))
    p.add_argument("--per-kind", type=int, default=3)
    a = p.parse_args()
    info, d = load(a.rec)
    idx = {n: i for i, n in enumerate(info["bones"])}
    t = np.asarray(info["times"])
    fps = info["fps"]
    hips = d[:, idx["CH_Hips"]]
    # yaw of the hips' forward (+z of the rest frame turned with the hips)
    rest_q = hips[0, 3:]
    fwd = kq.qrot(hips[:, 3:], kq.qrot(kq.qinv(rest_q), np.array([0.0, 0.0, 1.0])))
    yaw = np.unwrap(np.arctan2(fwd[:, 0], fwd[:, 2]))
    w = max(1, int(0.2 * fps))
    yaw_rate = np.full(len(t), -np.inf)
    yaw_rate[w:-w] = np.degrees(np.abs(yaw[2 * w:] - yaw[:-2 * w])) / (2 * w / fps)
    feet = np.minimum(d[:, idx["CH_Foot_L"], 1], d[:, idx["CH_Foot_R"], 1])
    planted = np.percentile(feet, 10)
    jump = feet - planted
    hands = [idx["CH_Hand_L"], idx["CH_Hand_R"]]
    hand_v = np.zeros(len(t))
    for h in hands:
        v = np.linalg.norm(np.gradient(d[:, h, :3], axis=0), axis=1) * fps
        hand_v = np.maximum(hand_v, v)
    body = [idx[n] for n in info["bones"] if n.startswith("CH_") and "Finger" not in n]
    speed = np.linalg.norm(np.gradient(d[:, body, :3], axis=0), axis=2) * fps   # per joint
    body_v = speed.mean(1)
    k = max(1, int(0.25 * fps))
    stop = np.full(len(t), -np.inf)
    after_max = np.array([speed[i:i + k].max() if i + k <= len(t) else np.inf for i in range(len(t))])
    stop[k:-k] = (body_v[:-2 * k] - body_v[2 * k:])
    stop[after_max > 0.25] = -np.inf   # must come to nearly still
    still = speed.max(1) < 0.06
    windows = []
    i = 0
    while i < len(t):
        if still[i]:
            j = i
            while j < len(t) and still[j]:
                j += 1
            if (j - i) / fps >= 0.7:
                windows.append([round(float(t[i]), 3), round(float(t[j - 1]), 3)])
            i = j
        else:
            i += 1
    res = {"turn": [], "jump": [], "swing": [], "stop": [], "still": windows,
           "planted_foot_y_m": float(planted)}
    for kind, score, unit in (("turn", yaw_rate, "deg/s"), ("jump", jump, "m"), ("swing", hand_v, "m/s"), ("stop", stop, "m/s")):
        for i in peaks(score, t, a.per_kind):
            res[kind].append({"t": round(float(t[i]), 3), "value": round(float(score[i]), 3), "unit": unit})
    with open(a.out, "w", encoding="utf-8") as f:
        json.dump(res, f, indent=1)
    for kind in ("turn", "jump", "swing", "stop"):
        print(f"[scenes] {kind:5s}", ", ".join(f"{x['t']:.2f} s ({x['value']} {x['unit']})" for x in res[kind]))
    print(f"[scenes] still windows: {len(windows)}, total {sum(b - a for a, b in windows):.1f} s; first {windows[:4]}")


if __name__ == "__main__":
    main()
