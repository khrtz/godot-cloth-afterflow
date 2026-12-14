"""Read the author's UnityChanSpringBone set-up from Prefabs/UnityChanKAGURA.prefab (Unity YAML) and
write it in Godot's axes for the baseline port (bench/kagura/spring_bone.gd).

    python scripts/kagura/read_prefab.py [--data <fetch dest>] [--out out/kagura/springbone.json]

Unity is left-handed; Godot (and the FBX as Godot reads it) right-handed. A Unity transform T_u is the
Godot transform M T_u M with M = diag(-1, 1, 1): positions (x, y, z) -> (-x, y, z), quaternions
(x, y, z, w) -> (x, -y, -z, w). A direction given in a Unity local frame keeps its coordinates up to
the same mirror. The bones' local transforms in the prefab are checked against Godot's rest after the
conversion (bench/kagura/dump_rig.gd's rig.json), so a wrong mirror would be caught.

Output (all in Godot axes, metres):
  managers:  the SpringManager settings (the KAGURA prefab has two; see "managers" in the output)
  colliders: name, kind (sphere / capsule / panel), the bone it hangs on (nearest bone ancestor), its
             transform relative to that bone, radius / height / width
  bones:     every SpringBone (with its local transform in the prefab: SpringBone.Initialize takes
             initialLocalRotation from it; DB_Skirt_D_02_L is turned 5 degrees from the FBX's rest)
             in the order SpringManager.FindSpringBones gives (depth, then the
             prefab's order), with stiffnessForce, dragForce, springForce, radius, angle limits, the
             pivot (bone and local transform), lengthLimitTargets, collider names, and which manager
             updates it
"""

import argparse
import json
import math
import os
import re
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, "..", ".."))
GUIDS = {
    "03118221f4bfcd74ba0ad8075da02411": "SpringBone",
    "af276926b0db1c248a93ab3c1134a6c2": "SpringManager",
    "328bfb8438c749d46ad9174283110a36": "SpringSphereCollider",
    "f228c6e846db8bd4ca8c289bdb7565b9": "SpringCapsuleCollider",
    "a8e7256f2aaf05e47be7fdfced84d489": "SpringPanelCollider",
}
HEAD = re.compile(r"^--- !u!(\d+) &(-?\d+)")


def parse(path):
    docs = {}
    cur = None
    with open(path, encoding="utf-8") as f:
        for line in f:
            m = HEAD.match(line)
            if m:
                cur = {"type": int(m.group(1)), "lines": []}
                docs[m.group(2)] = cur
            elif cur is not None:
                cur["lines"].append(line.rstrip("\n"))
    return docs


def fields(lines):
    """A small reader for the two-level Unity YAML used here (maps, inline maps, lists of maps)."""
    out = {}
    key = None
    sub = None
    joined = []
    for ln in lines[1:]:  # long inline maps wrap onto indented continuation lines
        if joined and joined[-1].count("{") > joined[-1].count("}"):
            joined[-1] += " " + ln.strip()
        else:
            joined.append(ln)
    for ln in joined:
        if not ln.strip():
            continue
        ind = len(ln) - len(ln.lstrip(" "))
        s = ln.strip()
        if ind == 2 and not s.startswith("- "):
            k, _, v = s.partition(":")
            v = v.strip()
            key = k
            sub = None
            out[k] = _val(v) if v else None
        elif s.startswith("- "):
            item = _val(s[2:])
            if not isinstance(out.get(key), list):
                out[key] = []
            out[key].append(item)
        elif ind == 4 and key is not None:
            k, _, v = s.partition(":")
            if not isinstance(out.get(key), dict):
                out[key] = {}
            out[key][k] = _val(v.strip())
    return out


def _val(v):
    if v.startswith("{") and v.endswith("}"):
        d = {}
        for part in v[1:-1].split(","):
            k, _, x = part.partition(":")
            d[k.strip()] = _val(x.strip())
        return d
    if v == "[]":
        return []
    try:
        return int(v)
    except ValueError:
        pass
    try:
        return float(v)
    except ValueError:
        return v


def g_pos(p):
    return [-float(p["x"]), float(p["y"]), float(p["z"])]


def g_rot(q):
    return [float(q["x"]), -float(q["y"]), -float(q["z"]), float(q["w"])]


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--data", default=os.environ.get("AF_KAGURA_DIR") or os.path.join(REPO, "out", "kagura", "data"))
    p.add_argument("--rig", default=os.path.join(REPO, "out", "kagura", "rig.json"))
    p.add_argument("--out", default=os.path.join(REPO, "out", "kagura", "springbone.json"))
    a = p.parse_args()
    docs = parse(os.path.join(a.data, "src", "Prefabs", "UnityChanKAGURA.prefab"))
    F = {k: fields(d["lines"]) for k, d in docs.items()}
    go_name = {k: f.get("m_Name") for k, f in F.items() if docs[k]["type"] == 1}
    tf = {k: f for k, f in F.items() if docs[k]["type"] == 4}
    tf_of_go = {f["m_GameObject"]["fileID"]: k for k, f in tf.items()}
    name_of_tf = {k: str(go_name[str(f["m_GameObject"]["fileID"])]) for k, f in tf.items()}
    parent = {k: str(f["m_Father"]["fileID"]) for k, f in tf.items()}
    children_order = {k: [str(c["fileID"]) for c in (f.get("m_Children") or [])] for k, f in tf.items()}

    def depth(k):
        d = 0
        while k in tf:
            k = parent[k]
            d += 1
        return d

    def path(k):
        out = []
        while k in tf:
            out.append(name_of_tf[k])
            k = parent[k]
        return "/".join(reversed(out))

    comps = {}
    for k, d in docs.items():
        if d["type"] == 114:
            g = F[k].get("m_Script", {}).get("guid")
            if g in GUIDS:
                comps[k] = (GUIDS[g], F[k])
    tf_of_comp = {k: tf_of_go[c["m_GameObject"]["fileID"]] for k, (_, c) in comps.items()}

    with open(a.rig, encoding="utf-8") as f:
        rig = json.load(f)
    rest = {b["name"]: b for b in rig["bones"]}

    # check the mirror on the bones present in both
    worst_p = 0.0
    worst_q = 0.0
    nb = 0
    for k, f in tf.items():
        n = name_of_tf[k]
        if n in rest and rest[n]["parent"] >= 0:
            gp = g_pos(f["m_LocalPosition"])
            gq = g_rot(f["m_LocalRotation"])
            rp = rest[n]["rest"][:3]
            rq = rest[n]["rest"][3:]
            worst_p = max(worst_p, math.dist(gp, rp))
            dot = abs(sum(x * y for x, y in zip(gq, rq)))
            worst_q = max(worst_q, math.degrees(2 * math.acos(min(1.0, dot))))
            nb += 1
    print(f"[prefab] {nb} bone transforms against Godot's rest: worst position {worst_p * 1000:.3f} mm, rotation {worst_q:.3f} deg")

    def owner_bone(k):
        """Nearest ancestor (or self) that is a skeleton bone, and the transform from it."""
        chain = []
        while k in tf and name_of_tf[k] not in rest:
            chain.append(k)
            k = parent[k]
        return (name_of_tf[k] if k in tf else None), list(reversed(chain))

    def local_from_bone(k):
        bone, chain = owner_bone(k)
        # compose the local transforms below the bone (Godot axes)
        P = [0.0, 0.0, 0.0]
        Q = [0.0, 0.0, 0.0, 1.0]
        for c in chain:
            lp = g_pos(tf[c]["m_LocalPosition"])
            lq = g_rot(tf[c]["m_LocalRotation"])
            P = _add(P, _rot(Q, lp))
            Q = _qmul(Q, lq)
        sc = tf[k]["m_LocalScale"]
        return bone, P, Q, [float(sc["x"]), float(sc["y"]), float(sc["z"])]

    colliders = {}
    for k, (kind, c) in comps.items():
        if not kind.endswith("Collider"):
            continue
        t = tf_of_comp[k]
        bone, P, Q, S = local_from_bone(t)
        e = {"name": name_of_tf[t], "kind": kind.replace("Spring", "").replace("Collider", "").lower(), "bone": bone,
             "position": P, "rotation": Q, "scale": S, "path": path(t), "enabled": int(c.get("m_Enabled", 1))}
        for fld in ("radius", "height", "width"):
            if fld in c:
                e[fld] = float(c[fld])
        colliders[k] = e

    managers = []
    for k, (kind, c) in comps.items():
        if kind == "SpringManager":
            managers.append({"id": k, "object": path(tf_of_comp[k]), "enabled": int(c.get("m_Enabled", 1)),
                             **{f: c.get(f) for f in ("automaticUpdates", "isPaused", "simulationFrameRate", "dynamicRatio", "bounce", "friction",
                                                      "enableAngleLimits", "enableCollision", "enableLengthLimits", "collideWithGround", "groundHeight")},
                             "gravity": g_pos(c["gravity"])})

    def under(t, m_tf):
        while t in tf:
            if t == m_tf:
                return True
            t = parent[t]
        return False

    sibling_index = {}
    for k in tf:
        for i, c in enumerate(children_order.get(k, [])):
            sibling_index[c] = i

    def order_key(t):
        keys = []
        while t in tf:
            keys.append(sibling_index.get(t, 0))
            t = parent[t]
        return list(reversed(keys))

    bones = []
    for k, (kind, c) in comps.items():
        if kind != "SpringBone":
            continue
        t = tf_of_comp[k]
        n = name_of_tf[t]
        piv = c.get("pivotNode", {}).get("fileID", 0)
        pivot = None
        if piv:
            pt = str(piv)
            pb, PP, PQ, _ = local_from_bone(pt)
            pivot = {"name": name_of_tf[pt], "bone": pb, "position": PP, "rotation": PQ}
        llt = [name_of_tf[str(x["fileID"])] for x in (c.get("lengthLimitTargets") or []) if x.get("fileID")]
        cols = []
        for lst in ("sphereColliders", "capsuleColliders", "panelColliders"):
            for x in (c.get(lst) or []):
                fid = str(x.get("fileID", 0))
                if fid in colliders:
                    cols.append(colliders[fid]["name"])
        mgr = [i for i, m in enumerate(managers) if under(t, tf_of_comp[m["id"]])]
        ya = c.get("yAngleLimits") or {}
        za = c.get("zAngleLimits") or {}
        bones.append({"name": n, "in_skeleton": n in rest, "enabled": int(c.get("m_Enabled", 1)),
                      "local_position": g_pos(tf[t]["m_LocalPosition"]), "local_rotation": g_rot(tf[t]["m_LocalRotation"]),
                      "depth": depth(t), "order": order_key(t), "managers": mgr,
                      "stiffnessForce": float(c["stiffnessForce"]), "dragForce": float(c["dragForce"]),
                      "springForce": g_pos(c["springForce"]), "windInfluence": float(c.get("windInfluence", 0)),
                      "angularStiffness": float(c.get("angularStiffness", 100)),
                      "yAngleLimits": {"active": int(ya.get("active", 0)), "min": float(ya.get("min", 0)), "max": float(ya.get("max", 0))},
                      "zAngleLimits": {"active": int(za.get("active", 0)), "min": float(za.get("min", 0)), "max": float(za.get("max", 0))},
                      "pivot": pivot, "lengthLimitTargets": llt, "radius": float(c["radius"]), "colliders": cols})
    bones.sort(key=lambda b: (b["depth"], b["order"]))
    for b in bones:
        del b["order"]
    for m in managers:
        del m["id"]
    out = {"source": "Prefabs/UnityChanKAGURA.prefab (UnityChanKAGURA 1.0.4); (c) Unity Technologies Japan/UCL",
           "axes": "Godot (Unity x mirrored)", "mirror_check": {"bones": nb, "worst_position_m": worst_p, "worst_rotation_deg": worst_q},
           "managers": managers, "colliders": sorted(colliders.values(), key=lambda c: c["name"]), "bones": bones}
    os.makedirs(os.path.dirname(a.out), exist_ok=True)
    with open(a.out, "w", encoding="utf-8") as f:
        json.dump(out, f, indent=1)
    used = sorted({c for b in bones for c in b["colliders"]})
    print(f"[prefab] managers {len(managers)}: " + "; ".join(f"{m['object']} (dynamicRatio {m['dynamicRatio']}, ground {m['collideWithGround']})" for m in managers))
    print(f"[prefab] spring bones {len(bones)} (not in the skeleton: {[b['name'] for b in bones if not b['in_skeleton']]}),"
          f" with pivot {sum(1 for b in bones if b['pivot'])}, angle limits {sum(1 for b in bones if b['yAngleLimits']['active'] or b['zAngleLimits']['active'])},"
          f" length limits {sum(1 for b in bones if b['lengthLimitTargets'])}")
    print(f"[prefab] managers per bone: {sorted({tuple(b['managers']) for b in bones})}")
    print(f"[prefab] colliders {len(colliders)} (used {len(used)}): " + ", ".join(f"{c['name']}<{c['kind']}>@{c['bone']}" for c in sorted(colliders.values(), key=lambda c: c['name'])))


def _add(a, b):
    return [a[0] + b[0], a[1] + b[1], a[2] + b[2]]


def _qmul(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return [aw * bx + ax * bw + ay * bz - az * by, aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw, aw * bw - ax * bx - ay * by - az * bz]


def _rot(q, v):
    x, y, z, w = q
    u = (x, y, z)
    t = [2 * (u[1] * v[2] - u[2] * v[1]), 2 * (u[2] * v[0] - u[0] * v[2]), 2 * (u[0] * v[1] - u[1] * v[0])]
    c = [u[1] * t[2] - u[2] * t[1], u[2] * t[0] - u[0] * t[2], u[0] * t[1] - u[1] * t[0]]
    return [v[0] + w * t[0] + c[0], v[1] + w * t[1] + c[1], v[2] + w * t[2] + c[2]]


if __name__ == "__main__":
    sys.exit(main())
