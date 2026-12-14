"""Draft of Afterflow's group definition for UnityChanKAGURA, from the author's bones (docs/DESIGN.md
chapter 3, "author's bones"). Bone lists and collider roles only: M2 (skirt) and M3 (hair, sleeves,
wings, ribbons) run them.

    python scripts/kagura/draft_groups.py [--out bench/kagura/groups.json]

Reads out/kagura/rig.json (bench/kagura/dump_rig.gd) and out/kagura/springbone.json
(read_prefab.py). Writes bone names, the author's spring bones and colliders, and a few rest-pose
lengths (no mesh data).

Decisions in the draft:
* Skirt: a closed ring of 11 columns in the order around the waist, front centre first (F_C, then the
  left side around the back to the right). Every column starts at the waistband (the head of its first
  bone, pinned, follows the animation). B..F have 4 bones, A (front panels) 6 with A_00 a short fixed
  piece the author uses as A_01's pivot. The author simulates only the middle bones (B..F: _02, _03;
  A: _01.._04); the draft simulates every bone below the pinned row, so the first segment (_01) can
  move too. The hem spacing at rest gives the margin c^2 / 8r of chapter 3 (r: the author's thigh
  capsule radius).
* Sleeves: per arm an open surface of 2 columns (A, B) hanging from DB_Sode_Twist (on the forearm),
  and C (2 bones from the upper arm) as a line linked to the nearer column.
* Wings (DB_Wing), back ribbon (DB_Ribbon), collar tails (DB_Se_A): one-column bands.
* Ponytail: a 2-bone stem (E_01, E_02) and 7 strands from it; neighbouring strands (by their angle
  around the stem at rest) linked by weak range constraints.
* Front and side hair, headgear tails (DB_Hontai), bust, shin ornaments (DB_Leg): lines.
  F1_01_R, F2_01_L/R, DB_Yui_01 and DB_Sode_Twist are not simulated by the author: listed as static.
* Collider roles (chapter 2): driver = the shapes the group's reference is built from (legs, hips,
  torso for the skirt and wings; the arm for its sleeve); contact = solved in the physics (arms, hands,
  head, torso for hair; the floor). The author's colliders are used as they are; two kinds are missing
  and proposed: hands (spheres on CH_Hand_L/R) and the floor (plane y = 0).
"""

import argparse
import json
import math
import os
import re

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, "..", ".."))
OUT = os.path.join(REPO, "out", "kagura")
RING = ["F_C", "A_L", "B_L", "C_L", "D_L", "E_L", "E_R", "D_R", "C_R", "B_R", "A_R"]
LEG_DRIVERS = ["COL_Hip", "COL_Hip_L", "COL_Hip_R", "COL_Thigh_Cap_L", "COL_Thigh_Cap_R", "COL_Thigh_Plane_L",
               "COL_Thigh_Plane_R", "COL_Shin_L", "COL_Shin_R", "COL_Shin_Plane_L", "COL_Shin_Plane_R"]
ARMS = ["COL_UpperArmL", "COL_UpperArmR", "COL_ForeArmL", "COL_ForeArmR"]
NEW = ["hand_L", "hand_R", "floor"]


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--out", default=os.path.join(REPO, "bench", "kagura", "groups.json"))
    a = p.parse_args()
    with open(os.path.join(OUT, "rig.json"), encoding="utf-8") as f:
        rig = json.load(f)
    with open(os.path.join(OUT, "springbone.json"), encoding="utf-8") as f:
        sb = json.load(f)
    names = [b["name"] for b in rig["bones"]]
    par = {b["name"]: (names[b["parent"]] if b["parent"] >= 0 else None) for b in rig["bones"]}
    kids = {}
    for n in names:
        kids.setdefault(par[n], []).append(n)
    G = {b["name"]: np.array(b["global"][:3]) for b in rig["bones"]}
    springs = {b["name"]: b for b in sb["bones"]}
    cols = {c["name"]: c for c in sb["colliders"]}

    def chain(first):
        out = [first]
        while len(kids.get(out[-1], [])) == 1:
            out.append(kids[out[-1]][0])
        return out

    def col_users(prefix):
        return sorted({c for b in sb["bones"] if b["name"].startswith(prefix) for c in b["colliders"]})

    def author(bones):
        return [b for b in bones if b in springs]

    groups = []
    # skirt
    skirt_cols = []
    for cid in RING:
        letter, side = cid.split("_")
        bones = sorted([n for n in names if re.match(rf"^DB_Skirt_{letter}_\d\d_{side}$", n)])
        skirt_cols.append({"id": cid, "bones": bones, "author_springs": author(bones)})
    thigh_r = cols["COL_Thigh_Cap_L"]["radius"]
    hem = []
    for k in range(len(RING)):
        a_, b_ = skirt_cols[k]["bones"][-1], skirt_cols[(k + 1) % len(RING)]["bones"][-1]
        c = float(np.linalg.norm(G[a_] - G[b_]))
        hem.append({"between": f"{RING[k]}-{RING[(k + 1) % len(RING)]}", "spacing_m": round(c, 4),
                    "margin_m": round(c * c / (8 * thigh_r), 4)})
    groups.append({
        "name": "skirt", "kind": "surface", "ring": "closed", "root": "DB_Skirt_Root", "root_parent": par["DB_Skirt_Root"],
        "columns": skirt_cols, "pinned": "the head of each column's first bone (waistband)",
        "hem_last_bone_head": hem, "thigh_radius_m": thigh_r,
        "colliders": {"driver": LEG_DRIVERS, "contact": ARMS + NEW},
        "author_colliders": col_users("DB_Skirt_"),
        "milestone": "M2"})
    # sleeves
    for s in ("L", "R"):
        twist = f"DB_Sode_Twist_{s}"
        colsA = chain(f"DB_Sode_A_01_{s}")
        colsB = chain(f"DB_Sode_B_01_{s}")
        lineC = chain(f"DB_Sode_C_01_{s}")
        side_arm = [f"COL_UpperArm{s}", f"COL_ForeArm{s}"]
        groups.append({
            "name": f"sleeve_{s}", "kind": "surface", "ring": "open", "root": twist, "root_parent": par[twist],
            "columns": [{"id": "B", "bones": colsB, "author_springs": author(colsB)},
                        {"id": "A", "bones": colsA, "author_springs": author(colsA)}],
            "lines": [{"id": "C", "bones": lineC, "root_parent": par[lineC[0]], "author_springs": author(lineC),
                       "link_to": "A"}],
            "static": [twist],
            "colliders": {"driver": side_arm,
                          "contact": [c for c in col_users("DB_Sode_") if c not in side_arm] + [f"hand_{s}", "floor"]},
            "author_colliders": col_users("DB_Sode_"),
            "milestone": "M3"})
    # bands: wings, back ribbon, collar tails
    for prefix, name, driver, contact in (
            ("DB_Wing", "wing", ["skirt reference surface", "COL_Hip", "COL_Hip_L", "COL_Hip_R", "COL_Thigh_Cap_L", "COL_Thigh_Cap_R"], ARMS + NEW),
            ("DB_Ribbon", "back_ribbon", ["COL_Chest", "COL_Spine"], ["COL_UpperArmL", "COL_UpperArmR", "hand_L", "hand_R"]),
            ("DB_Se_A", "collar_tail", ["COL_Chest", "COL_Spine"], ["COL_UpperArmL", "COL_UpperArmR", "hand_L", "hand_R"])):
        for s in ("L", "R"):
            bones = chain(f"{prefix}_01_{s}")
            groups.append({"name": f"{name}_{s}", "kind": "band", "bones": bones, "root_parent": par[bones[0]],
                           "author_springs": author(bones), "width_m": None,
                           "width_note": "half the width of the band's mesh (Back) at rest: to measure in M3",
                           "twist": "from the root's orientation (single band)",
                           "colliders": {"driver": driver, "contact": contact},
                           "author_colliders": col_users(f"{prefix}_"), "milestone": "M3"})
    # ponytail
    stem = ["DB_HairPonny_E_01", "DB_HairPonny_E_02"]
    starts = kids["DB_HairPonny_E_02"]
    axis = G["DB_HairPonny_E_02"] - G["DB_HairPonny_E_01"]
    axis /= np.linalg.norm(axis)
    ref = np.cross(axis, [0.0, 1.0, 0.0])
    ref /= np.linalg.norm(ref)
    ref2 = np.cross(axis, ref)
    strands = []
    for st in starts:
        bones = chain(st)
        d = G[bones[-1]] - G["DB_HairPonny_E_02"]
        d = d - axis * (d @ axis)
        ang = math.degrees(math.atan2(d @ ref2, d @ ref))
        strands.append({"id": st.split("_")[2], "bones": bones, "author_springs": author(bones), "angle_deg": round(ang, 1)})
    strands.sort(key=lambda x: x["angle_deg"])
    # the strands fan out over about 110 degrees at the back of the head: an open row of links
    links = [[strands[k]["id"], strands[k + 1]["id"]] for k in range(len(strands) - 1)]
    groups.append({"name": "ponytail", "kind": "lines", "stem": stem, "stem_parent": par[stem[0]],
                   "author_springs_stem": author(stem), "strands": strands,
                   "links": {"pairs": links, "kind": "range (weak), between neighbouring strands by their angle around the stem at rest"},
                   "colliders": {"driver": [], "contact": col_users("DB_HairPonny_") + NEW},
                   "author_colliders": col_users("DB_HairPonny_"), "milestone": "M3"})
    # hair
    hair_lines = []
    static = []
    for first in sorted(kids["CH_HairRoot"]):
        if not first.startswith("DB_Hair_"):
            continue
        bones = chain(first)
        branch = kids.get(bones[-1], [])
        if not author(bones) and not branch:
            static.extend(bones)
            continue
        e = {"id": first.replace("DB_Hair_", "").replace("_01", ""), "bones": bones, "author_springs": author(bones)}
        if branch:
            e["branches"] = [{"bones": chain(b), "author_springs": author(chain(b))} for b in branch]
        hair_lines.append(e)
    groups.append({"name": "hair_front_side", "kind": "lines", "root_parent": "CH_HairRoot", "lines": hair_lines,
                   "static": static, "colliders": {"driver": [], "contact": ["COL_Head", "COL_Chest", "hand_L", "hand_R"]},
                   "author_colliders": col_users("DB_Hair_"), "milestone": "M3"})
    for prefix, name, contact in (("DB_Hontai", "headgear_tail", ["COL_Head"]),
                                  ("DB_Bust", "bust", ["COL_UpperArmL", "COL_UpperArmR"])):
        lines = []
        for s in ("L", "R"):
            bones = chain(f"{prefix}_01_{s}")
            lines.append({"id": s, "bones": bones, "root_parent": par[bones[0]], "author_springs": author(bones)})
        groups.append({"name": name, "kind": "lines", "lines": lines, "colliders": {"driver": [], "contact": contact},
                       "author_colliders": col_users(f"{prefix}_"), "milestone": "M3"})
    legs = []
    for s in ("L", "R"):
        for letter in "ABCD":
            bones = chain(f"DB_Leg_{letter}_01_{s}")
            legs.append({"id": f"{letter}_{s}", "bones": bones, "root_parent": par[bones[0]], "author_springs": author(bones)})
    groups.append({"name": "shin_ornaments", "kind": "lines", "lines": legs, "colliders": {"driver": [], "contact": ["floor"]},
                   "author_colliders": col_users("DB_Leg_"), "milestone": "M3"})
    covered = set()
    for g in groups:
        for key in ("columns", "lines", "strands"):
            for c in g.get(key, []):
                covered.update(c["bones"])
                for br in c.get("branches", []):
                    covered.update(br["bones"])
        covered.update(g.get("bones", []))
        covered.update(g.get("stem", []))
        covered.update(g.get("static", []))
    missing = sorted(n for n in springs if n not in covered)
    colliders = [{k: c[k] for k in ("name", "kind", "bone", "radius", "height", "width") if k in c} | {"source": "author (prefab)"}
                 for c in sb["colliders"]]
    colliders += [{"name": "hand_L", "kind": "sphere", "bone": "CH_Hand_L", "radius": None, "source": "proposed (no author collider)"},
                  {"name": "hand_R", "kind": "sphere", "bone": "CH_Hand_R", "radius": None, "source": "proposed (no author collider)"},
                  {"name": "floor", "kind": "plane", "bone": None, "height": 0.0, "source": "proposed (SpringManager.collideWithGround)"}]
    out = {
        "figure": "UnityChanKAGURA 1.0.4 (Unity-Chan License 3.0); (c) Unity Technologies Japan/UCL",
        "status": "draft (M0): bone lists and collider roles for M2/M3; nothing loads this file yet",
        "design": "docs/DESIGN.md chapter 3, 'author's bones'; roles from chapter 2",
        "kinds": {"surface": "lattice of columns x rows (ring closed or open), particles at the author's bone heads",
                  "band": "one column solved as a line with a width (radius = half the width)",
                  "lines": "independent chains (hair, ornaments), with optional links"},
        "springs_in_author_set": len(springs), "springs_not_in_a_group": missing,
        "colliders": colliders, "groups": groups}
    with open(a.out, "w", encoding="utf-8") as f:
        json.dump(out, f, indent=1)
    print(f"[groups] {len(groups)} groups, author springs covered {len(springs) - len(missing)}/{len(springs)}, missing {missing}")
    print("[groups] ponytail strands by angle:", [(s["id"], s["angle_deg"]) for s in strands])
    print("[groups] skirt hem spacing (m):", [h["spacing_m"] for h in hem], "margins (mm):", [round(h["margin_m"] * 1000, 1) for h in hem])


if __name__ == "__main__":
    main()
