"""Fetch UnityChanKAGURA (the figure for judging the sway, docs/DESIGN.md chapter 1) from its official
GitHub release and unpack the parts the bench uses.

    python scripts/kagura/fetch.py [--dest <dir>] [--zip <already downloaded zip>] [--force]

The data is never put in the repository (the Unity-Chan License: no redistribution here). It goes to
``<repo>/out/kagura/data`` (``out/`` is ignored by git and by Godot's editor), or to ``--dest`` /
the environment variable ``AF_KAGURA_DIR``. The other scripts of scripts/kagura and bench/kagura look
in the same place.

Layout of the destination:

    dl/UnityChanKAGURA_URP-release-1.0.4.zip   the release (checked by size and SHA-256)
    src/Models, src/Prefabs, src/Animation, src/License, src/Scenes/UnityChanKAGURA.unity
                                               from Assets/UnityChanKAGURA of the release (the scene for
                                               the overrides it puts on the prefab: read_prefab.py)
    springbone/                                UnityChanSpringBone 1.1 (MIT) shipped in the release:
                                               the source of the baseline port (bench/kagura/spring_bone.gd)
    FETCHED.json                               where and when it came from

``--zip`` uses a zip already on disk (same SHA-256 required) instead of downloading 712 MB again.

Terms (Unity-Chan License 3.0, revised 2024-05-20; the latest version prevails): use outside Unity is
allowed; pictures and videos carry "(c) Unity Technologies Japan/UCL"; not for adult content, and not
for training or as input of AI image generation.
"""

import argparse
import datetime
import hashlib
import json
import os
import shutil
import sys
import urllib.request
import zipfile

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, "..", ".."))
URL = "https://github.com/unity3d-jp/UnityChanKAGURA/releases/download/1.0.4/UnityChanKAGURA_URP-release-1.0.4.zip"
ZIP_NAME = URL.rsplit("/", 1)[1]
SIZE = 712140258
SHA256 = "12446665dddd4cd613cf4e3f7bf11cc1df422a58effe766c84e96c5ec6059fd3"
TOP = "UnityChanKAGURA_URP-release-1.0.4/"
PARTS = {  # zip prefix -> destination folder (relative to --dest)
    TOP + "Assets/UnityChanKAGURA/Models/": "src/Models/",
    TOP + "Assets/UnityChanKAGURA/Prefabs/": "src/Prefabs/",
    TOP + "Assets/UnityChanKAGURA/Animation/": "src/Animation/",
    TOP + "Assets/UnityChanKAGURA/License/": "src/License/",
    TOP + "Assets/UnityChanKAGURA/Scenes/UnityChanKAGURA.unity": "src/Scenes/UnityChanKAGURA.unity",
    TOP + "Packages/UnityChanSpringBone-release-1.1/Runtime/": "springbone/Runtime/",
    TOP + "Packages/UnityChanSpringBone-release-1.1/LICENSE": "springbone/LICENSE",
    TOP + "Packages/UnityChanSpringBone-release-1.1/README.md": "springbone/README.md",
}


def default_dest():
    return os.environ.get("AF_KAGURA_DIR") or os.path.join(REPO, "out", "kagura", "data")


def sha256_of(path):
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for block in iter(lambda: f.read(1 << 22), b""):
            h.update(block)
    return h.hexdigest()


def check_zip(path):
    if not os.path.isfile(path):
        return False
    if os.path.getsize(path) != SIZE:
        print(f"[fetch] {path}: size {os.path.getsize(path)}, expected {SIZE}")
        return False
    got = sha256_of(path)
    if got != SHA256:
        print(f"[fetch] {path}: SHA-256 {got}, expected {SHA256}")
        return False
    return True


def download(path):
    tmp = path + ".part"
    os.makedirs(os.path.dirname(path), exist_ok=True)
    req = urllib.request.Request(URL, headers={"User-Agent": "afterflow-bench-fetch"})
    with urllib.request.urlopen(req) as r, open(tmp, "wb") as f:
        total = int(r.headers.get("Content-Length") or 0)
        done = 0
        last = -1
        while True:
            block = r.read(1 << 20)
            if not block:
                break
            f.write(block)
            done += len(block)
            pct = int(done * 100 / total) if total else -1
            if pct != last and pct % 10 == 0:
                print(f"[fetch] {done // 1000000} / {total // 1000000} MB", flush=True)
                last = pct
    os.replace(tmp, path)


def extract(zpath, dest):
    n = 0
    with zipfile.ZipFile(zpath) as z:
        for info in z.infolist():
            name = info.filename
            if name.endswith("/") or name.endswith(".meta"):
                continue
            for prefix, to in PARTS.items():
                if name == prefix or (prefix.endswith("/") and name.startswith(prefix)):
                    rel = to + name[len(prefix):] if prefix.endswith("/") else to
                    out = os.path.normpath(os.path.join(dest, rel))
                    if not out.startswith(os.path.normpath(dest) + os.sep):
                        raise SystemExit(f"[fetch] refusing a path outside the destination: {name}")
                    os.makedirs(os.path.dirname(out), exist_ok=True)
                    with z.open(info) as src, open(out, "wb") as dst:
                        shutil.copyfileobj(src, dst)
                    n += 1
                    break
    return n


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--dest", default=default_dest())
    p.add_argument("--zip", help="a copy of the release zip already on disk")
    p.add_argument("--force", action="store_true", help="unpack again even if FETCHED.json is there")
    a = p.parse_args()
    dest = os.path.abspath(a.dest)
    stamp = os.path.join(dest, "FETCHED.json")
    if os.path.isfile(stamp) and not a.force:
        print(f"[fetch] already there: {dest} (--force to unpack again)")
        return
    zpath = os.path.join(dest, "dl", ZIP_NAME)
    if a.zip:
        if not check_zip(a.zip):
            raise SystemExit("[fetch] --zip is not the expected release")
        zpath = os.path.abspath(a.zip)
        source = "local copy of " + URL
    else:
        if not check_zip(zpath):
            print(f"[fetch] downloading {URL}")
            download(zpath)
            if not check_zip(zpath):
                raise SystemExit("[fetch] the download does not match the expected release")
        source = URL
    for sub in ("src", "springbone"):
        shutil.rmtree(os.path.join(dest, sub), ignore_errors=True)
    n = extract(zpath, dest)
    for need in ("src/Models/FBX/UnityCHanKAGURA.fbx", "src/Prefabs/UnityChanKAGURA.prefab",
                 "src/Animation/UC01_001_UniteInTheSky -WA-.fbx", "src/Scenes/UnityChanKAGURA.unity",
                 "springbone/Runtime/SpringBone.cs"):
        if not os.path.isfile(os.path.join(dest, need)):
            raise SystemExit(f"[fetch] missing after unpacking: {need}")
    with open(stamp, "w", encoding="utf-8") as f:
        json.dump({"url": URL, "source": source, "sha256": SHA256, "files": n,
                   "date": datetime.date.today().isoformat(),
                   "license": "Unity-Chan License 3.0 (see src/License); (c) Unity Technologies Japan/UCL",
                   "springbone_license": "MIT, Copyright (c) 2018 Unity Technologies (springbone/LICENSE)"},
                  f, indent=1)
    print(f"[fetch] {n} files in {dest}")
    print("[fetch] terms: pictures and videos carry '(c) Unity Technologies Japan/UCL'; no adult use; "
          "no training or input of AI image generation; do not commit the data")


if __name__ == "__main__":
    sys.exit(main())
