# SPDX-License-Identifier: Apache-2.0
"""The geometry words of a scene's `lidar` command, as the engine writes them
(crates/sim-core/src/scene/geometry_files.rs, docs/surface.md): `mesh=PATH`,
`surface=PATH`, `soft=PATH` and `dock=X,Y,YAW,PATH` after everything else, each PATH resolved against the scene
file's directory and percent-encoded (every byte outside A-Z a-z 0-9 - . _ ~ /
: @ + , written %XX), so that a path with spaces stays one word.

Tools that compose the `lidar` command themselves append `words(path, scene)`
to carry a scene's mesh, relief, soft bodies and dock as the engine's own scene reader does. A
scene without them gives an empty string: the command is what it always was.
"""

import math
import os
from pathlib import Path

KEPT = frozenset(b"ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789-._~/:@+,")
KEYS = ("mesh", "surface", "soft")


def encode(path):
    """One path as a word of the command."""
    text = str(path)
    if not text:
        raise ValueError("empty scene geometry path")
    return "".join(chr(b) if b in KEPT else f"%{b:02X}" for b in text.encode("utf-8"))


def words(scene_path, scene):
    """` mesh=… surface=… soft=…` for the scene file at `scene_path` whose members
    are `scene`, relative paths taken from that file's directory."""
    base = Path(os.path.abspath(scene_path)).parent
    out = ""
    for key in KEYS:
        value = scene.get(key)
        if value is None:
            continue
        if not isinstance(value, str) or not value:
            raise ValueError(f"scene {key} is not a path")
        path = Path(value)
        out += f" {key}={encode(path if path.is_absolute() else base / path)}"
    if "dockFile" in scene:
        value = scene["dockFile"]
        at = scene.get("dock")
        if not isinstance(value, str) or not value:
            raise ValueError("scene dockFile is not a path")
        if not isinstance(at, list) or len(at) != 3 or not all(
                type(v) in (float, int) and math.isfinite(v) for v in at):
            raise ValueError("dockFile requires a dock pose")
        out += f" dock={','.join(map(str, at))},{encode(base / value)}"
    return out


if __name__ == "__main__":
    assert encode("/a b/scène.mesh") == "/a%20b/sc%C3%A8ne.mesh"
    assert encode("rel/a%b=c.xml") == "rel/a%25b%3Dc.xml"
    assert words("/data/x.json", {}) == ""
    assert words("/data/s/x.json", {"mesh": "../m/r.mesh", "surface": "/abs/s.xml"}) == (
        " mesh=/data/s/../m/r.mesh surface=/abs/s.xml")
    assert words("/data/s/x.json", {"soft": "a b.xml"}) == " soft=/data/s/a%20b.xml"
    assert words("/data/x.json", {"dock": [2, 1, 0]}) == ""
    assert words("/data/x.json", {"dock": [2, 1, 0], "dockFile": "s 5.sdf"}) == (
        " dock=2,1,0,/data/s%205.sdf")
    print("SCENE_GEOMETRY_OK")
