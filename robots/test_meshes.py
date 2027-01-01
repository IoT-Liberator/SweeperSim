# SPDX-License-Identifier: Apache-2.0
"""Portable checks of the shared rigs against their SDFs. Python standard library only."""
import argparse
import array
import json
import math
from pathlib import Path
import struct
import sys
import xml.etree.ElementTree as ET
import zlib

ROOT = Path(__file__).resolve().parents[1]
# The texture sizes of each robot's mesh and of its station's, where known.
SIZES = {
    "s50": ([(768, 768)], [(768, 192)]),
    "s6-pure": ([(936, 261), (1170, 378)], [(768, 192)]),
    "mjstg1": ([(720, 240)], [(720, 240)]),
    "k10-plus": ([(720, 240), (720, 240)], [(720, 240)]),
}
# Robot directory and sizes by id, from the registry.
MODELS = {
    int(fields[0]): (fields[1], *SIZES.get(fields[1], (None, None)))
    for fields in (line.split("\t") for line in (ROOT / "robots/registry.tsv").read_text().splitlines())
    if fields[0] and not fields[0].startswith("#")
}


def sdf_pivots(path):
    model = ET.parse(path).find("model")

    def point(xpath):
        return [float(v) * 1000 for v in model.findtext(xpath, "0 0 0").split()[:3]]

    pivots = {"Case": [0, 0, 0], "Dock": [0, 0, 0]}
    links = {"wheel_left": "Left", "wheel_right": "Right", "caster_fork": "Fork",
             "caster_wheel": "Roller", "hub_left": "ArmL", "hub_right": "ArmR",
             "front_bumper": "Bumper", "lds_cap": "Cap"}
    for link, bone in links.items():
        name = f"link[@name='{link}']"
        if model.find(name) is not None:
            pivots[bone] = point(name + "/pose")
    # A wheel's arm turns about its joint, which may lie off the link's origin.
    for link, bone in (("hub_left", "ArmL"), ("hub_right", "ArmR")):
        joint = point(f"joint[child='{link}']/pose")
        if bone in pivots:
            pivots[bone] = [a + b for a, b in zip(pivots[bone], joint)]
    scanner = "link/collision[@name='turret']/pose"
    if model.find(scanner) is not None:
        pivots["Scanner"] = pivots["Beam"] = point(scanner)
    tools = "{*}cleaning_mechanisms/{*}"
    pivots["Main"] = point(tools + "main_brush/{*}position")
    if model.find(tools + "side_brushes") is not None:
        pivots["SideA"] = point(tools + "side_brushes/{*}left_position")
        pivots["SideB"] = point(tools + "side_brushes/{*}right_position")
    else:
        pivots["SideA"] = point(tools + "side_brush/{*}position")
    return pivots


def check_png(path, size):
    data = path.read_bytes()
    assert data[:8] == b"\x89PNG\r\n\x1a\n"
    offset = 8
    stream = bytearray()
    chunks = []
    while offset < len(data):
        length, key = struct.unpack_from(">I4s", data, offset)
        body = data[offset + 8:offset + 8 + length]
        crc, = struct.unpack_from(">I", data, offset + 8 + length)
        assert zlib.crc32(key + body) == crc
        assert key in (b"IHDR", b"IDAT", b"sRGB", b"IEND"), (path, key)
        if key == b"IHDR":
            assert struct.unpack(">IIBBBBB", body) == (*size, 8, 6, 0, 0, 0)
        if key == b"IDAT":
            stream.extend(body)
        chunks.append(key)
        offset += length + 12
    assert chunks[0] == b"IHDR" and chunks[-1] == b"IEND" and b"sRGB" in chunks
    pixels = zlib.decompress(stream)
    assert len(pixels) == (1 + size[0] * 4) * size[1] and any(pixels)


def check_colour(value, size):
    assert isinstance(value, list) and len(value) == size and all(0 <= v <= 1 for v in value), value


def check_look(scene):
    """The optional keys: the look of a material or part, the plate and the backdrop."""
    for mat in scene["materials"]:
        for key in ("specular", "reflection", "softbox"):
            assert 0 <= mat.get(key, 0) <= 1, (key, mat[key])
        if "lamp" in mat:
            check_colour(mat["lamp"], 3)
    for part in scene["parts"]:
        assert part.get("bristles", True) is True and (not part.get("bristles") or part["bone"] == "Main")
        # A generic plate is part of the body, and says where it is.
        assert part.get("plate", True) is True and (not part.get("plate") or (part["bone"] == "Case" and "plate" in scene))
    if "plate" in scene:
        plate = scene["plate"]
        assert set(plate) == {"center", "size"}
        assert len(plate["center"]) == 3 and all(map(math.isfinite, plate["center"]))
        assert len(plate["size"]) == 2 and all(v > 0 for v in plate["size"])
    if "backdrop" in scene:
        assert len(scene["backdrop"]) == 3
        for colour in scene["backdrop"]:
            check_colour(colour, 3)


def check_mesh(folder, number, name, sizes):
    """One mesh directory. Returns its pivots and its vertex and triangle counts."""
    scene = json.loads((folder / "scene.json").read_bytes())
    always = {"version", "id", "vertexCount", "indexCount", "parts", "materials", "pivots"}
    assert always <= set(scene) <= always | {"plate", "backdrop"}
    assert scene["version"] == 1 and scene["id"] == number
    assert scene["pivots"].keys() == {p["bone"] for p in scene["parts"]}

    if sizes is None:
        textures = {p.name for p in folder.glob("diffuse-*.png")}
    else:
        textures = {f"diffuse-{i}.png": size for i, size in enumerate(sizes)}
    assert {p.name for p in folder.iterdir()} == set(textures) | {"mesh.bin", "scene.json"}
    for filename, size in ({} if sizes is None else textures).items():
        check_png(folder / filename, size)
    materials = scene["materials"]
    for mat in materials:
        always = {"color", "emission", "roughness", "metalness", "texture"}
        assert always <= set(mat) <= always | {"specular", "reflection", "softbox", "lamp"}
        assert len(mat["color"]) == 4 and len(mat["emission"]) == 3
        assert all(0 <= v <= 1 for v in mat["color"] + mat["emission"] + [mat["roughness"], mat["metalness"]])
        assert mat["texture"] is None or mat["texture"] in textures

    count, indices = scene["vertexCount"], scene["indexCount"]
    buf = (folder / "mesh.bin").read_bytes()
    assert len(buf) == count * 32 + indices * 4
    vertices = list(struct.iter_unpack("<8f", buf[:32 * count]))
    index = array.array("I", buf[32 * count:])
    if sys.byteorder == "big":
        index.byteswap()
    assert len(index) == indices and max(index) < count
    for v in vertices:
        assert all(map(math.isfinite, v))
        assert abs(v[3] ** 2 + v[4] ** 2 + v[5] ** 2 - 1) < 1e-5
    check_look(scene)
    cursor = 0
    used = set()
    seen = set()
    for part in scene["parts"]:
        always = {"bone", "material", "firstIndex", "indexCount"}
        conditions = {"with", "without"} & set(part)
        assert always <= set(part) <= always | {"bristles", "plate"} | conditions
        assert len(conditions) <= 1 and all(part[key] in ("bin", "cloth", "tank") for key in conditions)
        assert part["firstIndex"] == cursor and part["indexCount"] > 0 and part["indexCount"] % 3 == 0
        end = cursor + part["indexCount"]
        used.add(part["material"])
        texture = materials[part["material"]]["texture"]
        if texture:
            seen.add(texture)
            for column in (6, 7):
                coords = [vertices[j][column] for j in index[cursor:end]]
                # The S50 lid extends slightly beyond its printed area.
                assert -0.01 < min(coords) <= 0 and 1 <= max(coords) < 1.01
        for offset in range(cursor, end, 3):
            a, b, c = vertices[index[offset]], vertices[index[offset+1]], vertices[index[offset+2]]
            ux, uy, uz = b[0]-a[0], b[1]-a[1], b[2]-a[2]
            vx, vy, vz = c[0]-a[0], c[1]-a[1], c[2]-a[2]
            x, y, z = uy*vz-uz*vy, uz*vx-ux*vz, ux*vy-uy*vx
            assert x*x+y*y+z*z > 0
            assert x*(a[3]+b[3]+c[3]) + y*(a[4]+b[4]+c[4]) + z*(a[5]+b[5]+c[5]) >= 0, (name, offset)
        cursor = end
    assert cursor == indices and used == set(range(len(materials))) and seen == set(textures)
    return scene["pivots"], count, indices // 3, len(materials), len(seen)


def check_model(robot, number, name, robot_sizes, dock_sizes):
    expected = sdf_pivots(robot / "robot.sdf")
    pivots, totals = {}, [0, 0, 0, 0]
    for part, sizes in (("robot", robot_sizes), ("dock", dock_sizes)):
        found, *counts = check_mesh(robot / part, number, name, sizes)
        assert all((bone == "Dock") == (part == "dock") for bone in found), (name, part)
        pivots.update(found)
        totals = [a + b for a, b in zip(totals, counts)]
    assert pivots.keys() == expected.keys()
    for bone, center in expected.items():
        assert math.dist(center, pivots[bone]) < 0.001, (name, bone, center, pivots[bone])
    print(f"{number} {name} OK: {totals[0]} vertices, {totals[1]} triangles, {len(expected)} pivots, "
          f"{totals[2]} materials, {totals[3]} textures")


if __name__ == "__main__":
    if not __debug__:
        sys.exit("Run this checker without -O.")
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("robots", nargs="?", type=Path, default=ROOT / "robots")
    args = parser.parse_args()
    for number, (name, *sizes) in MODELS.items():
        check_model(args.robots / name, number, name, *sizes)
