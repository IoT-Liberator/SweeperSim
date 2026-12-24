#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""The true map of a 3D scene at the laser scanner's height.

A scene with a `mesh` has furniture, door leaves and stair legs that the
scanner sees and the scene's 2D `grid` (walls only) does not contain. This
module slices the mesh at the height the scanner works at, relative to the
floor under each place, and gives a grid of the scene's own size in which a
cell is '#' when something is there at that height, '.' when not.

Scanner height: the engine places the scanner at the model-frame pose of the
sensor named "lds" (crates/engine/src/physics/readings.rs, Fit::new, `place`: the
sensor's link pose plus the sensor pose, minus the axle, whose model-frame z
is 0 = floor), carries it with the body (`Body::scanner_z`, the axle's height
plus that z) and casts the ray from `scanner_z + ground_z`
(crates/engine/src/sensors/lidar.rs, ray_3d), ground_z being the mesh's floor under
the robot. `scanner_z()` reads the same number from the same file, the
robot model robots/s50/robot.sdf.

Method (standard library only):
 1. Floor height per cell: the highest floor-layer surface at the cell's
    centre (what MeshScene::floor_height casts for). Cells with no floor
    triangle at the centre (under walls, voids) take the value of the nearest
    cell that has one (breadth-first).
 2. A cell is occupied when a triangle of the obstacle layer, the trim layer,
    or a steep (|normal z| < 0.7, i.e. a riser) triangle of the floor layer
    meets the box  cell square x [floor + z - BAND, floor + z + BAND], with
    z the scanner's height. The test is exact: the triangle is clipped to the
    z-slab and the polygon is tested against the square.
 BAND = 0.03 m half width. The beam itself is a line, but the body leans a
 little (the model's suspension, thresholds, ramps: a degree or two moves the
 beam 2 to 3 cm at the 1 m a wall is typically seen from, more farther away),
 the floor height is read at the cell centre while the floor slopes under
 the cell, and the cell is 5 cm wide; 3 cm each way covers those without
 calling low furniture feet (below about 6 cm) or table tops (the ones
 above about 12 cm) scanner-visible.
"""
import hashlib
import json
import math
import os
import xml.etree.ElementTree as ET
from pathlib import Path

BAND = 0.03          # half width of the band around floor + scanner height, m
STEEP = 0.7          # |normal z| below this: a floor-layer triangle is a riser
ROBOT_MODEL = Path(__file__).resolve().parents[2] / 'robots' / 's50' / 'robot.sdf'


def _rotation(roll, pitch, yaw):
    cr, sr, cp, sp, cy, sy = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch), math.cos(yaw), math.sin(yaw)
    return [[cy*cp, cy*sp*sr-sy*cr, cy*sp*cr+sy*sr], [sy*cp, sy*sp*sr+cy*cr, sy*sp*cr-cy*sr], [-sp, cp*sr, cp*cr]]


def _pose(element):
    p = element.find('pose') if element is not None else None
    return [float(v) for v in p.text.split()[:6]] if p is not None and p.text and p.text.strip() else [0.0]*6


def scanner_z(model=ROBOT_MODEL, sensor='lds'):
    """Height of the scanner above the floor in the robot model, m.

    As physics/readings.rs `place` does it: link pose + link rotation applied to the
    sensor's own pose, minus the axle (model-frame z 0).
    """
    root = ET.parse(model).getroot()
    for link in root.iter('link'):
        for s in link.findall('sensor'):
            if s.get('name') == sensor:
                lp, sp = _pose(link), _pose(s)
                r = _rotation(*lp[3:6])
                return lp[2] + sum(r[2][k]*sp[k] for k in range(3))
    raise ValueError(f'{model}: no sensor named {sensor}')


def read_mesh(path):
    """(header dict, floor, obstacles, trim); triangles are 9-tuples of floats."""
    text = Path(path).read_text().split('\n')
    head = text[0].split()
    if len(head) != 5 or head[0] != 'mesh1':
        raise ValueError(f'{path}: not a mesh1 file')
    header = {'width': int(head[1]), 'height': int(head[2]), 'cell': float(head[3]), 'grid': head[4]}
    pos, layers = 1, []
    for _ in range(3):
        n = int(text[pos]); pos += 1
        layers.append([tuple(map(float, text[pos+i].split())) for i in range(n)])
        pos += n
    return header, layers[0], layers[1], layers[2]


def _normal_z(t):
    nx = (t[4]-t[1])*(t[8]-t[2]) - (t[5]-t[2])*(t[7]-t[1])
    ny = (t[5]-t[2])*(t[6]-t[0]) - (t[3]-t[0])*(t[8]-t[2])
    nz = (t[3]-t[0])*(t[7]-t[1]) - (t[4]-t[1])*(t[6]-t[0])
    n = math.sqrt(nx*nx + ny*ny + nz*nz)
    return abs(nz)/n if n > 0 else 0.0


def floor_heights(floor, width, height, cell):
    """Per-cell floor height (list, index j*width+i) and fill statistics."""
    z = [None]*(width*height)
    for t in floor:
        x0, y0, x1, y1, x2, y2 = t[0], t[1], t[3], t[4], t[6], t[7]
        den = (y1-y2)*(x0-x2) + (x2-x1)*(y0-y2)
        if abs(den) < 1e-12: continue            # vertical in plan
        i0, i1 = max(0, int(min(x0, x1, x2)/cell)-1), min(width-1, int(max(x0, x1, x2)/cell)+1)
        j0, j1 = max(0, int(min(y0, y1, y2)/cell)-1), min(height-1, int(max(y0, y1, y2)/cell)+1)
        for j in range(j0, j1+1):
            py = (j+.5)*cell
            for i in range(i0, i1+1):
                px = (i+.5)*cell
                a = ((y1-y2)*(px-x2) + (x2-x1)*(py-y2))/den
                b = ((y2-y0)*(px-x2) + (x0-x2)*(py-y2))/den
                c = 1-a-b
                if a < -1e-9 or b < -1e-9 or c < -1e-9: continue
                h = a*t[2] + b*t[5] + c*t[8]
                k = j*width+i
                if z[k] is None or h > z[k]: z[k] = h
    known = sum(v is not None for v in z)
    if not known: raise ValueError('the mesh floor covers no cell centre')
    frontier = [k for k, v in enumerate(z) if v is not None]
    far = {'filled': 0, 'max_distance_cells': 0}
    dist = 0
    while frontier:
        dist += 1; nxt = {}
        for k in frontier:
            j, i = divmod(k, width)
            for dj, di in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                jj, ii = j+dj, i+di
                if 0 <= jj < height and 0 <= ii < width:
                    kk = jj*width+ii
                    if z[kk] is None: nxt.setdefault(kk, []).append(z[k])
        for kk, vs in nxt.items(): z[kk] = max(vs)
        far['filled'] += len(nxt)
        if nxt: far['max_distance_cells'] = dist
        frontier = list(nxt)
    far['floor_cells'] = known
    return z, far


def _clip(poly, lo, hi):
    for axis_sign, bound in ((1, lo), (-1, -hi)):
        out = []
        for k, p in enumerate(poly):
            q = poly[(k+1) % len(poly)]
            dp, dq = axis_sign*p[2]-bound, axis_sign*q[2]-bound
            if dp >= 0: out.append(p)
            if (dp > 0 and dq < 0) or (dp < 0 and dq > 0):
                f = dp/(dp-dq)
                out.append((p[0]+f*(q[0]-p[0]), p[1]+f*(q[1]-p[1]), p[2]+f*(q[2]-p[2])))
        poly = out
        if not poly: return poly
    return poly


def _meets_square(poly, x0, y0, x1, y1):
    xs, ys = [p[0] for p in poly], [p[1] for p in poly]
    if max(xs) < x0 or min(xs) > x1 or max(ys) < y0 or min(ys) > y1: return False
    corners = ((x0, y0), (x1, y0), (x1, y1), (x0, y1))
    for k, p in enumerate(poly):
        q = poly[(k+1) % len(poly)]
        nx, ny = q[1]-p[1], p[0]-q[0]
        if nx == 0 and ny == 0: continue
        pr = [nx*a+ny*b for a, b, _ in poly]
        sq = [nx*a+ny*b for a, b in corners]
        if max(pr) < min(sq) or min(pr) > max(sq): return False
    return True


def slice_mesh(floor, obstacles, trim, width, height, cell, z_scan, band=BAND):
    """Occupancy at scanner height: (list of bool, floor-height list, fill info)."""
    fz, fill = floor_heights(floor, width, height, cell)
    lo_all, hi_all = min(fz)+z_scan-band, max(fz)+z_scan+band
    occ = [False]*(width*height)
    solids = list(obstacles) + list(trim) + [t for t in floor if _normal_z(t) < STEEP]
    for t in solids:
        zs = (t[2], t[5], t[8])
        zmin, zmax = min(zs), max(zs)
        if zmax < lo_all or zmin > hi_all: continue
        xs, ys = (t[0], t[3], t[6]), (t[1], t[4], t[7])
        i0, i1 = max(0, math.floor(min(xs)/cell)), min(width-1, math.floor(max(xs)/cell))
        j0, j1 = max(0, math.floor(min(ys)/cell)), min(height-1, math.floor(max(ys)/cell))
        tri = [(t[0], t[1], t[2]), (t[3], t[4], t[5]), (t[6], t[7], t[8])]
        for j in range(j0, j1+1):
            for i in range(i0, i1+1):
                k = j*width+i
                if occ[k]: continue
                lo, hi = fz[k]+z_scan-band, fz[k]+z_scan+band
                if zmax < lo or zmin > hi: continue
                poly = _clip(tri, lo, hi)
                if poly and _meets_square(poly, i*cell, j*cell, (i+1)*cell, (j+1)*cell):
                    occ[k] = True
    return occ, fz, fill


def counts(scene_grid, occ):
    """How the slice and the scene's own wall cells differ."""
    walls = [c == '#' for c in scene_grid]
    return {'scene_wall_cells': sum(walls), 'slice_cells': sum(occ),
            'wall_without_geometry': sum(w and not o for w, o in zip(walls, occ)),
            'geometry_without_wall': sum(o and not w for w, o in zip(walls, occ))}


def write_png(path, rows):
    """rows: list of rows (top first) of (r, g, b); a plain RGB PNG."""
    import struct, zlib
    h, w = len(rows), len(rows[0])
    raw = b''.join(b'\0' + bytes(v for px in row for v in px) for row in rows)
    def chunk(tag, data):
        return struct.pack('>I', len(data)) + tag + data + struct.pack('>I', zlib.crc32(tag+data) & 0xffffffff)
    Path(path).write_bytes(b'\x89PNG\r\n\x1a\n' + chunk(b'IHDR', struct.pack('>IIBBBBB', w, h, 8, 2, 0, 0, 0))
                           + chunk(b'IDAT', zlib.compress(raw, 6)) + chunk(b'IEND', b''))


def write_comparison_png(path, scene_grid, occ, width, height, scale=3):
    """white: both; red: slice only (furniture etc.); blue: scene grid wall only; grey: unknown."""
    rows = []
    for j in range(height-1, -1, -1):
        row = []
        for i in range(width):
            c, o = scene_grid[j*width+i], occ[j*width+i]
            px = (255, 255, 255) if c == '#' and o else (230, 40, 40) if o else (40, 90, 230) if c == '#' else (90, 90, 90) if c == '?' else (0, 0, 0)
            row.extend([px]*scale)
        rows.extend([row]*scale)
    write_png(path, rows)


def scene_truth(sc, scene_path, cache_dir=None, model=ROBOT_MODEL, band=BAND):
    """The truth grid of a scene: the slice when it names a mesh, else its own grid.

    Returns {'kind', 'grid' (string, '#' occupied), 'info' (what to print)}.
    cache_dir (or $SWEEPERSIM_TRUTH_CACHE) keeps a slice between runs, keyed by the
    mesh bytes, the robot model's scanner height and the band.
    """
    if not sc.get('mesh'):
        return {'kind': 'scene grid', 'grid': sc['grid'], 'info': {'truth': 'scene grid (no mesh)'}}
    mesh_path = (Path(scene_path).resolve().parent / sc['mesh']).resolve()
    z_scan = scanner_z(model)
    cache_dir = cache_dir or os.environ.get('SWEEPERSIM_TRUTH_CACHE')
    key = hashlib.sha256(mesh_path.read_bytes() + repr((z_scan, band, STEEP, sc['width'], sc['height'], sc['cell'])).encode()).hexdigest()[:24]
    cache = Path(cache_dir)/f'truth-slice-{key}.json' if cache_dir else None
    if cache and cache.exists():
        return json.loads(cache.read_text())
    header, floor, obstacles, trim = read_mesh(mesh_path)
    if (header['width'], header['height'], header['cell'], header['grid']) != (sc['width'], sc['height'], sc['cell'], sc['grid']):
        raise ValueError(f'{mesh_path}: mesh is for a {header["width"]}x{header["height"]} grid of {header["cell"]} m')
    occ, fz, fill = slice_mesh(floor, obstacles, trim, sc['width'], sc['height'], sc['cell'], z_scan, band)
    info = {'truth': 'mesh slice at scanner height', 'mesh': str(mesh_path.name), 'scanner_z_m': z_scan,
            'band_half_width_m': band, 'floor_z_range_m': [min(fz), max(fz)], 'floor_fill': fill}
    info.update(counts(sc['grid'], occ))
    result = {'kind': 'mesh slice', 'grid': ''.join('#' if o else '.' for o in occ), 'info': info}
    if cache:
        cache.parent.mkdir(parents=True, exist_ok=True); cache.write_text(json.dumps(result))
    return result


def main():
    import argparse
    ap = argparse.ArgumentParser(description='Slice a scene mesh at scanner height; print counts, write a PNG.')
    ap.add_argument('scene'); ap.add_argument('--png', help='comparison image: white both, red slice only, blue grid only')
    ap.add_argument('--band', type=float, default=BAND); ap.add_argument('--cache-dir'); ap.add_argument('--model', default=str(ROBOT_MODEL))
    a = ap.parse_args()
    sc = json.load(open(a.scene))
    r = scene_truth(sc, a.scene, a.cache_dir, a.model, a.band)
    print(json.dumps(r['info'], indent=2))
    if a.png and r['kind'] == 'mesh slice':
        write_comparison_png(a.png, sc['grid'], [c == '#' for c in r['grid']], sc['width'], sc['height'])


if __name__ == '__main__':
    main()
