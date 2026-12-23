# SPDX-License-Identifier: Apache-2.0
"""Tests for truth_slice: a synthetic room, no real scene data."""
import json
import tempfile
import unittest
from pathlib import Path

import truth_slice as T

CELL, W, H = 0.05, 60, 60


def box(x0, y0, z0, x1, y1, z1):
    v = {(i, j, k): (x, y, z) for (i, x) in enumerate((x0, x1)) for (j, y) in enumerate((y0, y1)) for (k, z) in enumerate((z0, z1))}
    quads = [(v[0,0,0], v[1,0,0], v[1,1,0], v[0,1,0]), (v[0,0,1], v[1,0,1], v[1,1,1], v[0,1,1]),
             (v[0,0,0], v[1,0,0], v[1,0,1], v[0,0,1]), (v[0,1,0], v[1,1,0], v[1,1,1], v[0,1,1]),
             (v[0,0,0], v[0,1,0], v[0,1,1], v[0,0,1]), (v[1,0,0], v[1,1,0], v[1,1,1], v[1,0,1])]
    return [a + b + c for a, b, c, d in quads for (a, b, c) in ((a, b, c), (a, c, d))]


def write_scene(d, floor, obstacles, trim=()):
    grid = '.' * (W * H)
    cells = list(grid)
    for j in range(H):
        for i in range(W):
            if i in (0, W-1) or j in (0, H-1): cells[j*W+i] = '#'
    grid = ''.join(cells)
    lines = [f'mesh1 {W} {H} {CELL} {grid}']
    for layer in (floor, obstacles, trim):
        lines.append(str(len(layer)))
        lines.extend(' '.join(repr(float(v)) for v in t) for t in layer)
    (d/'room.mesh').write_text('\n'.join(lines) + '\n')
    scene = {'width': W, 'height': H, 'cell': CELL, 'grid': grid, 'mesh': 'room.mesh'}
    (d/'room.json').write_text(json.dumps(scene))
    return scene, d/'room.json'


def floor_quad(x0, y0, x1, y1, z):
    return [(x0, y0, z, x1, y0, z, x1, y1, z), (x0, y0, z, x1, y1, z, x0, y1, z)]


class SliceTest(unittest.TestCase):
    def test_robot_model_height(self):
        self.assertAlmostEqual(T.scanner_z(), 0.088, places=6)

    def test_leg_wall_threshold_and_floor_relative(self):
        with tempfile.TemporaryDirectory() as tmp:
            d = Path(tmp)
            # two floors: left half at 0, right half raised 0.10 m (x >= 1.5 m)
            floor = floor_quad(0, 0, 1.5, 3, 0.0) + floor_quad(1.5, 0, 3, 3, 0.10)
            walls = box(0, 0, 0, 3, .05, 1.0) + box(0, 2.95, 0, 3, 3, 1.0) + box(0, 0, 0, .05, 3, 1.0) + box(2.95, 0, .10, 3, 3, 1.1)
            leg = box(0.50, 0.50, 0.0, 0.60, 0.60, 0.70)          # cell (10..11, 10..11)
            top = box(0.40, 1.40, 0.70, 0.80, 1.80, 0.75)         # table top only, above the beam, cells (8..15, 28..35)
            threshold = box(0.30, 2.00, 0.0, 0.40, 2.50, 0.02)    # 2 cm high, below the beam
            step = box(2.00, 1.00, 0.10, 2.10, 1.10, 0.12)        # 2 cm high on the raised floor: below the beam there too
            tall_low = box(0.90, 1.00, 0.0, 1.00, 1.10, 0.10)     # 10 cm box on the low floor: crosses the beam height
            same_top = box(2.30, 1.00, 0.10, 2.40, 1.10, 0.20)    # 10 cm box on the raised floor, its top at world 0.20 > 0.10+0.088
            scene, path = write_scene(d, floor, walls + leg + top + threshold + step + tall_low + same_top)
            truth = T.scene_truth(scene, path)
            self.assertEqual(truth['kind'], 'mesh slice')
            g = truth['grid']
            at = lambda x, y: g[int(y/CELL)*W + int(x/CELL)] == '#'
            self.assertTrue(at(0.55, 0.55), 'table leg')
            self.assertTrue(at(1.5, 0.02), 'wall')
            self.assertFalse(at(0.6, 1.6), 'table top above the beam, no leg there')
            self.assertFalse(at(0.35, 2.25), 'threshold')
            self.assertFalse(at(2.05, 1.05), 'step on the raised floor')
            self.assertTrue(at(0.95, 1.05), 'low floor box reaching the beam height')
            self.assertTrue(at(2.35, 1.05), 'box on the raised floor reaching the beam height above that floor')
            info = truth['info']
            self.assertEqual(info['scanner_z_m'], T.scanner_z())
            self.assertIn('wall_without_geometry', info)
            self.assertIn('geometry_without_wall', info)

    def test_floor_relative_not_world(self):
        # A 0.09 m box on the raised floor (0.10) reaches world 0.19: its top is
        # 0.09 above its floor, inside the band 0.088 +- 0.03; a same-world-height
        # object on the low floor (top at 0.19, 0.19 above it) would be above it.
        with tempfile.TemporaryDirectory() as tmp:
            d = Path(tmp)
            floor = floor_quad(0, 0, 1.5, 3, 0.0) + floor_quad(1.5, 0, 3, 3, 0.10)
            scene, path = write_scene(d, floor, box(2.0, 1.0, 0.10, 2.1, 1.1, 0.19) + box(0.5, 1.0, 0.12, 0.6, 1.1, 0.19))
            g = T.scene_truth(scene, path)['grid']
            at = lambda x, y: g[int(y/CELL)*W + int(x/CELL)] == '#'
            self.assertTrue(at(2.05, 1.05))
            self.assertFalse(at(0.55, 1.05))      # floats 0.12..0.19 above a floor at 0; the beam passes below it

    def test_scene_without_mesh_keeps_its_grid(self):
        sc = {'width': 2, 'height': 1, 'cell': .05, 'grid': '#.'}
        t = T.scene_truth(sc, '/nonexistent/scene.json')
        self.assertEqual((t['kind'], t['grid']), ('scene grid', '#.'))

    def test_mesh_for_another_grid_is_refused(self):
        with tempfile.TemporaryDirectory() as tmp:
            d = Path(tmp)
            scene, path = write_scene(d, floor_quad(0, 0, 3, 3, 0), box(1, 1, 0, 1.1, 1.1, .5))
            scene['grid'] = scene['grid'].replace('.', '?', 1)
            with self.assertRaises(ValueError): T.scene_truth(scene, path)


if __name__ == '__main__':
    unittest.main()
