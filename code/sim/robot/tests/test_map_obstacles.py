"""Verify the firmware obstacle data against the saved Webots collision geometry."""
import importlib.util
from pathlib import Path
import re
import unittest
import os
from unittest.mock import patch

WORLD = Path(__file__).resolve().parents[2] / 'world'
SPEC = importlib.util.spec_from_file_location('map_obstacles', WORLD / 'generate_map_obstacles.py')
MAP = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(MAP)


class MapObstacleTests(unittest.TestCase):
    def setUp(self):
        self.grid_patch = patch.object(MAP, "VIVE_UNITS_PER_CELL", 100)
        self.grid_patch.start()
        self.addCleanup(self.grid_patch.stop)
        cls = self
        cls.world = MAP.WORLD.read_text()
        cells, cls.shapes, cls.grid = MAP.make_map(cls.world)
        cls.cells = set(cells)

    def test_saved_header_matches_world_and_grid(self):
        self.grid_patch.stop()  # Validate the production grid, not fine-grid geometry fixtures.
        cells, shapes, grid = MAP.make_map(self.world)
        saved = MAP.OUTPUT.read_text()
        self.assertEqual(saved, MAP.render(self.world))
        points = [tuple(map(int, point)) for point in re.findall(r'\{(\d+), (\d+)\}', saved.split('MAP_OBSTACLE_POINTS[] = {', 1)[1])]
        self.assertEqual(len(points), len(set(points)))
        self.assertEqual(set(points), set(cells))
        self.assertEqual(grid, (1000, 8000, 200, 36))
        self.assertTrue(all(0 <= x < 36 and 0 <= y < 36 for x, y in points))
        import json
        dashboard = MAP.ROOT.parents[1] / 'src/desktop_controller/navigation-grid.js'
        browser = json.loads(dashboard.read_text().split(' = ', 1)[1].rstrip(';\n'))
        self.assertEqual(browser['unitsPerCell'], 200)
        self.assertEqual(browser['width'], 36)
        self.assertEqual({tuple(c) for c in browser['blockedCells']}, set(cells))
        # A connected coarse route still reaches the ramp/platform from the open floor.
        blocked = set(cells)
        start, goal = (5, 10), (17, 29)
        seen, pending = {start}, [start]
        while pending:
            x, y = pending.pop()
            for q in ((x-1,y),(x+1,y),(x,y-1),(x,y+1)):
                if 0 <= q[0] < 36 and 0 <= q[1] < 36 and q not in blocked and q not in seen:
                    seen.add(q)
                    pending.append(q)
        self.assertIn(goal, seen)

    def test_removed_colored_obstacles_are_clear_and_perimeter_is_blocked(self):
        # Independent conversion from the documented inch positions to grid cells.
        for x_inches, y_inches in ((14, 20), (38, 15), (106, 15), (130, 20)):
            cell = (int(x_inches * 70 / 144), int(y_inches * 70 / 60))
            self.assertNotIn(cell, self.cells)
        for index in range(71):
            for cell in ((index, 0), (index, 70), (0, index), (70, index)):
                self.assertIn(cell, self.cells)
        names = {shape[0] for shape in self.shapes}
        self.assertFalse(names & {'RED_BOX', 'BLUE_BOX', 'RED_CYLINDER', 'BLUE_CYLINDER'})

    def test_rails_and_goals_are_blocked_but_terrain_is_open(self):
        for inches in ((35, 40.75), (72, 40.75), (56.75, 38), (87.25, 38)):
            cell = (int(inches[0] * 70 / 144), int(inches[1] * 70 / 60))
            self.assertIn(cell, self.cells)
        for cell in ((35, 33), (15, 58), (35, 58), (55, 58)):
            self.assertNotIn(cell, self.cells)

    def test_padding_blocks_near_misses_without_erasing_clear_routes(self):
        raw = set(MAP.make_map(self.world, padding=0)[0])
        self.assertTrue(raw < self.cells)
        # Positions near the beacon and perimeter still need robot clearance.
        for cell in ((31, 19), (1, 20)):
            self.assertNotIn(cell, raw)
            self.assertIn(cell, self.cells)
        for cell in ((12, 12), (26, 20), (35, 33)):
            self.assertNotIn(cell, self.cells)
        self.assertAlmostEqual(MAP.OBSTACLE_PADDING_M, .107)

    def test_cell_center_clearance_does_not_add_half_cell_padding(self):
        # This waypoint is 112 mm from the west wall: fits the 107 mm
        # envelope, even though the tile's western edge is only 85 mm away.
        self.assertNotIn((2, 20), self.cells)
        self.assertIn((1, 20), self.cells)

    def test_padding_uses_physical_distance_and_rounded_corners(self):
        box = ('BOX', 'box', (0, 0, 1, 1))
        circle = ('CIRCLE', 'circle', (0, 0, 1))
        self.assertTrue(MAP.intersects((1.20, .4, 1.21, .5), box, .21))
        self.assertTrue(MAP.intersects((.4, 1.20, .5, 1.21), box, .21))
        self.assertFalse(MAP.intersects((1.15, 1.15, 1.16, 1.16), box, .21))
        self.assertTrue(MAP.intersects((1.20, 0, 1.21, .01), circle, .21))
        with self.assertRaises(ValueError):
            MAP.make_map(self.world, padding=-1)

    def test_dynamic_pieces_do_not_become_static_obstacles(self):
        names = {shape[0] for shape in self.shapes}
        self.assertFalse(names & MAP.TERRAIN)
        self.assertFalse(any(name.startswith('CUBE_') for name in names))
        self.assertIn('BEACON', names)
        self.assertIn((35, 19), self.cells)  # Beacon at (72,17) inches.
        # Moving loose pieces must not alter the compiled static map.
        changed = re.sub(r'(DEF CUBE_\w+ Solid \{\s+translation )[^\n]+',
                         r'\g<1>0 0 0.0254', self.world)
        self.assertNotEqual(changed, self.world)
        self.assertEqual(set(MAP.make_map(changed)[0]), self.cells)

    def test_reads_actual_world_geometry_and_rejects_unknown_solids(self):
        changed = self.world.replace('translation 0 -0.3302 0.0508',
                                     'translation 0 0.3 0.0508')
        cells, _, _ = MAP.make_map(changed)
        self.assertNotIn((35, 19), cells)  # Original beacon location clears.
        self.assertIn((35, 49), cells)  # New beacon location is blocked.
        with self.assertRaisesRegex(ValueError, 'unsupported collision geometry'):
            MAP.footprints('DEF UNKNOWN Solid { boundingObject USE G '
                           'children [ Shape { geometry DEF G Sphere { radius 1 } } ] }')

    def test_shape_projection_and_cell_intersection(self):
        shapes = MAP.footprints('''DEF ROTATED Solid {
            translation 1 2 0 rotation 0 0 1 1.5707963267948966
            children [ Shape { geometry DEF G Box { size 4 2 1 } } ]
            boundingObject USE G
        }''')
        for actual, expected in zip(shapes[0][2], (0, 0, 2, 4)):
            self.assertAlmostEqual(actual, expected)
        circle = ('CIRCLE', 'circle', (0, 0, 1))
        self.assertTrue(MAP.intersects((.9, -.1, 1.1, .1), circle))
        self.assertFalse(MAP.intersects((.9, .9, 1.1, 1.1), circle))

    def test_narrow_ramp_corridor_preserves_platform_and_original_obstacles(self):
        with patch.dict(os.environ, {'TEAM12_RAMP_CORRIDOR_WIDTH_M': '0',
                                     'TEAM12_RAMP_ENTRY_EXCLUSION_M': '0'}):
            original = set(MAP.make_map(self.world)[0])
        with patch.dict(os.environ, {'TEAM12_RAMP_CORRIDOR_WIDTH_M': '.02',
                                     'TEAM12_RAMP_CORRIDOR_CENTER_Y_M': '.51',
                                     'TEAM12_RAMP_CORRIDOR_ENTRY_X_M': '1.50',
                                     'TEAM12_RAMP_ENTRY_EXCLUSION_M': '0'}):
            narrowed = set(MAP.make_map(self.world)[0])
        self.assertTrue(original < narrowed)
        for x, y in narrowed - original:
            px = -1.8288 + min((x + .5) / 70, 1) * 3.6576
            py = -.762 + min((y + .5) / 70, 1) * 1.524
            self.assertGreaterEqual(abs(px), .4572)
            self.assertLessEqual(abs(px), 1.50)
            self.assertGreaterEqual(py, .2667)
        for x in (15, 55):
            self.assertNotIn((x, 58), narrowed)
            self.assertIn((x, 57), narrowed)
            self.assertIn((x, 59), narrowed)


if __name__ == '__main__':
    unittest.main()
