"""Verify the firmware obstacle data against the saved Webots collision geometry."""
import importlib.util
from pathlib import Path
import re
import unittest

WORLD = Path(__file__).resolve().parents[2] / 'world'
SPEC = importlib.util.spec_from_file_location('map_obstacles', WORLD / 'generate_map_obstacles.py')
MAP = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(MAP)


class MapObstacleTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.world = MAP.WORLD.read_text()
        cells, cls.shapes, cls.grid = MAP.make_map(cls.world)
        cls.cells = set(cells)

    def test_saved_header_matches_world_and_grid(self):
        saved = MAP.OUTPUT.read_text()
        self.assertEqual(saved, MAP.render(self.world))
        points = [tuple(map(int, point)) for point in re.findall(r'\{(\d+), (\d+)\}', saved)]
        self.assertEqual(len(points), len(set(points)))
        self.assertEqual(set(points), self.cells)
        self.assertEqual(self.grid, (1000, 8000, 100, 71))
        self.assertTrue(all(0 <= x < 71 and 0 <= y < 71 for x, y in points))

    def test_fixed_obstacles_and_perimeter_are_blocked(self):
        # Independent conversion from the documented inch positions to grid cells.
        for x_inches, y_inches in ((14, 20), (38, 15), (106, 15), (130, 20)):
            cell = (int(x_inches * 70 / 144), int(y_inches * 70 / 60))
            self.assertIn(cell, self.cells)
        for index in range(71):
            for cell in ((index, 0), (index, 70), (0, index), (70, index)):
                self.assertIn(cell, self.cells)
        self.assertTrue({(x, y) for x in range(17, 20) for y in range(15, 20)} <= self.cells)

    def test_rails_and_goals_are_blocked_but_terrain_is_open(self):
        for inches in ((35, 40.75), (72, 40.75), (56.75, 38), (87.25, 38)):
            cell = (int(inches[0] * 70 / 144), int(inches[1] * 70 / 60))
            self.assertIn(cell, self.cells)
        for cell in ((35, 30), (15, 58), (35, 58), (55, 58)):
            self.assertNotIn(cell, self.cells)

    def test_padding_blocks_near_misses_without_erasing_clear_routes(self):
        raw = set(MAP.make_map(self.world, padding=0)[0])
        self.assertTrue(raw < self.cells)
        # These were the endpoints of the visual run that hit the red box.
        for cell in ((14, 12), (23, 20)):
            self.assertNotIn(cell, raw)
            self.assertIn(cell, self.cells)
        for cell in ((12, 12), (26, 20), (35, 20)):
            self.assertNotIn(cell, self.cells)
        self.assertAlmostEqual(MAP.OBSTACLE_PADDING_M, .21)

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
        self.assertFalse(any(name.startswith('CUBE_') or name == 'BEACON' for name in names))
        self.assertNotIn((35, 19), self.cells)  # Beacon at (72,17) inches.
        self.assertNotIn((29, 25), self.cells)  # Cube at (60,22) inches.

    def test_reads_actual_world_geometry_and_rejects_unknown_solids(self):
        changed = self.world.replace('translation -0.8636 -0.381 0.0381',
                                     'translation 0 0 0.0381')
        cells, _, _ = MAP.make_map(changed)
        self.assertNotIn((18, 17), cells)  # Original red-box location clears.
        self.assertIn((35, 35), cells)  # New location is blocked.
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


if __name__ == '__main__':
    unittest.main()
