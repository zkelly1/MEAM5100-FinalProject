from pathlib import Path
import sys
import unittest
from unittest.mock import MagicMock

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'controllers/robot_io'))
from path_overlay import PathOverlay, world_points


class PathOverlayTests(unittest.TestCase):
    def test_field_transform_and_route_lifecycle(self):
        self.assertEqual(world_points([[4500,4500]]), [(0,0,.012)])
        corner = world_points([[1000,1000]])[0]
        self.assertAlmostEqual(corner[0], -1.8288)
        self.assertAlmostEqual(corner[1], -.762)
        supervisor = MagicMock()
        overlay = PathOverlay(supervisor)
        route = [[2500,2200],[2600,2200]]
        overlay.update(route)
        overlay.update(route)
        self.assertEqual(overlay.children.importMFNodeFromString.call_count, 1)
        source = overlay.children.importMFNodeFromString.call_args.args[1]
        self.assertIn('IndexedLineSet', source)
        self.assertIn('IndexedFaceSet', source)
        self.assertIn('DEF TEAM12_NAV_GOAL', source)
        self.assertNotIn('boundingObject', source)
        node = overlay.node
        overlay.update([])
        node.remove.assert_called_once()
        self.assertIsNone(overlay.node)

    def test_route_rises_onto_platform_and_single_goal_has_a_marker(self):
        self.assertAlmostEqual(world_points([[4500,7000]])[0][2], .2159 + .012)
        overlay = PathOverlay(MagicMock())
        overlay.update([[4500,7000]])
        self.assertIsNotNone(overlay.node)
        self.assertIn('Sphere', overlay.children.importMFNodeFromString.call_args.args[1])
