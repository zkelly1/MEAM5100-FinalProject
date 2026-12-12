"""Competition scoring uses the half where the robot began its run."""
import unittest
from types import SimpleNamespace

from record_performance import Recorder


class PerformanceScoringTests(unittest.TestCase):
    def test_only_opposite_half_goals_count(self):
        for color, side in (("red", -1), ("blue", 1)):
            for height in ("low", "high"):
                for start_x in (-.4, 0.0, .4):
                    with self.subTest(color=color, height=height, start_x=start_x):
                        probe = Recorder.__new__(Recorder)
                        probe.case = "astar-" + color + "-" + height
                        probe.start_x = start_x
                        probe.scored = {}
                        probe.bin_entries = {}
                        probe.bin_centers = {color: (side*.38, .20, .16)}
                        pos = ((side*1.83, 0, .04) if height == "low" else
                               (side*.38, .20, .16+.003175+.0254))
                        probe.cubes = [SimpleNamespace(getPosition=lambda: pos)]
                        probe.check_scores(2)
                        probe.check_scores(3)
                        if side*start_x < 0:
                            self.assertEqual(probe.scored["1"][0], color+" "+height)
                        else:
                            self.assertEqual(probe.scored, {})

    def test_one_cube_must_score_the_cube_captured_in_this_run(self):
        probe = Recorder.__new__(Recorder)
        probe.case = "one-cube-naive"
        probe.start_x = .5
        probe.scored, probe.bin_entries, probe.bin_centers = {}, {}, {}
        probe.hits = []
        probe.cubes = [SimpleNamespace(getDef=lambda: "CUBE_01", getPosition=lambda: (-1.83, 0, .04)),
                       SimpleNamespace(getDef=lambda: "CUBE_02", getPosition=lambda: (-1.83, 0, .04))]
        probe.check_scores(2)
        self.assertEqual(probe.scored, {})
        probe.hits.append({"cube": "CUBE_02", "seconds_from_command": 1.2})
        probe.check_scores(3)
        self.assertEqual(probe.scored, {"2": ["red low", 2]})
