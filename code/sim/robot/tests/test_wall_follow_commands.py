"""Check continuous commands and safety stops using the compiled robot loop."""
import unittest
from test_dashboard_bridge import (Firmware, WALL_BLOCKED_RPM, WALL_FOLLOW_RPM,
                                   WALL_SEARCH_RPM, WALL_TOO_CLOSE_RPM, command,
                                   readings, requested_motor_at)


class WallFollowCommandTests(unittest.TestCase):
    def setUp(self):
        self.firmware = Firmware()
        self.addCleanup(self.firmware.close)
        self.inputs = readings()
        self.inputs['distance'] = {'front_bottom': 900, 'front_right': 300}

    def step(self, now, cmd=None):
        return requested_motor_at(self.firmware, self.inputs, now, cmd)

    def test_finding_wall_and_transitions_never_insert_zero(self):
        self.assertEqual(self.step(50, command(2)), WALL_SEARCH_RPM)
        for now in range(100, 1000, 50):
            self.assertEqual(self.step(now), WALL_SEARCH_RPM)
        for now, right, expected in [(1000, 100, WALL_FOLLOW_RPM),
                                     (1050, 300, WALL_SEARCH_RPM),
                                     (1100, 60, WALL_TOO_CLOSE_RPM)]:
            self.inputs['distance']['front_right'] = right
            self.assertEqual(self.step(now), expected)

    def test_blocked_turn_exits_directly_to_finding_wall(self):
        self.step(50, command(2))
        self.inputs['distance']['front_bottom'] = 50
        self.assertEqual(self.step(100), WALL_BLOCKED_RPM)
        self.inputs['distance']['front_bottom'] = 900
        self.assertEqual(self.step(150), WALL_SEARCH_RPM)

    def test_no_return_keeps_searching_but_failed_sensor_stops(self):
        self.inputs['distance']['front_right'] = {'status': 'NoWallDetected'}
        self.assertEqual(self.step(50, command(2)), WALL_SEARCH_RPM)
        self.inputs['distance']['front_right'] = None
        self.assertEqual(self.step(100), (0, 0))
        self.inputs['distance']['front_right'] = 300
        self.assertEqual(self.step(150), WALL_SEARCH_RPM)
        self.inputs['distance']['front_bottom'] = None
        self.assertEqual(self.step(200), (0, 0))

    def test_wall_search_uses_distance_with_or_without_tracking(self):
        self.step(50, command(2))
        self.inputs['vive'] = {'front': None, 'back': None, 'heading': None}
        for now in range(100, 5100, 50):
            self.assertEqual(self.step(now), WALL_SEARCH_RPM)
        self.inputs['stamina'] = None
        self.assertEqual(self.step(5150), (0, 0))

    def test_fixed_pose_keeps_turning_until_front_clears(self):
        self.inputs['distance']['front_bottom'] = 50
        self.step(50, command(2))
        for now in range(100, 5100, 50):
            self.assertEqual(self.step(now), WALL_BLOCKED_RPM)
        self.inputs['distance']['front_bottom'] = 900
        self.assertEqual(self.step(5150), WALL_SEARCH_RPM)


if __name__ == '__main__':
    unittest.main()
