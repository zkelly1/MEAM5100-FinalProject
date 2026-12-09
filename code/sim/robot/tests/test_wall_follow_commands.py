"""Check continuous commands and safety stops using the compiled robot loop."""
import unittest
from test_dashboard_bridge import Firmware, command, readings, requested_motor_at


class WallFollowCommandTests(unittest.TestCase):
    def setUp(self):
        self.firmware = Firmware()
        self.addCleanup(self.firmware.close)
        self.inputs = readings()
        self.inputs['distance'] = {'front_top': 900, 'front_right': 300}

    def step(self, now, cmd=None):
        return requested_motor_at(self.firmware, self.inputs, now, cmd)

    def test_finding_wall_and_transitions_never_insert_zero(self):
        self.assertEqual(self.step(50, command(2)), (45, 30))
        for now in range(100, 1000, 50):
            self.assertEqual(self.step(now), (45, 30))
        for now, right, expected in [(1000, 150, (45, 45)),
                                     (1050, 300, (45, 30)),
                                     (1100, 80, (30, 45))]:
            self.inputs['distance']['front_right'] = right
            self.assertEqual(self.step(now), expected)

    def test_blocked_turn_exits_directly_to_finding_wall(self):
        self.step(50, command(2))
        self.inputs['distance']['front_top'] = 50
        self.assertEqual(self.step(100), (-30, 30))
        self.inputs['distance']['front_top'] = 900
        self.assertEqual(self.step(150), (45, 30))

    def test_no_return_keeps_searching_but_failed_sensor_stops(self):
        self.inputs['distance']['front_right'] = {'status': 'NoWallDetected'}
        self.assertEqual(self.step(50, command(2)), (45, 30))
        self.inputs['distance']['front_right'] = None
        self.assertEqual(self.step(100), (0, 0))
        self.inputs['distance']['front_right'] = 300
        self.assertEqual(self.step(150), (45, 30))
        self.inputs['distance']['front_top'] = None
        self.assertEqual(self.step(200), (0, 0))

    def test_search_runs_without_vive_or_stamina(self):
        self.step(50, command(2))
        self.inputs['vive'] = {'front': None, 'back': None, 'heading': None}
        self.inputs['stamina'] = None
        for now in range(100, 5100, 50):
            self.assertEqual(self.step(now), (45, 30))

    def test_rear_vive_dropout_restarts_stall_check_and_recovery_finishes(self):
        self.step(50, command(2))
        for now in range(100, 1800, 50):
            self.assertEqual(self.step(now), (45, 30))

        self.inputs['vive']['back'] = None
        for now in range(1800, 5000, 50):
            self.assertEqual(self.step(now), (45, 30))

        self.inputs['vive']['back'] = [1900, 2000]
        for now in range(5000, 7000, 50):
            self.assertEqual(self.step(now), (45, 30))
        for now in range(7000, 10000, 50):
            self.assertEqual(self.step(now), (-25, -15))
        self.assertEqual(self.step(10000), (45, 30))


if __name__ == '__main__':
    unittest.main()
