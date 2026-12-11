"""Check path following through the compiled firmware and its HTTP interface."""
import copy
import json
import math
import unittest

from test_dashboard_bridge import Firmware, command, readings, requested_motor_at


class NavigationTests(unittest.TestCase):
    def setUp(self):
        self.firmware = Firmware()
        self.addCleanup(self.firmware.close)
        self.inputs = readings()
        self.inputs['vive'] = {'front': [4550, 6850], 'back': [4450, 6850], 'heading': 0}
        self.now = 0

    def step(self, cmd=None):
        self.now += 50
        return requested_motor_at(self.firmware, self.inputs, self.now, cmd)

    def data(self):
        return json.loads(self.firmware.step(self.inputs, 'GET')['http_body'])

    def start(self, goal):
        self.step(command(1, goal=goal))
        for _ in range(100):
            speeds = self.step()
            if self.data()['navigator']['mode_name'] == 'FollowingPath':
                return speeds
        self.fail('Planner did not finish')

    def test_slow_forward_turn_directions_and_angle_wrap(self):
        self.assertEqual(self.start([4950, 6850]), (40, 40))
        for heading, left_sign in ((90, 1), (-90, -1), (179, 1), (-179, -1)):
            with self.subTest(heading=heading):
                self.inputs['vive']['heading'] = heading
                self.inputs['vive']['back'] = [round(4550-100*math.cos(math.radians(heading))),
                                               round(6850-100*math.sin(math.radians(heading)))]
                left, right = self.step()
                self.assertGreater(left * left_sign, 0)
                self.assertLess(right * left_sign, 0)
                self.assertAlmostEqual(left, -right)
                self.assertLessEqual(max(abs(left), abs(right)), 30)

        # A target west of us is only one degree from either side of +/-180.
        self.start([4250, 6850])
        for heading, turns_left in ((179, True), (-179, False)):
            self.inputs['vive']['heading'] = heading
            self.inputs['vive']['back'] = [round(4550-1000*math.cos(math.radians(heading))),
                                           round(6850-1000*math.sin(math.radians(heading)))]
            left, right = self.step()
            self.assertGreater(min(left, right), 0)
            self.assertEqual(right > left, turns_left)

    def test_advances_waypoint_and_stops_in_goal_cell(self):
        self.start([4850, 6850])
        # After reaching each intermediate center, it must move toward the next.
        for x in (4650, 4750):
            self.inputs['vive']['front'] = [x, 6850]
            self.inputs['vive']['back'] = [x - 100, 6850]
            self.assertEqual(self.step(), (40, 40))
        self.inputs['vive']['front'] = [4801, 6850]
        self.assertEqual(self.step(), (0, 0))
        data = self.data()
        self.assertEqual(data['navigator']['mode_name'], 'ArrivedAtDestination')
        self.assertEqual(data['state']['current_state_idx'], 0)

    def test_unpaired_vive_cycle_stops_and_resumes(self):
        self.assertEqual(self.start([4950, 6850]), (40, 40))
        self.inputs['vive']['readings_synced'] = False
        self.assertEqual(self.step(), (0, 0))
        self.inputs['vive']['readings_synced'] = True
        self.assertEqual(self.step(), (40, 40))
        # The back reading remains cached within its timeout, but cannot drive.
        self.inputs['vive']['back'] = None
        self.assertEqual(self.step(), (0, 0))
        self.inputs['vive']['back'] = [4450, 6850]
        self.assertEqual(self.step(), (40, 40))

    def test_beacon_turn_skips_unpaired_samples(self):
        cmd = command(5)
        cmd['state']['args']['useViveData'] = True
        self.assertEqual(self.step(cmd), (0, 0))
        for _ in range(4):
            self.assertEqual(self.step(), (0, 0))

        self.inputs['vive']['readings_synced'] = False
        for _ in range(6):
            self.assertEqual(self.step(), (0, 0))

        self.inputs['vive']['readings_synced'] = True
        for _ in range(5):
            self.assertEqual(self.step(), (0, 0))
        self.assertNotEqual(self.step(), (0, 0))

    def test_invalid_position_heading_and_stamina_stop_then_resume(self):
        self.start([4950, 6850])
        original = copy.deepcopy(self.inputs)
        for group, key in (('vive', 'front'), ('vive', 'back'), ('vive', 'heading'),
                           (None, 'stamina')):
            with self.subTest(sensor=key):
                container = self.inputs[group] if group else self.inputs
                container[key] = None
                self.assertEqual(self.step(), (0, 0))
                self.inputs = copy.deepcopy(original)
                self.assertEqual(self.step(), (40, 40))
        self.inputs['stamina'] = 0
        self.assertEqual(self.step(), (0, 0))

    def test_entering_waypoint_cell_advances_even_when_center_was_missed(self):
        self.start([4950, 6850])
        # First target is (4650,6850). We have entered its cell and passed its
        # center, but remain outside the old 20-unit arrival circle.
        self.inputs['vive']['front'] = [4680, 6880]
        self.inputs['vive']['back'] = [4580, 6880]
        left, right = self.step()
        self.assertGreater(left, 0)
        self.assertGreater(right, 0)

    def test_removed_box_location_can_be_used_as_a_goal(self):
        self.inputs['vive'] = {'front': [2250, 2750], 'back': [2150, 2750], 'heading': 0}
        self.assertEqual(self.start([2850, 2750]), (40, 40))
        self.assertEqual(len(self.data()['navigator']['path']), 7)

    def test_goal_waits_for_valid_start_without_another_command(self):
        self.inputs['vive']['front'] = None
        self.assertEqual(self.step(command(1, goal=[4950, 6850])), (0, 0))
        for _ in range(5):
            self.assertEqual(self.step(), (0, 0))
        self.assertEqual(self.data()['navigator']['mode_name'], 'Planning')
        self.inputs['vive']['front'] = [4550, 6850]
        for _ in range(20):
            speeds = self.step()
            if speeds != (0, 0):
                break
        self.assertEqual(speeds, (40, 40))

    def test_new_goal_and_reentry_reset_path_progress(self):
        self.start([5150, 6850])
        for x in (4650, 4750):
            self.inputs['vive']['front'] = [x, 6850]
            self.step()
        left, right = self.start([4450, 6850])
        self.assertLess(left * right, 0)  # New target is behind us.
        self.step(command(0, left=0, right=0))
        self.inputs['vive']['front'] = [4550, 6850]
        self.assertEqual(self.start([4950, 6850]), (40, 40))

    def test_blocked_goal_and_same_cell_goal_finish_without_motion(self):
        # The fixed beacon remains blocked.
        for goal, status in (([4500, 2983], 'NoPathFound'),
                             ([4570, 6870], 'ArrivedAtDestination')):
            with self.subTest(goal=goal):
                self.step(command(1, goal=goal))
                for _ in range(20):
                    self.assertEqual(self.step(), (0, 0))
                    if self.data()['state']['current_state_idx'] == 0:
                        break
                self.assertEqual(self.data()['navigator']['mode_name'], status)

    def test_closed_loop_commands_complete_route_around_blocked_cells(self):
        # Ideal differential-drive motion checks steering and waypoint progression.
        # It does not model wheel slip, motor PI dynamics, or Vive noise.
        x, y, heading = 3650.0, 3050.0, 0.0
        self.inputs['vive'] = {'front': [3650, 3050], 'back': [3550, 3050], 'heading': 0}
        self.start([5650, 3050])
        path = self.data()['navigator']['path']
        self.assertGreater(len(path), 21)  # Must detour.
        for a, b in zip(path, path[1:]):
            self.assertEqual(abs(a % 71 - b % 71) + abs(a // 71 - b // 71), 1)
        visited = set()
        for _ in range(5000):
            left, right = self.step()
            data = self.data()
            if data['navigator']['mode_name'] == 'ArrivedAtDestination':
                self.assertEqual((left, right), (0, 0))
                break
            self.assertLessEqual(max(abs(left), abs(right)), 50.001)
            # 10 RPM corresponds to 100 coordinate units/s in this simple model.
            # Include the front receiver's offset when the robot rotates.
            yaw = math.radians(heading)
            center_x, center_y = x - 50 * math.cos(yaw), y - 50 * math.sin(yaw)
            velocity = (left + right) / 2 * 10
            angular_velocity = (right - left) * 10 / 250
            next_yaw = yaw + angular_velocity * .05
            center_x += velocity * math.cos(yaw + angular_velocity * .025) * .05
            center_y += velocity * math.sin(yaw + angular_velocity * .025) * .05
            x, y = center_x + 50 * math.cos(next_yaw), center_y + 50 * math.sin(next_yaw)
            heading = math.degrees(next_yaw)
            cell = (math.floor((x - 1000) / 100), math.floor((y - 1000) / 100))
            visited.add(cell)
            self.assertFalse(34 <= cell[0] <= 35 and 18 <= cell[1] <= 20)
            self.inputs['vive'] = {'front': [round(x), round(y)],
                                  'back': [round(x - 100 * math.cos(next_yaw)),
                                           round(y - 100 * math.sin(next_yaw))],
                                  'heading': math.remainder(heading, 360)}
        else:
            self.fail(f'Route did not finish: front={(x, y)}, heading={heading}')
        self.assertGreater(len(visited), 5)

    def test_padded_start_and_goal_are_rejected_without_driving(self):
        for start, goal in (([1150, 3050], [3650, 3000]),
                             ([3650, 3050], [4250, 2950])):
            with self.subTest(start=start, goal=goal):
                self.inputs['vive']['front'] = start
                self.assertEqual(self.step(command(1, goal=goal)), (0, 0))
                for _ in range(20):
                    self.assertEqual(self.step(), (0, 0))
                    if self.data()['state']['current_state_idx'] == 0:
                        break
                self.assertEqual(self.data()['navigator']['mode_name'], 'NoPathFound')


if __name__ == '__main__':
    unittest.main()
