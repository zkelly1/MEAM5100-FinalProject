from test_dashboard_bridge import wheel_travel
"""Check path following through the compiled firmware and its HTTP interface."""
import json
import math
import unittest

from test_dashboard_bridge import Firmware, command, readings, requested_motor_at, vive_at


class NavigationTests(unittest.TestCase):
    def setUp(self):
        self.firmware = Firmware()
        self.addCleanup(self.firmware.close)
        self.inputs = readings()
        self.inputs['vive'] = vive_at(4500, 6850, 0)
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

    def test_start_is_averaged_and_repeated_command_keeps_the_route(self):
        cmd = command(1, goal=[4950,6850])
        for _ in range(5):
            self.assertEqual(self.step(cmd), (0, 0))
        self.inputs['vive']['readings_synced'] = False
        for _ in range(8):
            self.assertEqual(self.step(), (0, 0))
        self.inputs['vive'].update(**vive_at(4600, 6850, 0), readings_synced=True)
        for _ in range(5):
            self.assertEqual(self.step(cmd), (0, 0))
        self.assertLessEqual(math.dist(self.data()['navigator']['startPosXY'], [4550,6850]), 4)
        for _ in range(20):
            wheels = self.step(cmd)
        self.assertEqual(wheels, (60,60))
        self.assertEqual(self.data()['navigator']['mode_name'], 'FollowingPath')
        self.assertEqual(self.data()['navigator']['goalPosXY'], [4950,6850])

    def test_fifth_cell_is_first_target_on_straight_path(self):
        # Point north on a route nine cells long. Five 100-unit Y cells put
        # the first target at y=2850. Keep the full route visible on the dashboard.
        self.inputs['vive'].update(**vive_at(2350, 2350, 90))
        self.start([2350,3250])
        self.assertEqual(len(self.data()['navigator']['path']), 10)
        for _ in range(20):
            if self.step() == (60,60):
                break
        else:
            self.fail('Never started first drive')
        start = self.now
        self.inputs['vive']['readings_synced'] = False
        wheel_travel(self.firmware, self.inputs, start+100, 210, 210)
        self.assertEqual(requested_motor_at(self.firmware, self.inputs, start+100), (60,60))
        wheel_travel(self.firmware, self.inputs, start+200, 25, 25)
        self.assertEqual(requested_motor_at(self.firmware, self.inputs, start+200), (0,0))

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

    def test_stamina_pause_and_retargeting(self):
        self.start([4950,6850])
        for _ in range(20):
            wheels = self.step()
        self.assertEqual(wheels, (60,60))
        self.inputs['stamina'] = 0
        self.assertEqual(self.step(), (0,0))
        self.inputs['stamina'] = 100
        self.assertEqual(self.step(command(1, goal=[4150,6850])), (0,0))
        self.assertEqual(self.data()['navigator']['mode_name'], 'CollectingLocationSamples')
        for _ in range(30):
            wheels = self.step()
        self.assertLess(wheels[0]*wheels[1], 0)
        self.step(command(0, left=0, right=0))
        self.assertEqual(self.step(command(1, goal=[4950,6850])), (0,0))
        self.assertEqual(self.data()['navigator']['path'], [])

    def test_blocked_goal_and_same_cell_goal_finish_without_motion(self):
        # The fixed beacon remains blocked.
        for goal, status in (([4500, 2983], 'NoPathFound'),
                             ([4570, 6870], 'ArrivedAtDestination')):
            with self.subTest(goal=goal):
                self.step(command(1, goal=goal))
                for _ in range(30):
                    self.assertEqual(self.step(), (0, 0))
                    if self.data()['state']['current_state_idx'] == 0:
                        break
                self.assertEqual(self.data()['navigator']['mode_name'], status)

    def test_closed_loop_commands_complete_route_around_blocked_cells(self):
        # Model the actual track width, wheel circumference, and receiver offset.
        sx, sy = 3657.6 / 7000, 1524.0 / 7000
        x, y, yaw = (3650-1000)*sx-40, (3050-1000)*sy, 0.0

        planned = []
        left_edges = right_edges = 0.0
        for tick in range(8000):
            self.inputs['vive'].update(**vive_at(1000+x/sx, 1000+y/sy, math.degrees(yaw)))
            cmd = command(1, goal=[5650,3050]) if tick == 0 else None
            left, right = requested_motor_at(self.firmware, self.inputs, tick*10, cmd)
            nav = self.data()['navigator']
            if nav['path']:
                planned = nav['path']
            if nav['mode_name'] == 'ArrivedAtDestination':
                self.assertEqual((left,right), (0,0))
                self.assertLessEqual(math.hypot(x-(5650-1000)*sx, y-(3050-1000)*sy), 50.5)
                break
            left_edges += abs(left)*.01*451.74/60
            right_edges += abs(right)*.01*451.74/60
            self.inputs["encoder_counts"] = [int(left_edges),int(right_edges)]
            left *= math.pi*70/60
            right *= math.pi*70/60
            advance = (left+right)/2*.01
            turn = (right-left)/145.5*.01
            x += advance*math.cos(yaw+turn/2)
            y += advance*math.sin(yaw+turn/2)
            yaw += turn
        else:
            self.fail('Timed waypoint follower did not complete the detour')
        self.assertGreater(len(planned), 11)
        for a,b in zip(planned,planned[1:]):
            self.assertEqual(abs(a%71-b%71)+abs(a//71-b//71),1)

    def test_padded_start_and_goal_are_rejected_without_driving(self):
        for start, goal in (([1150, 3050], [3650, 3000]),
                             ([3650, 3050], [4250, 2950])):
            with self.subTest(start=start, goal=goal):
                # Face the boundary so both rear-mounted receivers stay inside the field.
                self.inputs['vive'].update(**vive_at(*start, 180))
                self.assertEqual(self.step(command(1, goal=goal)), (0, 0))
                for _ in range(30):
                    self.assertEqual(self.step(), (0, 0))
                    if self.data()['state']['current_state_idx'] == 0:
                        break
                self.assertEqual(self.data()['navigator']['mode_name'], 'NoPathFound')


if __name__ == '__main__':
    unittest.main()
