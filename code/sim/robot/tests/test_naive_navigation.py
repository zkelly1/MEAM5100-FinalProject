"""Exercise method dispatch and naive navigation through the compiled firmware."""
import math
import json
import unittest
from test_dashboard_bridge import (Firmware, WALL_BLOCKED_RPM, WALL_FOLLOW_RPM, command,
                                   readings, requested_motor_at, vive_at, wheel_travel)

class NaiveNavigationTests(unittest.TestCase):
    def setUp(self):
        self.firmware = Firmware()
        self.addCleanup(self.firmware.close)
        self.inputs = readings()
        self.inputs['vive'] = vive_at(4550, 6850, 90)
        self.now = 0

    def request(self, goal=(4950, 6850), method='naive'):
        cmd = command(1, goal=list(goal))
        cmd['state']['args']['method'] = method
        return cmd

    def step(self, cmd=None):
        self.now += 50
        return requested_motor_at(self.firmware, self.inputs, self.now, cmd)

    def data(self):
        return json.loads(self.firmware.step(self.inputs, 'GET')['http_body'])

    def measure(self, cmd=None):
        for i in range(9):
            self.assertEqual(self.step(cmd if i == 0 else None), (0, 0))
            self.assertEqual(self.data()['navigator']['mode_name'], 'CollectingLocationSamples')
        return self.step()

    def wheels_at(self, now):
        self.now = now
        return requested_motor_at(self.firmware, self.inputs, now)

    def test_repeated_legs_with_encoder_turn_and_tracking_loss(self):
        # Face north, request a point to the east, then lose tracking during the turn.
        goal = (5950, 6850)
        self.assertEqual(self.measure(self.request(goal)), (20, -20))
        start = self.now
        self.inputs['vive']['readings_synced'] = False
        # 90 degrees at 20 RPM with 70 mm wheels and a 145.5 mm track.
        wheel_travel(self.firmware, self.inputs, start+100, 200, 200)
        self.assertEqual(self.wheels_at(start+100), (20, -20))
        wheel_travel(self.firmware, self.inputs, start+200, 40, 40)
        self.assertEqual(self.wheels_at(start+200), (60, 60))
        # The goal is farther than 300 mm. Stop after the first capped leg.
        wheel_travel(self.firmware, self.inputs, start+300, 615, 615)
        self.assertEqual(self.wheels_at(start+300), (60, 60))
        wheel_travel(self.firmware, self.inputs, start+400, 2, 2)
        self.assertEqual(self.wheels_at(start+400), (0, 0))
        for _ in range(12):
            self.assertEqual(self.step(), (0, 0))

        # The new measured position still falls short. Correct the heading again.
        self.inputs['vive'].update(**vive_at(5150, 6850, -90), readings_synced=True)
        self.assertEqual(self.measure(self.request(goal)), (-20, 20))
        self.assertLessEqual(math.dist(self.data()['navigator']['startPosXY'], [4550,6850]), 4)
        wheel_travel(self.firmware, self.inputs, self.now+100, 240, 240)
        self.assertEqual(self.wheels_at(self.now + 100), (60, 60))
        wheel_travel(self.firmware, self.inputs, self.now+100, 620, 620)
        self.assertEqual(self.wheels_at(self.now + 100), (0, 0))

        self.inputs['vive'].update(**vive_at(*goal, 0))
        self.assertEqual(self.measure(), (0, 0))
        self.assertEqual(self.data()['state']['current_state_idx'], 0)

    def test_missing_encoder_stops_both_wheels_without_reporting_arrival(self):
        self.inputs['vive'] = vive_at(4550, 6850, 0)
        self.assertEqual(self.measure(self.request()), (60, 60))
        start = self.now
        for elapsed in (500, 1000, 1500):
            wheel_travel(self.firmware, self.inputs, start+elapsed, 20, 0)
            self.assertEqual(self.wheels_at(start+elapsed), (60, 60))
        self.assertEqual(self.wheels_at(start+2100), (0, 0))
        wheel_travel(self.firmware, self.inputs, start+2300, 500, 500)
        self.assertEqual(self.wheels_at(start+2300), (0, 0))
        self.assertEqual(self.data()['state']['current_state_idx'], 1)
        self.assertNotEqual(self.data()['navigator']['mode_name'], 'ArrivedAtDestination')

    def test_same_start_goal_stops_without_turning(self):
        self.assertEqual(self.measure(self.request((4550,6850))), (0,0))
        self.assertEqual(self.data()['navigator']['mode_name'], 'ArrivedAtDestination')

    def test_default_method_still_plans_with_a_star(self):
        self.inputs['vive'].update(**vive_at(4550, 6850, 0))
        self.step(command(1, goal=[4950,6850]))
        for _ in range(100):
            if self.data()['navigator']['mode_name'] == 'FollowingPath':
                break
            self.step()
        self.assertEqual(self.data()['navigator']['mode_name'], 'FollowingPath')
        self.assertGreater(len(self.data()['navigator']['path']), 1)

    def test_arrival_uses_field_distance_in_mm(self):
        # Raw Y units and X units have different physical lengths.
        self.assertEqual(self.measure(self.request((4550, 7050))), (0, 0))  # 43.5 mm
        self.assertEqual(self.data()['navigator']['mode_name'], 'ArrivedAtDestination')
        self.assertEqual(self.measure(self.request((4550, 7100))), (60, 60))  # 54.4 mm

    def test_swing_calibrated_pulse_range(self):
        for angle, pulse in ((0,400),(90,1450),(180,2500)):
            cmd = command(0)
            cmd['arms']['swing']['angleDegrees'] = angle
            self.step(cmd)
            for _ in range(2):
                self.step()
            arm = self.data()['arms']['swing']
            self.assertEqual(arm['requestedAngleDegrees'], angle)
            self.assertEqual(arm['pulseWidthUs'], pulse)

    def test_wall_follow_retracts_and_uses_bottom_sensor(self):
        cmd = command(0)
        cmd['arms']['scoop']['angleDegrees'] = 165
        cmd['arms']['swing']['angleDegrees'] = 180
        self.step(cmd)
        self.inputs['distance'] = {'front_top': 900, 'front_bottom': 50, 'front_right': 100}
        self.assertEqual(self.step(command(2)), WALL_BLOCKED_RPM)
        self.step()
        data = self.data()
        self.assertEqual(data['arms']['scoop']['requestedAngleDegrees'], 0)
        self.assertEqual(data['arms']['scoop']['pulseWidthUs'], 2600)
        self.assertEqual(data['arms']['swing']['pulseWidthUs'], 902)
        self.inputs['distance'].update(front_top=50, front_bottom=900)
        self.assertEqual(self.step(), WALL_FOLLOW_RPM)

    def test_stamina_interrupts_drive_and_requires_new_pose(self):
        self.inputs['vive'].update(**vive_at(4550, 6850, 0))
        self.assertEqual(self.measure(self.request()), (60,60))
        self.inputs['stamina'] = 0
        self.assertEqual(self.step(), (0,0))
        self.inputs['stamina'] = 100
        self.inputs['vive'].update(**vive_at(4550, 6850, 90))
        self.assertEqual(self.measure(), (20,-20))

    def test_targets_on_both_sides_and_behind_use_shortest_turn(self):
        self.inputs['vive'].update(**vive_at(4500, 4500, 0))
        # With the robot facing +X, +Y is left and -Y is right.
        for goal, wheels in [((4500,5000),(-20,20)), ((4500,4000),(20,-20)),
                             ((4000,4700),(-20,20)), ((4000,4300),(20,-20))]:
            self.assertEqual(self.measure(self.request(goal)), wheels)
            nav = self.data()['navigator']
            self.assertAlmostEqual(nav['chassisHeadingDegrees'], 0, delta=0.5)
            self.assertEqual(nav['goalPosXY'], list(goal))

    def test_wraparound_uses_small_turn_across_180_degrees(self):
        self.inputs['vive'].update(**vive_at(4500, 4500, 174))
        self.assertEqual(self.measure(self.request((4000,4375))), (-20,20))
        self.inputs['vive'].update(**vive_at(4500, 4500, -174))
        self.assertEqual(self.measure(self.request((4000,4625))), (20,-20))

    def test_startup_uses_43_degree_swing_and_tucked_scoop(self):
        self.step()
        self.step()
        self.assertEqual(self.data()['arms']['scoop']['requestedAngleDegrees'], 0)
        self.assertEqual(self.data()['arms']['scoop']['pulseWidthUs'], 2600)
        self.assertEqual(self.data()['arms']['swing']['requestedAngleDegrees'], 43)
        self.assertEqual(self.data()['arms']['swing']['pulseWidthUs'], 902)

    def test_manual_hold_does_not_recenter_either_servo(self):
        cmd = command(0)
        cmd['arms'] = {'swing': {'angleDegrees': 30}, 'scoop': {'angleDegrees': 150}}
        self.step(cmd)
        self.step()
        hold = command(0)
        hold['arms'] = {'swing': {}, 'scoop': {}}
        self.step(hold)
        self.step()
        self.assertEqual(self.data()['arms']['swing']['requestedAngleDegrees'], 30)
        self.assertEqual(self.data()['arms']['scoop']['requestedAngleDegrees'], 150)
        self.step(command(2))
        self.step(hold)
        self.step()
        self.assertEqual(self.data()['arms']['swing']['requestedAngleDegrees'], 43)
        self.assertEqual(self.data()['arms']['scoop']['pulseWidthUs'], 2600)

    def test_return_to_manual_accepts_scoop_command(self):
        self.step(command(2))
        # The transition request's scoop command should take effect immediately.
        cmd = command(0)
        cmd['arms']['scoop']['angleDegrees'] = 165
        self.step(cmd)
        self.step()
        self.assertEqual(self.data()['arms']['scoop']['pulseWidthUs'], 400)

    def test_method_change_restarts_and_bad_method_rejected(self):
        self.step(self.request())
        self.inputs['vive'].update(**vive_at(4700, 6850, 0))
        self.step(self.request(method='a*'))
        self.assertEqual(self.data()['navigator']['mode_name'], 'CollectingLocationSamples')
        self.measure(self.request())
        self.assertLessEqual(math.dist(self.data()['navigator']['startPosXY'], [4700,6850]), 4)
        result = self.firmware.step(self.inputs, 'POST', json.dumps(self.request(method='bad')))
        self.assertEqual(result['http_status'], 400)

if __name__ == '__main__':
    unittest.main()
