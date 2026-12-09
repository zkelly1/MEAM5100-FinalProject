"""Exercise method dispatch and naive navigation through the compiled firmware."""
import json
import unittest
from test_dashboard_bridge import Firmware, command, readings, requested_motor_at

class NaiveNavigationTests(unittest.TestCase):
    def setUp(self):
        self.firmware = Firmware()
        self.addCleanup(self.firmware.close)
        self.inputs = readings()
        self.inputs['vive'] = {'front': [4550, 6850], 'back': [4550, 6750], 'heading': 90}
        self.now = 0

    def request(self, goal=(4950, 6850), method='naive'):
        cmd = command(1, goal=list(goal))
        cmd['state']['args']['method'] = method
        return cmd

    def step(self, cmd=None):
        self.now += 50
        return requested_motor_at(self.firmware, self.inputs, self.now, cmd)

    def align(self):
        # Reaching the heading immediately latches the straight-drive phase.
        self.assertEqual(self.step(), (35,35))

    def data(self):
        return json.loads(self.firmware.step(self.inputs, 'GET')['http_body'])

    def test_turn_once_drive_straight_and_arrive(self):
        self.assertEqual(self.step(self.request()), (12, -12))
        self.assertEqual(self.data()['navigator']['mode_name'], 'TurningToGoal')
        self.inputs['vive'].update(back=[4450,6850], heading=0)
        self.align()
        # Repeated identical commands keep the original start and aligned phase.
        self.inputs['vive'].update(front=[4750,6850], back=[4750,6750], heading=90)
        self.assertEqual(self.step(self.request()), (35,35))
        self.assertEqual(self.data()['navigator']['startPosXY'], [4550,6850])
        self.inputs['vive'].update(front=[4950,6850], back=[4850,6850], heading=0)
        self.assertEqual(self.step(), (0,0))
        self.assertEqual(self.data()['navigator']['mode_name'], 'ArrivedAtDestination')
        self.assertEqual(self.data()['state']['current_state_idx'], 0)

    def test_invalid_readings_pause_and_new_goal_realigns(self):
        self.step(self.request())
        self.inputs['vive']['readings_synced'] = False
        self.assertEqual(self.step(), (0,0))
        self.inputs['vive']['readings_synced'] = True
        self.assertEqual(self.step(), (12,-12))
        self.inputs['vive'].update(back=[4450,6850], heading=0)
        self.align()
        self.assertEqual(self.step(self.request((4150,6850))), (-12,12))

    def test_same_start_goal_stops_without_turning(self):
        self.assertEqual(self.step(self.request((4550,6850))), (0,0))
        self.assertEqual(self.data()['navigator']['mode_name'], 'ArrivedAtDestination')

    def test_default_method_still_plans_with_a_star(self):
        self.inputs['vive'].update(back=[4450,6850], heading=0)
        self.step(command(1, goal=[4950,6850]))
        for _ in range(100):
            if self.data()['navigator']['mode_name'] == 'FollowingPath':
                break
            self.step()
        self.assertEqual(self.data()['navigator']['mode_name'], 'FollowingPath')
        self.assertGreater(len(self.data()['navigator']['path']), 1)

    def test_arrival_uses_raw_vive_tolerance(self):
        self.inputs['vive'].update(back=[4450,6850], heading=0)
        self.step(self.request())
        for _ in range(8): self.step()
        self.inputs['vive'].update(front=[4929,6850], back=[4829,6850])
        self.assertEqual(self.step(), (35,35))
        self.inputs['vive'].update(front=[4930,6850], back=[4830,6850])
        self.assertEqual(self.step(), (0,0))
        self.assertEqual(self.data()['navigator']['mode_name'], 'ArrivedAtDestination')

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
        self.inputs['distance'] = {'front_top': 900, 'front_bottom': 50, 'front_right': 150}
        self.assertEqual(self.step(command(2)), (-37.5, 37.5))
        self.step()
        data = self.data()
        self.assertEqual(data['arms']['scoop']['requestedAngleDegrees'], 0)
        self.assertEqual(data['arms']['scoop']['pulseWidthUs'], 2600)
        self.assertEqual(data['arms']['swing']['pulseWidthUs'], 902)
        self.inputs['distance'].update(front_top=50, front_bottom=900)
        self.assertEqual(self.step(), (56.25, 56.25))

    def test_alignment_latches_and_dropout_only_pauses(self):
        self.step(self.request())
        self.inputs['vive'].update(back=[4450,6850], heading=0)
        self.assertEqual(self.step(), (35,35))
        self.inputs['vive'].update(back=[4550,6750], heading=90)
        self.assertEqual(self.step(), (35,35))
        self.inputs['vive'].update(back=[4450,6850], heading=0)
        self.assertEqual(self.step(), (35,35))
        self.inputs['vive']['readings_synced'] = False
        for _ in range(10): self.assertEqual(self.step(), (0,0))
        self.inputs['vive']['readings_synced'] = True
        self.align()

    def test_turn_direction_does_not_reverse_when_heading_jitters(self):
        self.inputs['vive'].update(front=[4500,4500], back=[4400,4495], heading=1)
        self.assertEqual(self.step(self.request((4000,4500))), (-12,12))
        # Crossing +/-180 error while facing away must not reverse the turn.
        self.inputs['vive'].update(back=[4400,4505], heading=-1)
        self.assertEqual(self.step(), (-12,12))
        self.inputs['vive']['readings_synced'] = False
        self.assertEqual(self.step(), (0,0))
        self.inputs['vive']['readings_synced'] = True
        self.assertEqual(self.step(), (-12,12))
        self.inputs['vive'].update(back=[4600,4500], heading=180)
        self.align()

    def test_targets_on_both_sides_and_behind_use_shortest_turn(self):
        self.inputs['vive'].update(front=[4500,4500], back=[4400,4500], heading=0)
        # With the robot facing +X, +Y is left and -Y is right.
        for goal, wheels in [((4500,5000),(-12,12)), ((4500,4000),(12,-12)),
                             ((4000,4700),(-12,12)), ((4000,4300),(12,-12))]:
            self.assertEqual(self.step(self.request(goal)), wheels)
            nav = self.data()['navigator']
            self.assertEqual(nav['chassisHeadingDegrees'], 0)
            self.assertEqual(nav['goalPosXY'], list(goal))

    def test_wraparound_uses_small_turn_across_180_degrees(self):
        self.inputs['vive'].update(front=[4500,4500], back=[4600,4475], heading=174)
        self.assertEqual(self.step(self.request((4000,4375))), (-12,12))
        self.inputs['vive'].update(back=[4600,4525], heading=-174)
        self.assertEqual(self.step(self.request((4000,4625))), (12,-12))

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
        self.inputs['vive'].update(front=[4750,6850], back=[4650,6850], heading=0)
        self.step(self.request(method='a*'))
        self.assertNotEqual(self.data()['navigator']['mode_name'], 'TurningToGoal')
        self.step(self.request())
        self.assertEqual(self.data()['navigator']['startPosXY'], [4750,6850])
        result = self.firmware.step(self.inputs, 'POST', json.dumps(self.request(method='bad')))
        self.assertEqual(result['http_status'], 400)

if __name__ == '__main__':
    unittest.main()
