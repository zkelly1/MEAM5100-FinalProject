"""Exercise the compiled robot loop and original HTTP handlers, not Python copies."""
import copy
import importlib.util
import json
import math
from pathlib import Path
import re
import sys
import tempfile
import threading
import time
import unittest
from urllib.error import HTTPError
from urllib.request import Request, urlopen
from types import SimpleNamespace
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'firmware'))
sys.path.insert(0, str(ROOT/'controllers/robot_io'))
from vive import vive_heading, vive_reading
from native import Firmware
from dashboard_bridge import Exchange, start_server


def command(state=0, left=40, right=20, goal=None):
    return {'state': {'requested_state_idx': state, 'args': {} if goal is None else {'goal': goal}}, 'motor': {'leftRPM': left, 'rightRPM': right},
            'arms': {'swing': {'angleDegrees': 60}, 'scoop': {'angleDegrees': 0}},
            'metadata': {'timestamp': 12}}


def vive_at(axle_x, axle_y, heading):
    # Test waypoints use raw field units. Webots takes meters from the field center.
    return vive_reading((axle_x-4500)*3.6576/7000, (axle_y-4500)*1.524/7000,
                        math.radians(heading))


def readings():
    return {'time_ms': 0, 'encoder_counts': [0, 0], 'stamina': 100, 'beacon': None,
            'vive': {'front': [2000, 2000], 'back': [1900, 2000], 'heading': 0},
            'distance': {'front_bottom': 321, 'front_top': 321, 'front_right': 150}}


def requested_motor_at(firmware, inputs, time_ms, cmd=None):
    inputs['time_ms'] = time_ms & 0xffffffff
    firmware.step(inputs, 'POST' if cmd is not None else '',
                  json.dumps(cmd) if cmd is not None else '')
    data = json.loads(firmware.step(inputs, 'GET')['http_body'])
    return data['motor']['leftRequestedRPM'], data['motor']['rightRequestedRPM']


class FirmwareTests(unittest.TestCase):
    def setUp(self):
        self.firmware, self.inputs = Firmware(), readings()
        self.addCleanup(self.firmware.close)

    def tick(self, method='', body=None, ticks=1):
        for _ in range(ticks):
            self.inputs['time_ms'] += 16
            result = self.firmware.step(self.inputs, method, '' if body is None else json.dumps(body))
        return result

    def get(self):
        result = self.tick('GET')
        self.assertEqual(result['http_status'], 200)
        return json.loads(result['http_body'])

    def post(self, cmd):
        result = self.tick('POST', cmd)
        self.assertEqual(result['http_status'], 202, result['http_body'])
        return result

    def test_timed_goal_stops_across_clock_wrap_and_repeated_requests(self):
        cmd = command(3, goal='blue low')
        cmd['state']['args']['method'] = 'naive'
        start = 0xffffff00

        def motor_after(ms, request=None):
            return requested_motor_at(self.firmware, self.inputs, start + ms, request)

        self.assertEqual(motor_after(0, cmd), (50, 50))
        # The same destination can also arrive as a pair of simulated Vive coordinates.
        cmd['state']['args']['goal'] = [7739, 3625]
        self.assertEqual(motor_after(10000, cmd), (50, 50))
        self.assertEqual(motor_after(18580), (50, 50))
        self.assertEqual(self.get()['state']['status'], 'SCORING')
        self.assertEqual(motor_after(18600), (50, 50))
        self.assertEqual(self.firmware.step(self.inputs)['servo_degrees']['scoop'], 165)
        self.assertEqual(motor_after(19780), (0, 0))
        self.assertEqual(self.get()['state']['current_state_idx'], 0)

        cmd['state']['args']['goal'] = 'blue high'
        self.assertEqual(motor_after(21000, cmd), (50, 50))
        self.assertEqual(motor_after(25000), (35, 50))
        cmd['state']['args']['goal'] = [2000, 2000]
        self.assertEqual(motor_after(25500, cmd), (0, 0))
        cmd['state']['args']['goal'] = 'unknown goal'
        self.assertEqual(motor_after(26000, cmd), (0, 0))
        self.assertEqual(self.get()['state']['status'], 'FINDING_CUBE')

    def test_a_star_scores_from_all_four_approaches(self):
        self.inputs['distance']['cube_bay'] = 30
        # Start on the approach point facing 30 degrees left of the opening.
        for name, x, y, heading in [('red low', 1591, 4427, 175.35),
                                    ('blue low', 7409, 4573, -4.65),
                                    ('red high', 3759, 6613, -90),
                                    ('blue high', 5241, 6613, -90)]:
            with self.subTest(goal=name):
                self.inputs['vive'] = vive_at(x, y, heading + 30)
                cmd = command(3, goal=name)
                cmd['state']['args']['method'] = 'a*'
                self.post(cmd)
                for _ in range(80):
                    if self.tick()['status'] == 'SCORING':
                        break
                else:
                    self.fail('A* never reached the approach point')
                # Reject unsynchronized poses, then collect ten stationary samples.
                self.inputs['vive']['readings_synced'] = False
                self.assertEqual(self.get()['navigator']['goalPosXY'], [x, y])
                for _ in range(12):
                    self.assertEqual(self.tick()['status'], 'SCORING')
                self.inputs['vive']['readings_synced'] = True
                for _ in range(9):
                    wheels = requested_motor_at(self.firmware, self.inputs, self.inputs['time_ms'] + 50)
                    self.assertEqual(wheels, (0, 0))
                now = self.inputs['time_ms'] + 50
                self.assertEqual(requested_motor_at(self.firmware, self.inputs, now), (12, -12))

                # The timed turn and approach can complete even when tracking drops out.
                self.inputs['vive']['readings_synced'] = False
                self.inputs['stamina'] = 0
                self.assertEqual(requested_motor_at(self.firmware, self.inputs, now + 500), (0, 0))
                now += 2500
                self.inputs['stamina'] = 100
                self.assertEqual(requested_motor_at(self.firmware, self.inputs, now + 500), (12, -12))
                self.assertEqual(requested_motor_at(self.firmware, self.inputs, now + 1050), (50, 50))
                self.inputs['time_ms'] = now + 2250
                self.tick(ticks=2)
                self.assertEqual(self.tick()['servo_degrees'], {'scoop': 165, 'swing': 180})
                self.assertEqual(requested_motor_at(self.firmware, self.inputs, now + 4000), (0, 0))
                self.assertEqual(self.get()['state']['current_state_idx'], 0)

    def test_blue_high_goal_reports_the_current_motor_command(self):
        cmd = command(3, goal='blue high')
        cmd['state']['args']['method'] = 'naive'
        for ms, status, wheels in (
            (0, 'NAVIGATING_TO_GOAL', (50, 50)),
            (4000, 'NAVIGATING_TO_GOAL', (35, 50)),
            (4650, 'NAVIGATING_TO_GOAL', (50, 50)),
            (8750, 'NAVIGATING_TO_GOAL', (50, 10)),
            (10050, 'NAVIGATING_TO_GOAL', (50, 50)),
            (13210, 'NAVIGATING_TO_GOAL', (40, 10)),
            (15180, 'NAVIGATING_TO_GOAL', (35, 35)),
            (15430, 'SCORED', (0, 0)),
        ):
            with self.subTest(ms=ms):
                actual = requested_motor_at(self.firmware, self.inputs, ms, cmd if ms == 0 else None)
                self.assertEqual(actual, wheels)
                # The arm driver publishes the last servo command every 20 ms.
                self.inputs['time_ms'] += 20
                result = self.firmware.step(self.inputs)
                if status == 'SCORED':
                    self.assertEqual(self.get()['state']['current_state_idx'], 0)
                else:
                    self.assertEqual(result['status'], status)
                self.assertEqual(result['servo_degrees']['scoop'], 165 if status == 'SCORED' else 0)

    def test_four_distances_are_independent_and_lower_and_rear_sensors_do_not_steer(self):
        self.inputs['distance'] = {'front_top': 900, 'front_bottom': 25,
                                   'front_right': 100, 'back_right': 30}
        self.post(command(2))
        self.tick(ticks=8)
        data = self.get()
        self.assertEqual(data['distance'], self.inputs['distance'])
        self.assertEqual(data['state']['status'], 'FOLLOWING')
        self.assertEqual((data['motor']['leftRequestedRPM'],
                          data['motor']['rightRequestedRPM']), (60, 60))
        self.inputs['distance']['front_bottom'] = None
        self.inputs['distance']['back_right'] = {'status': 'NoWallDetected'}
        for _ in range(80):
            self.inputs['vive']['front'][0] += 2
            self.inputs['vive']['back'][0] += 2
            self.tick()
        data = self.get()
        self.assertIsNone(data['distance']['front_bottom'])
        self.assertIsNone(data['distance']['back_right'])
        self.assertEqual(data['state']['status'], 'FOLLOWING')
        self.assertEqual((data['motor']['leftRequestedRPM'],
                          data['motor']['rightRequestedRPM']), (60, 60))

    def test_wall_acquisition_and_loss_command_motion_on_transition_tick(self):
        self.inputs['distance'] = {'front_top': 900, 'front_right': 300}
        self.post(command(2))
        for right, status, speeds in (
            (100, 'FOLLOWING', (60, 60)),
            (300, 'FINDING_WALL', (60, 48)),
            (60, 'FOLLOWING', (48, 60)),
            (300, 'FINDING_WALL', (60, 48)),
        ):
            with self.subTest(right=right, status=status):
                self.inputs['distance']['front_right'] = right
                # Align the transition with an actual motor update.
                self.inputs['time_ms'] += 50
                result = self.firmware.step(self.inputs)
                self.assertEqual(result['status'], status)
                self.assertFalse(result['left_brake'])
                self.assertFalse(result['right_brake'])
                # GET serializes the preceding loop's readings before running
                # the next state update, so this sees the transition command.
                data = self.get()
                self.assertEqual((data['motor']['leftRequestedRPM'],
                                  data['motor']['rightRequestedRPM']), speeds)

    def test_blocked_transitions_command_new_motion_without_stop(self):
        for initial_right in (150, 300):
            for clear_right, status, speeds in (
                (60, 'FOLLOWING', (48, 60)),
                (100, 'FOLLOWING', (60, 60)),
                (140, 'FOLLOWING', (60, 60)),
                (300, 'FINDING_WALL', (60, 48)),
            ):
                with self.subTest(initial_right=initial_right, clear_right=clear_right):
                    firmware = Firmware()
                    self.addCleanup(firmware.close)
                    inputs = readings()
                    inputs['distance'] = {'front_top': 900, 'front_right': initial_right}
                    firmware.step(inputs, 'POST', json.dumps(command(2)))
                    inputs['time_ms'] = 50
                    inputs['distance']['front_top'] = 50
                    self.assertEqual(firmware.step(inputs)['status'], 'PATH_BLOCKED')
                    inputs['time_ms'] += 2
                    data = json.loads(firmware.step(inputs, 'GET')['http_body'])
                    self.assertEqual((data['motor']['leftRequestedRPM'],
                                      data['motor']['rightRequestedRPM']), (-40, 40))
                    inputs['distance'] = {'front_top': 500, 'front_right': clear_right}
                    for _ in range(40):
                        inputs['time_ms'] += 50
                        inputs['vive']['front'][0] += 1
                        result = firmware.step(inputs)
                        if result['status'] != 'PATH_BLOCKED':
                            break
                    else:
                        self.fail('Turn did not finish after front clearance')
                    self.assertEqual(result['status'], status)
                    inputs['time_ms'] += 2
                    data = json.loads(firmware.step(inputs, 'GET')['http_body'])
                    self.assertEqual((data['motor']['leftRequestedRPM'],
                                      data['motor']['rightRequestedRPM']), speeds)

    def test_wall_follow_resets_when_reentering_from_manual(self):
        self.inputs['distance'] = {'front_top': 50, 'front_right': 100}
        self.post(command(2))
        for _ in range(140):
            self.inputs['vive']['heading'] += 1
            self.tick()
        self.assertEqual(self.get()['state']['status'], 'PATH_BLOCKED')
        self.post(command(0, left=0, right=0))
        self.tick(ticks=150)
        self.inputs['distance']['front_top'] = 900
        self.post(command(2))
        self.tick(ticks=8)
        data = self.get()
        self.assertEqual(data['state']['status'], 'FOLLOWING')
        self.assertEqual(data['motor']['leftRequestedRPM'], 60)

    def test_blocked_turn_exits_after_sensor_or_stamina_pause(self):
        for pause in ('distance', 'invalid_stamina', 'zero_stamina'):
            with self.subTest(pause=pause):
                firmware, inputs = Firmware(), readings()
                self.addCleanup(firmware.close)
                inputs['distance'] = {'front_top': 50, 'front_right': 100}
                self.assertEqual(requested_motor_at(firmware, inputs, 0, command(2)), (-40, 40))
                if pause == 'distance':
                    inputs['distance']['front_top'] = None
                else:
                    inputs['stamina'] = 0 if pause == 'zero_stamina' else None
                for now in range(50, 1050, 50):
                    speeds = requested_motor_at(firmware, inputs, now)
                self.assertEqual(speeds, (0, 0))
                inputs['stamina'] = 100
                inputs['distance']['front_top'] = 500
                self.assertEqual(requested_motor_at(firmware, inputs, 1050), (60, 60))

    def test_side_wall_hysteresis_preserves_state_inside_band(self):
        self.inputs['distance'] = {'front_top': 900, 'front_right': 100}
        self.post(command(2))
        for right, expected in (
            (140, 'FOLLOWING'), (250, 'FINDING_WALL'),
            (140, 'FINDING_WALL'), (120, 'FINDING_WALL'),
            (119, 'FOLLOWING'), (140, 'FOLLOWING'),
        ):
            with self.subTest(right=right, expected=expected):
                self.inputs['distance']['front_right'] = right
                self.assertEqual(self.tick()['status'], expected)

    def test_front_clearance_ends_blocked_turn_immediately(self):
        self.inputs['distance'] = {'front_top': 50, 'front_right': 100}
        self.post(command(2))

        def sample(front, ticks=1):
            self.inputs['distance']['front_top'] = front
            for _ in range(ticks):
                self.inputs['time_ms'] += 50
                self.inputs['vive']['front'][0] += 1
                result = self.firmware.step(self.inputs)
            return result['status']

        self.assertEqual(sample(50), 'PATH_BLOCKED')
        self.assertEqual(sample(199), 'PATH_BLOCKED')
        # No minimum turn time: exit as soon as the clear threshold is reached.
        self.assertEqual(sample(200), 'FOLLOWING')

    def test_wall_follow_stops_on_required_sensor_failure(self):
        self.inputs['distance'] = {'front_top': 900, 'front_right': 100}
        self.post(command(2))
        self.tick(ticks=8)
        fields = [(self.inputs['distance'], 'front_top'), (self.inputs['distance'], 'front_right'),
                  (self.inputs['vive'], 'front')]
        for container, key in fields:
            with self.subTest(sensor=key):
                original = container[key]
                container[key] = None
                self.tick()
                data = self.get()
                self.assertEqual(data['state']['status'], 'FOLLOWING')
                self.assertEqual(data['motor']['leftRequestedRPM'], 0)
                self.assertEqual(data['motor']['rightRequestedRPM'], 0)
                container[key] = original
                self.tick(ticks=8)
                data = self.get()
                self.assertEqual(data['state']['status'], 'FOLLOWING')
                self.assertEqual(data['motor']['leftRequestedRPM'], 60)

    def test_auto_goal_finds_beacon_and_chooses_nearest_matching_goal(self):
        self.inputs['distance']['cube_bay'] = 30
        for frequency, start, approach in [
            (25, (2050, 4500), [1591, 4427]),
            (25, (3500, 6850), [3759, 6613]),
            (662, (6950, 4500), [7409, 4573]),
            (662, (5500, 6850), [5241, 6613]),
        ]:
            with self.subTest(frequency=frequency, start=start):
                self.post(command(0))
                self.inputs['beacon'] = None
                self.inputs['vive'] = vive_at(*start, 0)
                waypoint = self.inputs['vive']['front']
                cmd = command(3, goal='auto')
                cmd['state']['args']['method'] = 'a*'
                for _ in range(10):
                    self.assertEqual(self.post(cmd)['status'], 'FINDING_BEACON')

                # Move the axle to the first search waypoint, then let the sweep see the beacon.
                self.inputs['vive'] = vive_at(*waypoint, 0)
                self.tick(ticks=60)
                self.inputs['beacon'] = {f'clamped_{frequency}hz': frequency}
                self.assertEqual(self.tick()['status'], 'FINDING_CUBE')
                self.inputs['beacon'] = None
                for _ in range(3):
                    self.assertEqual(self.post(cmd)['status'], 'NAVIGATING_TO_GOAL')
                self.assertEqual(self.get()['navigator']['goalPosXY'], approach)

    def test_auto_goal_keeps_beacon_color_until_vive_returns_for_naive_route(self):
        cmd = command(3, goal='auto')
        cmd['state']['args']['method'] = 'naive'
        self.inputs['vive'] = vive_at(5500, 6850, 0)
        waypoint = self.inputs['vive']['front']
        self.post(cmd)
        self.tick(ticks=9)
        self.inputs['vive'] = vive_at(*waypoint, 0)
        self.tick(ticks=60)

        self.inputs['vive']['front'] = None
        self.inputs['beacon'] = {'clamped_662hz': 662}
        self.assertEqual(self.tick()['status'], 'FINDING_BEACON')
        self.inputs['beacon'] = None
        self.inputs['vive'] = vive_at(*waypoint, 0)
        self.assertEqual(self.tick()['status'], 'FINDING_CUBE')

        # Blue high is the timed route that changes to 35/50 RPM after four seconds.
        now = self.inputs['time_ms'] + 50
        self.assertEqual(requested_motor_at(self.firmware, self.inputs, now, cmd), (50, 50))
        self.assertEqual(requested_motor_at(self.firmware, self.inputs, now + 4000, cmd), (35, 50))

    def test_find_beacon_uses_average_front_position_as_first_waypoint(self):
        def step(ms, cmd=None):
            self.inputs['time_ms'] = ms
            return self.firmware.step(self.inputs, 'POST' if cmd else '', json.dumps(cmd) if cmd else '')

        # Five samples at each location should put the waypoint halfway between them.
        self.inputs['vive'] = {'front': [2250, 2250], 'back': [2150, 2250], 'heading': 0}
        for ms in range(10, 60, 10):
            self.assertEqual(step(ms, command(4) if ms == 10 else None)['status'], 'CollectingLocationSamples')
        for _ in range(10):
            self.assertEqual(step(50)['status'], 'CollectingLocationSamples')
        self.inputs['vive']['readings_synced'] = False
        self.assertEqual(step(60)['status'], 'CollectingLocationSamples')
        self.inputs['vive'] = {'front': [2350, 2290], 'back': [2250, 2290], 'heading': 0}
        for ms in range(70, 110, 10):
            self.assertEqual(step(ms)['status'], 'CollectingLocationSamples')
        self.assertEqual(step(110)['status'], 'Navigating')

        self.inputs['vive']['front'] = [2450, 2350]
        step(120)
        data = json.loads(self.firmware.step(self.inputs, 'GET')['http_body'])
        self.assertEqual(data['navigator']['goalPosXY'], [2300, 2270])
        step(130, command(0))
        self.assertEqual(step(140, command(4))['status'], 'CollectingLocationSamples')

    def test_beacon_turn_interval_expires_during_stamina_pause(self):
        cmd = command(5)
        cmd['state']['args']['useViveData'] = True

        def wheels(ms, cmd=None):
            return requested_motor_at(self.firmware, self.inputs, ms, cmd)

        for ms in range(10, 100, 10):
            self.assertEqual(wheels(ms, cmd if ms == 10 else None), (0, 0))
        self.assertEqual(wheels(100), (0, 0))
        self.assertEqual(wheels(100), (-20, 20))
        self.inputs['stamina'] = 0
        self.assertEqual(wheels(200), (0, 0))
        self.assertEqual(wheels(600), (0, 0))
        self.inputs['stamina'] = 100
        for ms in range(610, 700, 10):
            self.assertEqual(wheels(ms), (0, 0))
        self.assertEqual(wheels(700), (0, 0))
        self.assertEqual(wheels(700), (-20, 20))
        self.assertEqual(wheels(1199), (-20, 20))
        self.assertEqual(wheels(1200), (0, 0))

    def test_beacon_turn_finishes_interval_with_receiver_missing(self):
        for sensor in ('front', 'back'):
            with self.subTest(sensor=sensor):
                firmware, inputs = Firmware(), readings()
                self.addCleanup(firmware.close)
                cmd = command(5)
                cmd['state']['args']['useViveData'] = True
                self.assertEqual(requested_motor_at(firmware, inputs, 10, cmd), (0, 0))
                for ms in range(20, 100, 10):
                    self.assertEqual(requested_motor_at(firmware, inputs, ms), (0, 0))
                self.assertEqual(requested_motor_at(firmware, inputs, 100), (0, 0))
                self.assertEqual(requested_motor_at(firmware, inputs, 100), (-20, 20))
                original = inputs['vive'][sensor]
                inputs['vive'][sensor] = None
                self.assertEqual(requested_motor_at(firmware, inputs, 101), (-20, 20))
                self.assertEqual(requested_motor_at(firmware, inputs, 599), (-20, 20))
                self.assertEqual(requested_motor_at(firmware, inputs, 600), (0, 0))
                self.assertEqual(requested_motor_at(firmware, inputs, 1100), (0, 0))
                inputs['vive'][sensor] = original
                for ms in range(1110, 1200, 10):
                    self.assertEqual(requested_motor_at(firmware, inputs, ms), (0, 0))
                self.assertEqual(requested_motor_at(firmware, inputs, 1200), (0, 0))
                self.assertEqual(requested_motor_at(firmware, inputs, 1200), (-20, 20))

    def test_autonomous_states_stop_on_entry_without_tracking(self):
        for state, expected in ((2, (60, 48)), (5, (-20, 20))):
            with self.subTest(state=state):
                firmware, inputs = Firmware(), readings()
                self.addCleanup(firmware.close)
                inputs['distance']['front_right'] = 300
                cmd = command(state)
                if state == 5:
                    cmd['state']['args']['useViveData'] = True
                front = inputs['vive']['front']
                inputs['vive']['front'] = None
                self.assertEqual(requested_motor_at(firmware, inputs, 0, cmd), (0, 0))
                inputs['vive']['front'] = front
                if state == 5:
                    for ms in range(10, 100, 10):
                        self.assertEqual(requested_motor_at(firmware, inputs, ms), (0, 0))
                    self.assertEqual(requested_motor_at(firmware, inputs, 100), (0, 0))
                self.assertEqual(requested_motor_at(firmware, inputs, 100), expected)
                self.assertEqual(requested_motor_at(firmware, inputs, 150, command(0, left=0, right=0)), (0, 0))
                inputs['vive']['front'] = None
                self.assertEqual(requested_motor_at(firmware, inputs, 200, cmd), (0, 0))

    def test_wall_follow_stops_when_blocked_turn_loses_front_reading(self):
        self.inputs['distance'] = {'front_top': 900, 'front_right': 300}
        self.assertEqual(requested_motor_at(self.firmware, self.inputs, 100, command(2)), (60, 48))
        self.inputs['distance']['front_top'] = 50
        self.assertEqual(requested_motor_at(self.firmware, self.inputs, 150), (-40, 40))
        self.inputs['distance']['front_top'] = None
        self.assertEqual(requested_motor_at(self.firmware, self.inputs, 200), (0, 0))

    def test_stall_reverse_turns_then_searches(self):
        for right, recovery in ((50, (-10, -20)), (100, (-20, -10)), (300, (-20, -10))):
            with self.subTest(right=right):
                firmware, inputs = Firmware(), readings()
                self.addCleanup(firmware.close)
                inputs['distance'] = {'front_top': 900, 'front_right': right}
                requested_motor_at(firmware, inputs, 0, command(2))
                for now in range(50, 1000, 50):
                    self.assertNotEqual(requested_motor_at(firmware, inputs, now), recovery)
                self.assertEqual(requested_motor_at(firmware, inputs, 1000), (0, 0))
                for now in range(1050, 4000, 50):
                    self.assertEqual(requested_motor_at(firmware, inputs, now), recovery)
                self.assertEqual(requested_motor_at(firmware, inputs, 4000), (60, 48))

    def test_moving_or_turning_does_not_trigger_position_stall(self):
        for turning in (False, True):
            firmware, inputs = Firmware(), readings()
            self.addCleanup(firmware.close)
            inputs['distance'] = {'front_top': 50 if turning else 900, 'front_right': 100}
            requested_motor_at(firmware, inputs, 0, command(2))
            for now in range(50, 6050, 50):
                if turning:
                    inputs['vive']['heading'] = (170 + now * .04 + 180) % 360 - 180
                else:
                    inputs['vive']['front'][0] += 3
                self.assertEqual(requested_motor_at(firmware, inputs, now),
                                 (-40, 40) if turning else (60, 60))

    def test_stalled_turn_recovers_in_opposite_direction(self):
        self.inputs['distance'] = {'front_top': 50, 'front_right': 100}
        requested_motor_at(self.firmware, self.inputs, 0, command(2))
        for now in range(50, 1000, 50):
            self.assertEqual(requested_motor_at(self.firmware, self.inputs, now), (-40, 40))
        self.assertEqual(requested_motor_at(self.firmware, self.inputs, 1000), (0, 0))
        for now in range(1050, 4000, 50):
            self.assertEqual(requested_motor_at(self.firmware, self.inputs, now), (40, -40))
        self.assertEqual(requested_motor_at(self.firmware, self.inputs, 4000), (60, 48))

    def test_small_heading_wrap_is_still_a_stalled_turn(self):
        self.inputs['distance'] = {'front_top': 50, 'front_right': 100}
        self.inputs['vive']['heading'] = 179
        requested_motor_at(self.firmware, self.inputs, 0, command(2))
        self.inputs['vive']['heading'] = -179
        for now in range(50, 1050, 50):
            speeds = requested_motor_at(self.firmware, self.inputs, now)
        self.assertEqual(speeds, (0, 0))
        self.assertEqual(requested_motor_at(self.firmware, self.inputs, 1050), (40, -40))

    def test_heading_loss_restarts_turn_progress_window(self):
        self.inputs['distance'] = {'front_top': 50, 'front_right': 100}
        requested_motor_at(self.firmware, self.inputs, 0, command(2))
        for now in range(50, 500, 50):
            requested_motor_at(self.firmware, self.inputs, now)
        self.inputs['vive']['heading'] = None
        for now in range(500, 2500, 50):
            self.assertEqual(requested_motor_at(self.firmware, self.inputs, now), (-40, 40))
        self.inputs['vive']['heading'] = 0
        for now in range(2500, 3500, 50):
            self.assertEqual(requested_motor_at(self.firmware, self.inputs, now), (-40, 40))
        self.assertEqual(requested_motor_at(self.firmware, self.inputs, 3500), (0, 0))
        self.assertEqual(requested_motor_at(self.firmware, self.inputs, 3550), (40, -40))

    def test_forward_to_turn_starts_new_progress_window(self):
        self.inputs['distance'] = {'front_top': 900, 'front_right': 100}
        requested_motor_at(self.firmware, self.inputs, 0, command(2))
        for now in range(50, 500, 50):
            requested_motor_at(self.firmware, self.inputs, now)
        self.inputs['distance']['front_top'] = 50
        for now in range(500, 1500, 50):
            self.assertEqual(requested_motor_at(self.firmware, self.inputs, now), (-40, 40))
        self.assertEqual(requested_motor_at(self.firmware, self.inputs, 1500), (0, 0))
        self.assertEqual(requested_motor_at(self.firmware, self.inputs, 1550), (40, -40))

    def test_stall_window_restarts_after_stamina_or_position_loss(self):
        for missing in ('position', 'stamina'):
            firmware, inputs = Firmware(), readings()
            self.addCleanup(firmware.close)
            inputs['distance'] = {'front_top': 900, 'front_right': 100}
            requested_motor_at(firmware, inputs, 0, command(2))
            for now in range(50, 500, 50):
                requested_motor_at(firmware, inputs, now)
            if missing == 'position':
                inputs['vive']['front'] = None
            else:
                inputs['stamina'] = 0
            for now in range(500, 2500, 50):
                self.assertNotEqual(requested_motor_at(firmware, inputs, now), (-20, -10))
            inputs['vive']['front'] = [2000, 2000]
            inputs['stamina'] = 100
            for now in range(2500, 3000, 50):
                self.assertEqual(requested_motor_at(firmware, inputs, now), (60, 60))

    def test_recovery_pauses_when_stamina_stops_motors(self):
        self.inputs['distance'] = {'front_top': 900, 'front_right': 100}
        requested_motor_at(self.firmware, self.inputs, 0, command(2))
        for now in range(50, 1100, 50):
            speeds = requested_motor_at(self.firmware, self.inputs, now)
        self.assertEqual(speeds, (-20, -10))
        self.inputs['stamina'] = 0
        for now in range(1100, 3100, 50):
            self.assertEqual(requested_motor_at(self.firmware, self.inputs, now), (0, 0))
        self.inputs['stamina'] = 100
        for now in range(3100, 6000, 50):
            self.assertEqual(requested_motor_at(self.firmware, self.inputs, now), (-20, -10))
        self.assertEqual(requested_motor_at(self.firmware, self.inputs, 6000), (60, 48))

    def test_close_obstacle_keeps_turning_until_front_clears(self):
        self.inputs['distance'] = {'front_top': 30, 'front_right': 50}
        self.post(command(2))
        for _ in range(240):
            self.inputs['vive']['heading'] = (self.inputs['vive']['heading'] + 1 + 180) % 360 - 180
            self.tick()
        data = self.get()
        self.assertEqual(data['state']['status'], 'PATH_BLOCKED')
        self.assertEqual((data['motor']['leftRequestedRPM'],
                          data['motor']['rightRequestedRPM']), (-40, 40))
        self.inputs['distance']['front_top'] = {'status': 'NoWallDetected'}
        self.tick(ticks=20)
        data = self.get()
        self.assertEqual(data['state']['status'], 'FOLLOWING')
        self.assertEqual((data['motor']['leftRequestedRPM'],
                          data['motor']['rightRequestedRPM']), (48, 60))

    def test_overspeed_wheel_brakes_instead_of_coasting(self):
        self.post(command(left=30, right=21))
        for tick in range(1, 81):
            self.inputs['time_ms'] += 50
            # Both wheels are externally rolling at 30 RPM, but right wants 21.
            self.inputs['encoder_counts'] = [round(tick*.05*30/60*451.74)]*2
            post = tick % 5 == 0
            result = self.firmware.step(self.inputs, 'POST' if post else '',
                json.dumps(command(left=30, right=21)) if post else '')
        self.assertEqual(result['right_duty'], 0)
        self.assertTrue(result['right_brake'])
        # Slowing below target must let PI power the wheel again.
        for tick in range(100):
            self.inputs['time_ms'] += 50
            result = self.firmware.step(self.inputs, 'POST', json.dumps(command(left=30, right=21)))
        self.assertGreater(result['right_duty'], 0)
        self.assertFalse(result['right_brake'])

    def test_startup_and_reversal_limit_speed_surge(self):
        # The same unloaded motor plant as the tracking test below. A 30 RPM
        # command must not produce the old 35%-duty startup surge.
        velocity = angle = 0.0
        for target in (30, -30):
            speeds = []
            for tick in range(2000):
                self.inputs['time_ms'] += 2
                self.inputs['encoder_counts'] = [int(angle/(2*math.pi)*451.74)]*2
                post = tick % 50 == 0
                result = self.firmware.step(self.inputs, 'POST' if post else '',
                    json.dumps(command(left=target, right=target)) if post else '')
                duty = result['left_duty']
                torque = .196*(duty-velocity/(220*math.pi/30)) if duty or result['left_brake'] else 0
                velocity += torque*.002/(.05*.035**2/2)
                angle += abs(velocity)*.002
                speeds.append(velocity*30/math.pi)
            self.assertLess(max(abs(rpm) for rpm in speeds), 45)
            self.assertLess(sum(abs(rpm-target) for rpm in speeds[-250:])/250, 2)

    def test_low_speed_closed_loop_and_stop_brake(self):
        # Drive the real PWM/encoder loop with an unloaded DC motor plant.
        velocity = angle = 0.0
        for target in (7, 10, 21, 30, 100):
            errors = []
            for tick in range(6000):
                self.inputs['time_ms'] += 2
                self.inputs['encoder_counts'] = [int(angle/(2*math.pi)*451.74)]*2
                post = tick % 100 == 0
                result = self.firmware.step(self.inputs, 'POST' if post else '',
                    json.dumps(command(left=target, right=target)) if post else '')
                duty = result['left_duty']
                torque = .196*(duty-velocity/(220*math.pi/30)) if duty or result['left_brake'] else 0
                velocity += torque*.002/(.05*.035**2/2)
                angle += abs(velocity)*.002
                if tick >= 5000:
                    errors.append(abs(velocity*30/math.pi-target))
            self.assertLess(sum(errors)/len(errors), 2, target)
        self.post(command(left=0, right=0))
        result = self.tick(ticks=5)
        self.assertTrue(result['left_brake'])
        self.assertTrue(result['right_brake'])
        self.assertEqual(result['left_duty'], 0)

    def test_wall_follow_no_return_is_valid_but_failure_eventually_stops(self):
        self.inputs['distance'] = {'front_top': {'status': 'NoWallDetected'},
                                   'front_right': {'status': 'NoWallDetected'}}
        self.post(command(2))
        self.tick(ticks=8)
        data = self.get()
        self.assertEqual(data['motor']['leftRequestedRPM'], 60)
        self.assertEqual(data['motor']['rightRequestedRPM'], 48)
        self.assertEqual(data['distance'], {'front_bottom': None, 'front_right': None, 'front_top': None, 'back_right': None})
        for side in ('front_top', 'front_right'):
            self.inputs['distance'][side] = None
            self.tick(ticks=8)
            data = self.get()
            self.assertEqual(data['motor']['leftRequestedRPM'], 60)
            self.assertEqual(data['motor']['rightRequestedRPM'], 48)
            self.tick(ticks=50)
            data = self.get()
            self.assertEqual(data['motor']['leftRequestedRPM'], 0)
            self.assertEqual(data['motor']['rightRequestedRPM'], 0)
            self.inputs['distance'][side] = {'status': 'NoWallDetected'}
            self.tick()

    def test_manual_pi_encoder_watchdog_and_arms(self):
        self.post(command(left=150, right=20))
        result = self.tick(ticks=5)
        self.assertGreater(result['left_duty'], 0)
        self.inputs['encoder_counts'] = [20, 10]
        self.tick(ticks=5)
        data = self.get()
        self.assertEqual(data['motor']['leftRequestedRPM'], 100)
        self.assertGreater(data['motor']['leftObservedRPM'], 0)
        self.assertEqual(data['motor']['leftEncoderCount'], 20)
        self.assertEqual(data['arms']['swing']['requestedAngleDegrees'], 60)
        self.assertEqual(data['distance'], {'front_bottom': 321, 'front_right': 150, 'front_top': 321, 'back_right': None})
        self.tick(ticks=50)
        self.assertEqual(self.get()['motor']['leftRequestedRPM'], 0)
        self.assertEqual(self.tick()['left_duty'], 0)

    def test_independent_servo_outputs_follow_firmware(self):
        cmd = command(left=0, right=0)
        cmd['arms']['scoop'] = {'angleDegrees': 150}
        self.post(cmd)
        self.assertEqual(self.tick(ticks=3)['servo_degrees'], {'swing': 60, 'scoop': 150})
        cmd['arms'] = {'swing': {'angleDegrees': 25}, 'scoop': {'angleDegrees': 150}}
        self.post(cmd)
        self.assertEqual(self.tick(ticks=3)['servo_degrees'], {'swing': 25, 'scoop': 150})

    def test_state_entry_tucks_both_arms(self):
        for state in (1, 2, 3, 4, 5, 6):
            with self.subTest(state=state):
                manual = command(0, left=0, right=0)
                manual['arms'] = {'swing': {'angleDegrees': 120},
                                  'scoop': {'angleDegrees': 150}}
                self.post(manual)
                self.assertEqual(self.tick()['servo_degrees'], {'swing': 120, 'scoop': 150})
                self.post(command(state, goal=[2250,2650]))
                self.assertEqual(self.tick()['servo_degrees'], {'swing': 0, 'scoop': 0})

    def test_removed_state_is_rejected(self):
        response = self.tick('POST', command(7))
        self.assertEqual(response['http_status'], 400)
        self.assertEqual(self.get()['state']['current_state_idx'], 0)

    def test_wall_follow_pauses_until_stamina_returns(self):
        self.inputs['distance']['front_right'] = 100
        self.post(command(2))
        for time_ms, stamina in [(100, 100), (200, 0), (300, None), (400, 100)]:
            self.inputs['stamina'] = stamina
            wheels = requested_motor_at(self.firmware, self.inputs, time_ms)
            if stamina:
                self.assertGreater(min(wheels), 0)
            else:
                self.assertEqual(wheels, (0, 0))

    def test_cube_search_rejects_sills_and_distinguishes_found_from_captured(self):
        self.inputs['distance'].update(front_bottom=180, front_top={'status': 'NoWallDetected'})
        for x, y, heading in [(7430, 4796, 0), (1570, 4204, 180)]:
            self.inputs['vive'] = vive_at(x, y, heading)
            self.assertEqual(self.post(command(6))['status'], 'COLLECTING_LOCATION_SAMPLES')
        self.inputs['vive'] = vive_at(4500, 4500, 0)
        for top in [None, 200]:
            self.inputs['distance']['front_top'] = top
            self.assertEqual(self.tick()['status'], 'COLLECTING_LOCATION_SAMPLES')
        self.inputs['distance']['front_top'] = 400
        self.assertEqual(self.tick()['status'], 'FOUND')
        self.assertEqual(self.get()['state']['current_state_idx'], 6)
        self.inputs['distance']['cube_bay'] = 40
        self.assertEqual(self.tick()['status'], 'CAPTURED')
        self.assertEqual(self.get()['state']['current_state_idx'], 6)

    def test_cube_search_aligns_then_drives_until_capture(self):
        self.inputs['vive'] = vive_at(4500, 4500, 0)
        self.inputs['distance'].update(front_bottom=180, front_top=400, cube_bay=100)
        self.assertEqual(self.post(command(6))['status'], 'FOUND')
        for time_ms in range(25, 70, 5):
            self.assertEqual(requested_motor_at(self.firmware, self.inputs, time_ms), (0, 0))
        self.assertEqual(requested_motor_at(self.firmware, self.inputs, 100), (12, -12))
        # Keep the saved plan when the offset ray loses the cube during the turn.
        self.inputs['distance']['front_bottom'] = None
        self.assertEqual(requested_motor_at(self.firmware, self.inputs, 200), (12, -12))
        self.assertEqual(requested_motor_at(self.firmware, self.inputs, 500), (25, 25))
        self.inputs['distance']['cube_bay'] = None
        self.assertEqual(requested_motor_at(self.firmware, self.inputs, 600), (0, 0))
        self.inputs['distance']['cube_bay'] = 100
        self.inputs['vive']['readings_synced'] = False
        self.assertEqual(requested_motor_at(self.firmware, self.inputs, 700), (0, 0))
        self.inputs['vive']['readings_synced'] = True
        self.inputs['stamina'] = 0
        self.assertEqual(requested_motor_at(self.firmware, self.inputs, 750), (0, 0))
        self.inputs['stamina'] = 100
        self.inputs['distance']['cube_bay'] = 40
        self.assertEqual(requested_motor_at(self.firmware, self.inputs, 800), (0, 0))
        self.assertEqual(self.tick()['status'], 'CAPTURED')

    def test_cube_search_turn_duration_depends_on_cube_range(self):
        for cube_range, expected in [(100, (12, -12)), (400, (25, 25))]:
            with self.subTest(cube_range=cube_range):
                self.post(command(0))
                self.inputs['vive'] = vive_at(4500, 4500, 0)
                self.inputs['distance'].update(front_bottom=cube_range,
                    front_top={'status': 'NoWallDetected'}, cube_bay=100)
                self.post(command(6))
                start = self.inputs['time_ms']
                for sample in range(1, 10):
                    self.assertEqual(requested_motor_at(self.firmware, self.inputs,
                        start + sample * 5), (0, 0))
                self.assertEqual(requested_motor_at(self.firmware, self.inputs,
                    start + 50), (12, -12))
                # A nearby cube requires a larger correction than a distant cube.
                self.assertEqual(requested_motor_at(self.firmware, self.inputs,
                    start + 350), expected)

    def test_cube_search_turn_timer_pauses_with_stamina(self):
        self.inputs['vive'] = vive_at(4500, 4500, 0)
        self.inputs['distance'].update(front_bottom=180, front_top=400, cube_bay=100)
        self.post(command(6))
        for time_ms in range(25, 75, 5):
            requested_motor_at(self.firmware, self.inputs, time_ms)
        self.inputs['stamina'] = 0
        self.assertEqual(requested_motor_at(self.firmware, self.inputs, 170), (0, 0))
        self.assertEqual(requested_motor_at(self.firmware, self.inputs, 1170), (0, 0))
        self.inputs['stamina'] = 100
        self.assertEqual(requested_motor_at(self.firmware, self.inputs, 1270), (12, -12))
        self.assertEqual(requested_motor_at(self.firmware, self.inputs, 1570), (25, 25))

    def test_cube_search_stops_at_calculated_pickup_distance(self):
        self.inputs['vive'] = vive_at(4500, 4500, 0)
        self.inputs['distance'].update(front_bottom=180, front_top=400, cube_bay=100)
        self.post(command(6))
        for time_ms in range(25, 75, 5):
            requested_motor_at(self.firmware, self.inputs, time_ms)
        self.inputs['distance']['front_bottom'] = None
        self.assertEqual(requested_motor_at(self.firmware, self.inputs, 200), (12, -12))
        self.assertEqual(requested_motor_at(self.firmware, self.inputs, 500), (25, 25))
        # The turn and drive together take about 2.93 seconds from planning.
        self.assertEqual(requested_motor_at(self.firmware, self.inputs, 2900), (25, 25))
        self.assertEqual(requested_motor_at(self.firmware, self.inputs, 3100), (0, 0))
        self.assertEqual(self.tick()['status'], 'COLLECTING_LOCATION_SAMPLES')

    def test_cube_search_drive_timer_pauses_with_stamina(self):
        self.inputs['vive'] = vive_at(4500, 4500, 0)
        self.inputs['distance'].update(front_bottom=180, front_top=400, cube_bay=100)
        self.post(command(6))
        for time_ms in range(25, 75, 5):
            requested_motor_at(self.firmware, self.inputs, time_ms)
        self.inputs['distance']['front_bottom'] = None
        self.assertEqual(requested_motor_at(self.firmware, self.inputs, 500), (25, 25))
        self.inputs['stamina'] = 0
        self.assertEqual(requested_motor_at(self.firmware, self.inputs, 600), (0, 0))
        self.assertEqual(requested_motor_at(self.firmware, self.inputs, 1600), (0, 0))
        self.inputs['stamina'] = 100
        self.assertEqual(requested_motor_at(self.firmware, self.inputs, 1700), (25, 25))
        self.assertEqual(requested_motor_at(self.firmware, self.inputs, 4000), (25, 25))
        self.assertEqual(requested_motor_at(self.firmware, self.inputs, 4300), (0, 0))
        self.assertEqual(self.tick()['status'], 'COLLECTING_LOCATION_SAMPLES')

    def test_cube_search_restarts_on_confirmed_capture_loss(self):
        for empty in [100, {'status': 'NoWallDetected'}]:
            with self.subTest(empty=empty):
                self.inputs['distance']['cube_bay'] = 40
                self.assertEqual(self.post(command(6))['status'], 'CAPTURED')
                self.inputs['distance']['cube_bay'] = None
                self.assertEqual(self.tick()['status'], 'CAPTURED')
                self.inputs['distance']['cube_bay'] = empty
                self.assertEqual(self.tick()['status'], 'COLLECTING_LOCATION_SAMPLES')
                self.assertEqual(self.get()['state']['current_state_idx'], 6)

    def test_cube_search_retries_when_approach_times_out(self):
        self.inputs['vive'] = vive_at(4500, 4500, 179)
        self.inputs['distance'].update(front_bottom=180, front_top=400, cube_bay=100)
        self.assertEqual(self.post(command(6))['status'], 'FOUND')
        for time_ms in range(25, 70, 5):
            self.assertEqual(requested_motor_at(self.firmware, self.inputs, time_ms), (0, 0))
        self.assertEqual(requested_motor_at(self.firmware, self.inputs, 100), (12, -12))
        self.inputs['distance']['front_bottom'] = None
        self.assertEqual(requested_motor_at(self.firmware, self.inputs, 10100), (0, 0))
        self.assertEqual(self.tick()['status'], 'COLLECTING_LOCATION_SAMPLES')

    def test_cube_search_stops_mid_turn_for_a_bottom_only_detection(self):
        self.inputs['vive'] = vive_at(4500, 4500, 0)
        self.post(command(6))
        for _ in range(80):
            if self.tick()['status'] == 'ROTATING':
                break
        else:
            self.fail('Cube search never started its first turn')
        now = self.inputs['time_ms']
        self.assertEqual(requested_motor_at(self.firmware, self.inputs, now + 50), (-20, 20))
        self.inputs['distance'].update(front_bottom=180, front_top={'status': 'NoWallDetected'})
        self.inputs['vive']['readings_synced'] = False
        self.assertEqual(self.tick()['status'], 'ROTATING')
        self.inputs['vive']['readings_synced'] = True
        self.assertEqual(requested_motor_at(self.firmware, self.inputs, now + 100), (0, 0))
        self.assertEqual(self.tick()['status'], 'FOUND')

    def test_cube_search_samples_and_sweeps_each_waypoint(self):
        self.inputs['vive']['readings_synced'] = False
        self.assertEqual(self.post(command(6))['status'], 'COLLECTING_LOCATION_SAMPLES')
        for index, (x, y) in enumerate([(3050, 4250), (4500, 4500), (1900, 2100), (7100, 2100),
                                        (7100, 6900), (1900, 6900)]):
            self.inputs['vive'] = vive_at(x, y, 0)
            if index > 0:
                for _ in range(80):
                    if self.tick()['status'] == 'COLLECTING_LOCATION_SAMPLES':
                        break
                else:
                    self.fail('Navigation never reached the cube-search waypoint')
            for heading in (0, 95, 190, 285, 380):
                self.inputs['vive'] = vive_at(x, y, heading)
                for _ in range(9):
                    self.assertEqual(self.tick()['status'], 'COLLECTING_LOCATION_SAMPLES')
                status = self.tick()['status']
                if heading == 380:
                    self.assertEqual(status, 'NO_CUBE_FOUND' if index == 5 else 'SEARCHING')
                    break
                self.assertEqual(status, 'ROTATING')
                for stamina in (0, None, 100):
                    self.inputs['stamina'] = stamina
                    wheels = requested_motor_at(self.firmware, self.inputs, self.inputs['time_ms'] + 50)
                    self.assertEqual(wheels, (-20, 20) if stamina else (0, 0))
                self.inputs['time_ms'] += 500
                self.assertEqual(self.tick()['status'], 'COLLECTING_LOCATION_SAMPLES')
        self.assertEqual(self.get()['state']['current_state_idx'], 0)

    def test_find_cube_starts_stopped_while_sampling_initial_pose(self):
        self.assertEqual(requested_motor_at(self.firmware, self.inputs, 100,
                                          command(0, left=30, right=30)), (30, 30))
        self.assertEqual(requested_motor_at(self.firmware, self.inputs, 150, command(6)), (0, 0))
        data = self.get()
        self.assertEqual(data['state']['current_state_name'], 'STATE_AUTONOMOUS_FIND_CUBE')
        self.assertEqual(data['state']['status'], 'COLLECTING_LOCATION_SAMPLES')

    def test_all_states_use_real_status_and_navigation_path(self):
        self.inputs['distance']['front_right'] = 100
        for state in (2, 3, 0):
            self.post(command(state))
            data = self.get()
            self.assertEqual(data['state']['current_state_idx'], state)
            if state == 2:
                self.assertEqual(data['state']['status'], 'FOLLOWING')
            elif state == 3:
                self.assertEqual(data['state']['status'], 'FINDING_CUBE')
                self.assertEqual(data['motor']['leftRequestedRPM'], 0)
                self.assertEqual(data['motor']['rightRequestedRPM'], 0)
        self.inputs['vive'] = {'front': [2250, 2250], 'back': [2150, 2250], 'heading': 0}
        self.post(command(1, goal=[2250, 2650]))
        self.tick(ticks=25)
        data = self.get()
        self.assertEqual(data['state']['current_state_idx'], 1)
        self.assertEqual(data['navigator']['mode_name'], 'FollowingPath')
        self.assertGreater(len(data['navigator']['path']), 1)
        self.assertGreater(abs(data['motor']['leftRequestedRPM']) +
                           abs(data['motor']['rightRequestedRPM']), 0)
        self.post(command(4))
        self.tick(ticks=30)
        self.assertEqual(self.get()['state']['status'], 'Sweeping')
        for frequency in (25, 662):
            self.inputs['beacon'] = None
            self.post(command(5))
            self.assertEqual(self.get()['state']['status'], 'Rotating')
            self.inputs['beacon'] = {f'raw_{frequency}hz': frequency, f'clamped_{frequency}hz': frequency}
            self.tick()
            data = self.get()
            self.assertEqual(data['state']['current_state_idx'], 0)
            self.assertEqual(data['state']['previous_state_idx'], 5)
            self.assertEqual(data['state']['status'], 'BeaconFound')

    def test_default_spawn_can_plan_into_connected_field(self):
        config = json.loads((ROOT/'config/robot.json').read_text())
        x,y,_ = config['assumed']['spawn']
        self.inputs['vive'] = vive_reading(x, y, 0)
        self.post(command(1, goal=[2250,4050]))
        self.tick(ticks=30)
        data = self.get()
        self.assertEqual(data['state']['current_state_idx'], 1)
        self.assertEqual(data['navigator']['mode_name'], 'FollowingPath')
        self.assertGreater(len(data['navigator']['path']), 2)
        result = self.firmware.step(self.inputs)
        self.assertEqual(len(result['navigation']['points']), len(data['navigator']['path']))
        # The route starts at the center of the grid cell containing the axle.
        start_cell = [(coord - 1000) // 200 for coord in [4500+x*7000/3.6576, 4500+y*7000/1.524]]
        self.assertEqual(data['navigator']['startCellXY'], start_cell)
        self.assertEqual(result['navigation']['points'][0], [1100 + 200*i for i in start_cell])

    def test_no_path_stays_in_navigation_and_new_goal_recovers(self):
        self.inputs['vive'] = {'front': [2250,2250], 'back': [2150,2250], 'heading': 0}
        self.post(command(1, goal=[4500,2983]))  # Fixed beacon.
        for _ in range(3):
            self.tick(ticks=100)
            data = self.get()
            self.assertEqual(data['state']['current_state_idx'], 1)
            self.assertEqual(data['navigator']['mode_name'], 'NoPathFound')
            self.assertEqual((data['motor']['leftRequestedRPM'],
                              data['motor']['rightRequestedRPM']), (0, 0))
            self.assertEqual(self.firmware.step(self.inputs)['navigation']['points'], [])
        self.post(command(1, goal=[2250,2650]))
        self.tick(ticks=30)
        self.assertEqual(self.get()['navigator']['mode_name'], 'FollowingPath')

    def test_stamina_and_invalid_sensor_readings(self):
        self.post(command())
        self.tick(ticks=5)
        self.inputs['stamina'] = 0
        self.inputs['distance']['front_right'] = None
        self.tick(ticks=5)
        data = self.get()
        self.assertEqual(data['motor']['leftRequestedRPM'], 0)
        self.assertFalse(data['tophat']['is_mobile'])
        self.assertIsNone(data['distance']['front_right'])

    def test_goal_argument_types(self):
        for state, goal, expected in [
            (3, 'high', 202), (3, [2500, 3000], 202), (3, None, 202),
            (3, True, 400), (3, [999, 3000], 400),
            (1, 'high', 400), (1, None, 400), (1, [2500, 3000], 202),
        ]:
            with self.subTest(state=state, goal=goal):
                self.assertEqual(self.tick('POST', command(state, goal=goal))['http_status'], expected)

    def test_autonomous_goal_method(self):
        for method, expected in [('naive', 202), ('a*', 202), ('A*', 400), (None, 400), (1, 400)]:
            with self.subTest(method=method):
                cmd = command(3, goal='auto')
                cmd['state']['args']['method'] = method
                self.assertEqual(self.tick('POST', cmd)['http_status'], expected)

    def test_original_http_validation_is_atomic(self):
        self.post(command())
        for mutate in [lambda c: c['motor'].update(leftRPM='invalid'),
                       lambda c: c['arms']['swing'].update(angleDegrees=181),
                       lambda c: c['arms'].pop('swing'),
                       lambda c: c['arms'].pop('scoop'),
                       lambda c: c['arms']['scoop'].clear(),
                       lambda c: c['state'].update(args=[]),
                       lambda c: c['state'].update(args={'goal': [1, 2]}),
                       lambda c: c['state'].update(requested_state_idx=99),
                       lambda c: c['state'].update(requested_state_idx=1)]:
            bad = command(left=80)
            mutate(bad)
            response = self.tick('POST', bad)
            self.assertEqual(response['http_status'], 400)
            data = self.get()
            self.assertEqual(data['state']['current_state_idx'], 0)
            self.assertEqual(data['motor']['leftRequestedRPM'], 40)
        self.assertEqual(self.firmware.step(self.inputs, 'POST', '{broken')['http_status'], 400)


class WebotsAdapterTests(unittest.TestCase):
    def test_heading_uses_the_same_vive_frame_as_firmware(self):
        # Equal physical X/Y displacement scales to a 1:2.4 Vive displacement.
        self.assertAlmostEqual(vive_heading([3100, 3240], [3000, 3000]),
                               math.degrees(math.atan2(2.4, 1)))
        self.assertAlmostEqual(vive_heading([2900, 2760], [3000, 3000]),
                               math.degrees(math.atan2(-2.4, -1)))
        self.assertIsNone(vive_heading([3000, 3000], [3000, 3000]))

    def test_distance_sample_boundaries(self):
        spec = importlib.util.spec_from_file_location('distance_adapter', ROOT/'controllers/robot_io/robot_io.py')
        module = importlib.util.module_from_spec(spec)
        with patch.dict(sys.modules, {'controller': SimpleNamespace(Supervisor=None)}):
            spec.loader.exec_module(module)
        for value in (2000, 2500):
            self.assertEqual(module.distance_sample(value, 2000), {'status': 'NoWallDetected'})
        self.assertEqual(module.distance_sample(1999, 2000), 1999)
        self.assertEqual(module.distance_sample(0, 2000), 0)
        for value in (-1, float('nan'), float('inf')):
            self.assertIsNone(module.distance_sample(value, 2000))

    def test_world_timestep_keeps_unloaded_motor_plant_stable(self):
        # A wheel can lose ground contact. At the old 16 ms step, explicit
        # back-EMF feedback alternated torque signs and ran away even at low PWM.
        config = json.loads((ROOT/'config/robot.json').read_text())
        world = (ROOT.parent/'world/worlds/full_game_map.wbt').read_text()
        dt = float(re.search(r'basicTimeStep\s+(\d+(?:\.\d+)?)', world)[1])/1000
        inertia = config['assumed']['wheel_mass']*config['documented']['wheel_radius']**2/2
        free_speed = config['assumed']['motor_free_speed_rpm']*math.pi/30
        stall = config['assumed']['motor_max_torque']
        spec = importlib.util.spec_from_file_location('robot_io_plant', ROOT/'controllers/robot_io/robot_io.py')
        module = importlib.util.module_from_spec(spec)
        with patch.dict(sys.modules, {'controller': SimpleNamespace(Supervisor=None)}):
            spec.loader.exec_module(module)
        for duty in (.15, .35, 1, -.35):
            velocity = 0
            target = duty*free_speed
            for _ in range(100):
                velocity += module.motor_torque(duty, velocity, stall, free_speed)*dt/inertia
                self.assertGreaterEqual(velocity*target, 0)
                self.assertLessEqual(abs(velocity), abs(target)+1e-9)
            self.assertAlmostEqual(velocity, target, places=6)

    def test_controller_executes_shared_firmware_and_applies_torque(self):
        class Device:
            def __init__(self, name):
                self.name, self.angle, self.torque = name, 0, 0
                self.history = []
            def enable(self, period):
                pass
            def getQueueLength(self):
                return 0
            def setPosition(self, position):
                self.angle = position
            def setTorque(self, torque):
                self.torque = torque
                self.history.append(torque)
            def getValue(self):
                return 300 if self.name in ('front bottom', 'front top', 'front right', 'back right', 'cube bay') else self.angle
            def getValues(self):
                return [-1.1, -.5, 0]
            def getRollPitchYaw(self):
                return [0, 0, 0]
        class Robot:
            def __init__(self):
                self.devices, self.tick = {}, 0
            def getDevice(self, name):
                return self.devices.setdefault(name, Device(name))
            def getBasicTimeStep(self):
                return 16
            def getTime(self):
                return self.tick*.016
            def step(self, step):
                self.tick += 1
                for side in ('left', 'right'):
                    self.devices[side+'_encoder'].angle += self.devices[side+'_motor'].torque*.01
                return -1 if self.tick > 30 else 0
        robot = Robot()
        requests = [{'method': 'POST', 'body': json.dumps(command(5))},
                    {'method': 'GET', 'body': ''}]
        responses = []
        class Mailbox:
            def take(self):
                return requests.pop(0) if requests else None
            def complete(self, request, result):
                responses.append(result)
        spec = importlib.util.spec_from_file_location('robot_io_integration', ROOT/'controllers/robot_io/robot_io.py')
        module = importlib.util.module_from_spec(spec)
        with patch.dict(sys.modules, {'controller': SimpleNamespace(Supervisor=lambda: robot)}):
            spec.loader.exec_module(module)
        def server(exchange, dashboard, port):
            self.assertTrue((dashboard/'index.html').is_file())
            return SimpleNamespace(server_port=8080, shutdown=lambda: None, server_close=lambda: None)
        with patch.object(module, 'start_server', side_effect=server), patch.object(module, 'Exchange', Mailbox), patch.object(module, 'PathOverlay'):
            module.main()
        self.assertEqual(responses[0][0], 202)
        self.assertEqual(json.loads(responses[1][1])['state']['current_state_idx'], 5)
        self.assertLess(min(robot.devices['left_motor'].history), 0)
        self.assertGreater(max(robot.devices['right_motor'].history), 0)
        self.assertEqual(robot.devices['left_motor'].history[-1], 0)
        self.assertAlmostEqual(robot.devices['scoop_servo'].angle, 0)
        self.assertAlmostEqual(robot.devices['swing_servo'].angle, 0)


class HttpTests(unittest.TestCase):
    def test_http_routes_into_firmware(self):
        firmware, inputs, exchange = Firmware(), readings(), Exchange()
        inputs['distance']['front_right'] = 100
        self.addCleanup(firmware.close)
        done = threading.Event()
        def loop():
            while not done.is_set():
                request = exchange.take()
                inputs['time_ms'] += 16
                result = firmware.step(inputs, request['method'] if request else '', request['body'] if request else '')
                if request:
                    exchange.complete(request, (result['http_status'], result['http_body']))
                time.sleep(.002)
        worker = threading.Thread(target=loop)
        server = start_server(exchange, ROOT.parents[1]/'src/desktop_controller', 0)
        worker.start()
        url = f'http://127.0.0.1:{server.server_port}'
        try:
            with urlopen(url) as response:
                self.assertEqual(response.url, url+'/?sim=1')
                self.assertIn(b'simulator_notice', response.read())
            with urlopen(Request(url+'/state', data=json.dumps(command(2)).encode())) as response:
                self.assertEqual(response.status, 202)
            with urlopen(url+'/state') as response:
                data = json.load(response)
                self.assertEqual(data['state']['current_state_idx'], 2)
                self.assertEqual(data['state']['status'], 'FOLLOWING')
            with self.assertRaises(HTTPError) as error:
                urlopen(Request(url+'/state', data=b'{broken'))
            self.assertEqual(error.exception.code, 400)
        finally:
            done.set(); worker.join()
            server.shutdown(); server.server_close()

    def test_paused_request_is_cancelled_before_resume(self):
        exchange = Exchange(timeout=.01)
        self.assertEqual(exchange.transact('POST', json.dumps(command()))[0], 503)
        self.assertIsNone(exchange.take())


if __name__ == '__main__':
    unittest.main()
