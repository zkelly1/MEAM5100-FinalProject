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
from native import Firmware
from dashboard_bridge import Exchange, start_server


def command(state=0, left=40, right=20, goal=None):
    return {'state': {'requested_state_idx': state}, 'motor': {'leftRPM': left, 'rightRPM': right},
            'arms': {'swing': {'angleDegrees': 60}, 'scoop': {}},
            'vive': {'goal': goal}, 'metadata': {'timestamp': 12}}


def readings():
    return {'time_ms': 0, 'encoder_counts': [0, 0], 'stamina': 100, 'beacon': None,
            'vive': {'front': [2000, 2000], 'back': [1900, 2000], 'heading': 0},
            'distance': {'front': 321, 'right': 150}}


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

    def test_wall_follow_resets_when_reentering_from_manual(self):
        self.inputs['distance'] = {'front': 900, 'right': 150}
        self.post(command(2))
        self.tick(ticks=140)
        self.assertEqual(self.get()['state']['status'], 'STUCK')
        self.post(command(0, left=0, right=0))
        self.tick(ticks=150)
        self.post(command(2))
        self.tick(ticks=8)
        data = self.get()
        self.assertEqual(data['state']['status'], 'FOLLOWING')
        self.assertEqual(data['motor']['leftRequestedRPM'], 30)

    def test_blocked_turn_timer_pauses_with_unready_sensors_or_zero_stamina(self):
        for pause in ('distance', 'invalid_stamina', 'zero_stamina'):
            with self.subTest(pause=pause):
                firmware = Firmware()
                self.addCleanup(firmware.close)
                inputs = readings()
                inputs['distance'] = {'front': 100, 'right': 150}
                firmware.step(inputs, 'POST', json.dumps(command(2)))
                def tick(count):
                    for _ in range(count):
                        inputs['time_ms'] += 50
                        inputs['vive']['front'][0] += 1
                        result = firmware.step(inputs, 'GET')
                    return json.loads(result['http_body'])
                tick(3)
                if pause == 'distance':
                    inputs['distance']['front'] = None
                else:
                    inputs['stamina'] = 0 if pause == 'zero_stamina' else None
                data = tick(20)
                self.assertEqual(data['motor']['leftRequestedRPM'], 0)
                inputs['stamina'] = 100
                inputs['distance']['front'] = 500
                self.assertEqual(tick(1)['state']['status'], 'PATH_BLOCKED')
                self.assertEqual(tick(8)['state']['status'], 'PATH_BLOCKED')
                self.assertEqual(tick(10)['state']['status'], 'FOLLOWING')

    def test_wall_follow_waits_for_all_required_sensors(self):
        self.inputs['distance'] = {'front': 900, 'right': 150}
        self.post(command(2))
        self.tick(ticks=8)
        fields = [(self.inputs['distance'], 'front'), (self.inputs['distance'], 'right'),
                  (self.inputs['vive'], 'front'), (self.inputs, 'stamina')]
        for container, key in fields:
            with self.subTest(sensor=key):
                original = container[key]
                container[key] = None
                self.tick(ticks=150)
                data = self.get()
                self.assertEqual(data['state']['status'], 'FOLLOWING')
                self.assertEqual(data['motor']['leftRequestedRPM'], 0)
                self.assertEqual(data['motor']['rightRequestedRPM'], 0)
                container[key] = original
                self.tick(ticks=8)
                data = self.get()
                self.assertEqual(data['state']['status'], 'FOLLOWING')
                self.assertEqual(data['motor']['leftRequestedRPM'], 30)

    def test_leaving_stuck_starts_a_full_new_movement_interval(self):
        self.inputs['distance'] = {'front': 900, 'right': 400}
        self.post(command(2))
        self.tick(ticks=140)
        self.assertEqual(self.get()['state']['status'], 'STUCK')
        self.inputs['vive']['front'][0] -= 40
        for _ in range(130):
            if self.tick()['status'] == 'FINDING_WALL':
                break
        else:
            self.fail('Recovery did not return to FINDING_WALL')
        # No further movement, but we must wait a new two-second interval.
        self.assertEqual(self.get()['state']['status'], 'FINDING_WALL')
        self.tick(ticks=100)
        self.assertEqual(self.get()['state']['status'], 'FINDING_WALL')
        self.tick(ticks=35)
        self.assertEqual(self.get()['state']['status'], 'STUCK')

    def test_stuck_waits_for_stamina_and_actual_movement(self):
        self.inputs['distance'] = {'front': 900, 'right': 150}
        self.post(command(2))
        self.inputs['stamina'] = 0
        self.tick(ticks=300)
        data = self.get()
        self.assertEqual(data['state']['status'], 'STUCK')
        self.assertEqual(data['motor']['leftRequestedRPM'], 0)
        self.inputs['stamina'] = 100
        self.tick(ticks=140)
        data = self.get()
        self.assertEqual(data['state']['status'], 'STUCK')
        self.assertEqual(data['motor']['leftRequestedRPM'], -21)
        self.assertEqual(data['motor']['rightRequestedRPM'], -21)
        self.inputs['vive']['front'][0] -= 40
        self.inputs['distance']['front'] = 100
        self.tick(ticks=130)
        self.assertEqual(self.get()['state']['status'], 'PATH_BLOCKED')

    def test_stall_poll_uses_new_position_each_interval(self):
        self.inputs['distance'] = {'front': 900, 'right': 150}
        self.post(command(2))
        for _ in range(3):
            for _ in range(130):
                self.inputs['vive']['front'][0] += 1
                self.tick()
            self.assertEqual(self.get()['state']['status'], 'FOLLOWING')
        self.tick(ticks=130)
        self.assertEqual(self.get()['state']['status'], 'STUCK')

    def test_vive_stall_recovers_despite_clear_front(self):
        self.inputs['distance'] = {'front': 900, 'right': 150}
        self.post(command(2))
        self.tick(ticks=140)
        data = self.get()
        self.assertEqual(data['state']['status'], 'STUCK')
        self.assertEqual(data['motor']['leftRequestedRPM'], -21)
        self.assertEqual(data['motor']['rightRequestedRPM'], -21)

    def test_close_obstacle_turns_then_enters_stuck_only_without_movement(self):
        self.inputs['distance'] = {'front': 30, 'right': 50}
        self.post(command(2))
        self.tick(ticks=8)
        data = self.get()
        self.assertEqual(data['state']['status'], 'PATH_BLOCKED')
        self.assertEqual(data['motor']['leftRequestedRPM'], -30)
        self.assertEqual(data['motor']['rightRequestedRPM'], 30)
        self.tick(ticks=192)
        data = self.get()
        self.assertEqual(data['state']['status'], 'STUCK')
        self.assertEqual(data['motor']['leftRequestedRPM'], -21)
        self.assertEqual(data['motor']['rightRequestedRPM'], -21)
        self.inputs['vive']['front'][0] -= 40
        self.inputs['distance']['front'] = 100
        for _ in range(130):
            if self.tick()['status'] == 'FINDING_WALL':
                break
        else:
            self.fail('Recovery did not return to FINDING_WALL')
        self.tick(ticks=5)
        data = self.get()
        self.assertEqual(data['state']['status'], 'PATH_BLOCKED')
        self.assertEqual(data['motor']['leftRequestedRPM'], -30)
        self.assertEqual(data['motor']['rightRequestedRPM'], 30)
        self.inputs['distance']['front'] = {'status': 'NoWallDetected'}
        self.tick(ticks=60)
        self.assertEqual(self.get()['state']['status'], 'FOLLOWING')

    def test_stuck_does_not_back_up_without_position_feedback(self):
        self.inputs['distance'] = {'front': 30, 'right': 50}
        self.post(command(2))
        self.tick(ticks=140)
        self.inputs['vive']['front'] = None
        self.tick(ticks=200)
        data = self.get()
        self.assertEqual(data['state']['status'], 'STUCK')
        self.assertEqual(data['motor']['leftRequestedRPM'], 0)
        self.assertEqual(data['motor']['rightRequestedRPM'], 0)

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

    def test_wall_follow_no_return_is_valid_but_failure_stops(self):
        self.inputs['distance'] = {'front': {'status': 'NoWallDetected'},
                                   'right': {'status': 'NoWallDetected'}}
        self.post(command(2))
        self.tick(ticks=8)
        data = self.get()
        self.assertEqual(data['motor']['leftRequestedRPM'], 30)
        self.assertEqual(data['motor']['rightRequestedRPM'], 21)
        self.assertEqual(data['distance'], {'front': None, 'right': None})
        for side in ('front', 'right'):
            self.inputs['distance'][side] = None
            self.tick(ticks=8)
            data = self.get()
            self.assertEqual(data['motor']['leftRequestedRPM'], 0)
            self.assertEqual(data['motor']['rightRequestedRPM'], 0)
            self.inputs['distance'][side] = {'status': 'NoWallDetected'}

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
        self.assertEqual(data['distance'], {'front': 321, 'right': 150})
        self.tick(ticks=50)
        self.assertEqual(self.get()['motor']['leftRequestedRPM'], 0)
        self.assertEqual(self.tick()['left_duty'], 0)

    def test_independent_servo_outputs_follow_firmware(self):
        cmd = command(left=0, right=0)
        cmd['arms']['scoop'] = {'angleDegrees': 150}
        self.post(cmd)
        self.assertEqual(self.tick(ticks=3)['servo_degrees'], {'swing': 60, 'scoop': 150})
        cmd['arms'] = {'swing': {'angleDegrees': 25}, 'scoop': {}}
        self.post(cmd)
        self.assertEqual(self.tick(ticks=3)['servo_degrees'], {'swing': 25, 'scoop': 150})

    def test_all_states_use_real_status_and_navigation_path(self):
        for state in (2, 3, 0):
            self.post(command(state))
            data = self.get()
            self.assertEqual(data['state']['current_state_idx'], state)
            if state == 2:
                self.assertEqual(data['state']['status'], 'FOLLOWING')
        self.post(command(1, goal=[3000, 3000]))
        self.tick(ticks=8)
        data = self.get()
        self.assertEqual(data['state']['current_state_idx'], 1)
        self.assertEqual(data['navigator']['mode_name'], 'FollowingPath')
        self.assertGreater(len(data['navigator']['path']), 1)
        self.assertEqual(data['motor']['leftRequestedRPM'], 0)  # actual TODO path follower
        self.post(command(4))
        self.tick(ticks=10)
        self.assertEqual(self.get()['state']['status'], 'Sweeping')
        for frequency in (25, 662):
            self.inputs['beacon'] = None
            self.post(command(5))
            self.assertEqual(self.get()['state']['status'], 'FindingBeacon')
            self.inputs['beacon'] = {f'raw_{frequency}hz': frequency, f'clamped_{frequency}hz': frequency}
            self.tick()
            data = self.get()
            self.assertEqual(data['state']['current_state_idx'], 0)
            self.assertEqual(data['state']['previous_state_idx'], 5)
            self.assertEqual(data['state']['status'], 'BeaconFound')

    def test_stamina_and_invalid_sensor_readings(self):
        self.post(command())
        self.tick(ticks=5)
        self.inputs['stamina'] = 0
        self.inputs['distance']['right'] = None
        self.tick(ticks=5)
        data = self.get()
        self.assertEqual(data['motor']['leftRequestedRPM'], 0)
        self.assertFalse(data['tophat']['is_mobile'])
        self.assertIsNone(data['distance']['right'])

    def test_original_http_validation_is_atomic(self):
        self.post(command())
        for mutate in [lambda c: c['motor'].update(leftRPM='invalid'),
                       lambda c: c['arms']['swing'].update(angleDegrees=181),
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
    def test_distance_sample_boundaries(self):
        spec = importlib.util.spec_from_file_location('distance_adapter', ROOT/'controllers/robot_io/robot_io.py')
        module = importlib.util.module_from_spec(spec)
        with patch.dict(sys.modules, {'controller': SimpleNamespace(Robot=None)}):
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
        with patch.dict(sys.modules, {'controller': SimpleNamespace(Robot=None)}):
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
                return 300 if self.name.startswith('distance_') else self.angle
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
        with patch.dict(sys.modules, {'controller': SimpleNamespace(Robot=lambda: robot)}):
            spec.loader.exec_module(module)
        def server(exchange, dashboard, port):
            self.assertTrue((dashboard/'index.html').is_file())
            return SimpleNamespace(server_port=8080, shutdown=lambda: None, server_close=lambda: None)
        with patch.object(module, 'start_server', side_effect=server), patch.object(module, 'Exchange', Mailbox):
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
