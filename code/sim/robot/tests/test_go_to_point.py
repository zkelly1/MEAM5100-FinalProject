"""Drive the compiled AUTONOMOUS_GO_TO_POINT state against a simple differential-drive model."""
import json
import math
import random
import unittest
from test_dashboard_bridge import Firmware, command, readings

GO_TO_POINT = 8
FIELD_MM = (3657.6, 1524.0)
TRACK_MM = 145.5
WHEEL_DIAMETER_MM = 70.0
EDGES_PER_TURN = 451.74
TICK_MS = 10


def to_raw(x_mm, y_mm):
    """Simulator calibration: the field maps linearly onto raw 1000..8000."""
    return [round(1000 + x_mm/FIELD_MM[0]*7000), round(1000 + y_mm/FIELD_MM[1]*7000)]


def to_mm(raw):
    return ((raw[0]-1000)/7000*FIELD_MM[0], (raw[1]-1000)/7000*FIELD_MM[1])


class Plant:
    """Axle-midpoint pose in field mm. Wheels follow the requested RPM with a short lag."""

    def __init__(self, x, y, heading_degrees, seed=1, noise_units=0, right_slip=0.0):
        self.x, self.y, self.yaw = x, y, math.radians(heading_degrees)
        self.rpm = [0.0, 0.0]
        self.travel_mm = [0.0, 0.0]
        self.random = random.Random(seed)
        self.noise_units = noise_units
        self.right_slip = right_slip
        self.flip_receivers = False

    def step(self, requested_rpm):
        dt = TICK_MS/1000
        speeds = []
        for i, target in enumerate(requested_rpm):
            self.rpm[i] += (target-self.rpm[i])*min(1.0, dt/0.08)
            speed = self.rpm[i]/60*math.pi*WHEEL_DIAMETER_MM
            self.travel_mm[i] += abs(speed)*dt  # Single-channel encoders count magnitude.
            speeds.append(speed*(1-self.right_slip) if i == 1 else speed)
        self.yaw += (speeds[1]-speeds[0])/TRACK_MM*dt
        forward = (speeds[0]+speeds[1])/2*dt
        self.x += forward*math.cos(self.yaw)
        self.y += forward*math.sin(self.yaw)

    def encoder_counts(self):
        return [int(t/(math.pi*WHEEL_DIAMETER_MM)*EDGES_PER_TURN) for t in self.travel_mm]

    def vive(self):
        def point(offset_mm):
            raw = to_raw(self.x+offset_mm*math.cos(self.yaw), self.y+offset_mm*math.sin(self.yaw))
            return [value+self.random.randint(-self.noise_units, self.noise_units) for value in raw]
        front, back = point(40), point(-40)
        if self.flip_receivers:
            front, back = back, front
        return {'front': front, 'back': back, 'heading': 0}


class GoToPointTests(unittest.TestCase):
    def setUp(self):
        self.firmware = Firmware()
        self.addCleanup(self.firmware.close)
        self.inputs = readings()
        self.now = 0
        self.plant = Plant(1000, 500, 0)
        self.statuses = []
        self.requested = (0.0, 0.0)

    def tick(self, cmd=None, vive=True):
        self.now += TICK_MS
        self.inputs['time_ms'] = self.now
        self.inputs['encoder_counts'] = self.plant.encoder_counts()
        self.inputs['vive'] = self.plant.vive() if vive else {'front': None, 'back': None, 'heading': None}
        if cmd is not None:
            result = self.firmware.step(self.inputs, 'POST', json.dumps(cmd))
            self.assertEqual(result['http_status'], 202, result['http_body'])
        data = json.loads(self.firmware.step(self.inputs, 'GET')['http_body'])
        self.requested = (data['motor']['leftRequestedRPM'], data['motor']['rightRequestedRPM'])
        self.plant.step(self.requested)
        status = data['state']['status']
        if not self.statuses or self.statuses[-1] != status:
            self.statuses.append(status)
        return data

    def go(self, goal_mm):
        return self.tick(command(GO_TO_POINT, 0, 0, goal=to_raw(*goal_mm)))

    def run_until(self, wanted, seconds=120, **tick_arguments):
        for _ in range(int(seconds*1000/TICK_MS)):
            data = self.tick(**tick_arguments)
            if data['state']['status'] in wanted:
                return data
        self.fail(f'Never reached {wanted}; statuses were {self.statuses}')

    def settle(self):
        # Telemetry is captured before the state runs, so a new status and its
        # wheel command appear one loop apart.
        for _ in range(3):
            self.tick()

    def distance_to(self, goal_mm):
        return math.hypot(goal_mm[0]-self.plant.x, goal_mm[1]-self.plant.y)

    def test_measures_turns_left_drives_and_arrives(self):
        goal = (1600, 1100)
        data = self.go(goal)
        self.assertEqual(data['state']['current_state_idx'], GO_TO_POINT)
        self.assertEqual(data['state']['current_state_name'], 'STATE_AUTONOMOUS_GO_TO_POINT')
        self.assertEqual(data['state']['status'], 'MEASURING')
        self.assertEqual(self.requested, (0, 0))

        self.run_until({'TURNING'})
        self.settle()
        # The goal is up and to the left of a robot facing +X: left wheel back, right wheel forward.
        self.assertEqual(self.requested, (-10, 10))

        self.run_until({'DRIVING'})
        self.settle()
        self.assertGreater(self.requested[0], 0)
        self.assertGreater(self.requested[1], 0)

        data = self.run_until({'ARRIVED', 'GAVE_UP'})
        self.assertEqual(data['state']['status'], 'ARRIVED', self.statuses)
        self.assertLess(self.distance_to(goal), 50)
        # It holds the goal in this state with the wheels stopped.
        for _ in range(100):
            data = self.tick()
        self.assertEqual(self.requested, (0, 0))
        self.assertEqual(data['state']['current_state_idx'], GO_TO_POINT)
        self.assertEqual(data['state']['status'], 'ARRIVED')

    def test_goal_behind_and_to_the_right_turns_right(self):
        self.plant = Plant(2500, 1000, 90)
        goal = (2900, 400)
        self.go(goal)
        self.run_until({'TURNING'})
        self.settle()
        self.assertEqual(self.requested, (10, -10))
        data = self.run_until({'ARRIVED', 'GAVE_UP'})
        self.assertEqual(data['state']['status'], 'ARRIVED', self.statuses)
        self.assertLess(self.distance_to(goal), 50)

    def test_arrives_with_vive_noise_and_wheel_slip(self):
        for seed, start, goal in [(1, (600, 400, 200), (2400, 1000)),
                                  (2, (3000, 1200, -30), (1200, 300)),
                                  (3, (1800, 700, 135), (1900, 1300))]:
            with self.subTest(seed=seed):
                self.setUp()
                self.plant = Plant(*start, seed=seed, noise_units=6, right_slip=0.02)
                self.go(goal)
                data = self.run_until({'ARRIVED', 'GAVE_UP'}, seconds=180)
                self.assertEqual(data['state']['status'], 'ARRIVED', self.statuses)
                self.assertLess(self.distance_to(goal), 60)

    def test_same_goal_keeps_going_and_new_goal_restarts(self):
        goal = (1600, 1100)
        self.go(goal)
        self.run_until({'DRIVING'})
        # Repeating the request does not restart the trip.
        data = self.go(goal)
        self.assertEqual(data['state']['status'], 'DRIVING')
        # A different goal stops and measures again.
        other = (700, 300)
        data = self.go(other)
        self.assertEqual(data['state']['status'], 'MEASURING')
        self.assertEqual(self.requested, (0, 0))
        data = self.run_until({'ARRIVED', 'GAVE_UP'})
        self.assertEqual(data['state']['status'], 'ARRIVED', self.statuses)
        self.assertLess(self.distance_to(other), 50)

    def test_reentering_from_manual_reruns_the_same_goal(self):
        goal = (1400, 500)
        self.go(goal)
        self.run_until({'ARRIVED'})
        self.tick(command(0, 0, 0))
        self.plant = Plant(1000, 500, 0)
        data = self.go(goal)
        self.assertEqual(data['state']['status'], 'MEASURING')
        self.run_until({'ARRIVED'})
        self.assertLess(self.distance_to(goal), 50)

    def test_zero_stamina_holds_then_finishes(self):
        goal = (1900, 500)
        self.go(goal)
        self.run_until({'DRIVING'})
        self.inputs['stamina'] = 0
        self.settle()
        for _ in range(3000):  # 30 s without stamina
            self.tick()
            self.assertEqual(self.requested, (0, 0))
        self.inputs['stamina'] = 100
        data = self.run_until({'ARRIVED', 'GAVE_UP'})
        self.assertEqual(data['state']['status'], 'ARRIVED', self.statuses)
        self.assertLess(self.distance_to(goal), 50)

    def test_vive_dropout_reports_lost_vive_and_recovers(self):
        goal = (1900, 500)
        self.go(goal)
        for _ in range(450):  # Settle, then wait out the measurement timeout with no Vive.
            data = self.tick(vive=False)
            self.assertEqual(self.requested, (0, 0))
        self.assertEqual(data['state']['status'], 'LOST_VIVE')
        data = self.run_until({'ARRIVED', 'GAVE_UP'})
        self.assertEqual(data['state']['status'], 'ARRIVED', self.statuses)

    def test_wrong_heading_gives_up_instead_of_driving_away(self):
        # Swapped receivers make the measured heading 180 degrees wrong.
        self.plant.flip_receivers = True
        goal = (2200, 500)
        self.go(goal)
        data = self.run_until({'ARRIVED', 'GAVE_UP'})
        self.assertEqual(data['state']['status'], 'GAVE_UP', self.statuses)
        self.assertEqual(self.requested, (0, 0))
        # It stopped after one checked leg, not at the far wall.
        self.assertLess(self.distance_to(goal), 1200+320)

    def test_no_goal_waits_and_bad_requests_are_rejected(self):
        data = self.tick(command(GO_TO_POINT, 0, 0))
        self.assertEqual(data['state']['status'], 'WAITING_FOR_GOAL')
        self.assertEqual(self.requested, (0, 0))
        for cmd in (command(GO_TO_POINT, 0, 0, goal=[900, 2000]), command(GO_TO_POINT+1, 0, 0, goal=[2000, 2000])):
            self.inputs['time_ms'] = self.now
            result = self.firmware.step(self.inputs, 'POST', json.dumps(cmd))
            self.assertEqual(result['http_status'], 400)


if __name__ == '__main__':
    unittest.main()
