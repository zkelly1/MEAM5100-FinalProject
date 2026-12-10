"""Drive the compiled AUTONOMOUS_GO_TO_POINT state against a simple differential-drive model."""
import json
import math
import random
import unittest
from test_dashboard_bridge import Firmware, command, readings

GO_TO_POINT = 8
GO_TO_POINT_AVOID = 9
STATE_COUNT = 11
# Robot outline and sensor poses in mm from the axle midpoint: +x forward, +y left.
BODY = (-119.6, 109.0, -73.0, 73.0)
SENSORS = {'front_top': (117.5, -64.4, 0), 'front_right': (92.9, -80.8, -90), 'left': (92.9, 80.8, 90)}
SENSOR_RANGE_MM = 1200
# A VL53L0X sees a cone about 25 degrees wide and reports the nearest return in it.
SENSOR_CONE_DEGREES = (-12.5, -6, 0, 6, 12.5)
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
        # Boxes are (x0, y0, x1, y1) in field mm; the field walls are always there.
        self.boxes = []
        self.touched = False

    def to_field(self, forward, left):
        return (self.x+forward*math.cos(self.yaw)-left*math.sin(self.yaw),
                self.y+forward*math.sin(self.yaw)+left*math.cos(self.yaw))

    def range_mm(self, name):
        """Nearest box or field wall inside the sensor's cone, or None beyond range."""
        ranges = [r for r in (self.ray_mm(name, offset) for offset in SENSOR_CONE_DEGREES) if r is not None]
        return min(ranges) if ranges else None

    def ray_mm(self, name, offset_degrees=0):
        forward, left, degrees = SENSORS[name]
        ox, oy = self.to_field(forward, left)
        angle = self.yaw+math.radians(degrees+offset_degrees)
        dx, dy = math.cos(angle), math.sin(angle)
        best = None
        for x0, y0, x1, y1 in self.boxes+[(-1e6, -1e6, 0, 1e6), (FIELD_MM[0], -1e6, 1e6, 1e6),
                                          (-1e6, -1e6, 1e6, 0), (-1e6, FIELD_MM[1], 1e6, 1e6)]:
            near, far = 0.0, float('inf')
            for origin, direction, low, high in ((ox, dx, x0, x1), (oy, dy, y0, y1)):
                if abs(direction) < 1e-12:
                    if not low <= origin <= high:
                        near, far = 1.0, 0.0
                    continue
                a, b = sorted(((low-origin)/direction, (high-origin)/direction))
                near, far = max(near, a), min(far, b)
            if near <= far and (best is None or near < best):
                best = near
        return best if best is not None and best < SENSOR_RANGE_MM else None

    def distance(self):
        def sample(name):
            value = self.range_mm(name)
            return {'status': 'NoWallDetected'} if value is None else round(value)
        return {'front_top': sample('front_top'), 'front_bottom': sample('front_top'),
                'front_right': sample('front_right'), 'left': sample('left'),
                'cube_bay': {'status': 'NoWallDetected'}}

    def check_contact(self):
        x0, x1, y0, y1 = BODY
        steps = 12
        for i in range(steps+1):
            for forward, left in ((x0+(x1-x0)*i/steps, y0), (x0+(x1-x0)*i/steps, y1),
                                  (x0, y0+(y1-y0)*i/steps), (x1, y0+(y1-y0)*i/steps)):
                px, py = self.to_field(forward, left)
                if not (0 <= px <= FIELD_MM[0] and 0 <= py <= FIELD_MM[1]) or any(
                        bx0 <= px <= bx1 and by0 <= py <= by1 for bx0, by0, bx1, by1 in self.boxes):
                    self.touched = True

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
        self.check_contact()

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
    STATE = GO_TO_POINT
    STATE_NAME = 'STATE_AUTONOMOUS_GO_TO_POINT'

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
        self.inputs['distance'] = self.plant.distance()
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
        return self.tick(command(self.STATE, 0, 0, goal=to_raw(*goal_mm)))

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
        self.assertEqual(data['state']['current_state_idx'], self.STATE)
        self.assertEqual(data['state']['current_state_name'], self.STATE_NAME)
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
        self.assertEqual(data['state']['current_state_idx'], self.STATE)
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

    def test_drives_without_a_top_hat_reading(self):
        # No Top Hat answering: the trip still runs, as Manual does.
        goal = (1900, 500)
        self.inputs['stamina'] = None
        self.go(goal)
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
        data = self.tick(command(self.STATE, 0, 0))
        self.assertEqual(data['state']['status'], 'WAITING_FOR_GOAL')
        self.assertEqual(self.requested, (0, 0))
        for cmd in (command(self.STATE, 0, 0, goal=[900, 2000]), command(STATE_COUNT, 0, 0, goal=[2000, 2000])):
            self.inputs['time_ms'] = self.now
            result = self.firmware.step(self.inputs, 'POST', json.dumps(cmd))
            self.assertEqual(result['http_status'], 400)


    def test_plain_state_does_not_stop_for_the_front_sensor(self):
        self.plant = Plant(800, 760, 0)
        self.plant.boxes = [(1500, 700, 1600, 800)]
        self.go((2400, 760))
        for _ in range(3000):
            self.tick()
            if self.plant.touched:
                break
        self.assertTrue(self.plant.touched)
        self.assertNotIn('OBSTACLE_AHEAD', self.statuses)
        self.assertNotIn('SIDESTEPPING', self.statuses)


class GoToPointAvoidTests(GoToPointTests):
    """State 9 passes the plain Go To Point tests above, and steps around obstacles."""
    STATE = GO_TO_POINT_AVOID
    STATE_NAME = 'STATE_AUTONOMOUS_GO_TO_POINT_AVOID'
    test_plain_state_does_not_stop_for_the_front_sensor = None

    def finish(self, goal, seconds=240):
        data = self.run_until({'ARRIVED', 'GAVE_UP', 'BOXED_IN'}, seconds=seconds)
        self.assertEqual(data['state']['status'], 'ARRIVED', self.statuses)
        self.assertLess(self.distance_to(goal), 50)
        self.assertFalse(self.plant.touched, 'the robot touched an obstacle or a wall')
        return data

    def test_open_path_never_sidesteps(self):
        self.plant = Plant(800, 760, 0)
        self.go((2400, 760))
        self.finish((2400, 760))
        self.assertNotIn('OBSTACLE_AHEAD', self.statuses)
        self.assertNotIn('SIDESTEPPING', self.statuses)

    def test_steps_around_a_post_in_the_path(self):
        self.plant = Plant(800, 760, 0)
        self.plant.boxes = [(1500, 700, 1600, 800)]
        goal = (2400, 760)
        self.go(goal)
        self.run_until({'OBSTACLE_AHEAD'})
        self.settle()
        self.assertEqual(self.requested, (0, 0))
        # It stopped short of the post: the front of the body is 109 mm ahead of the axle.
        self.assertLess(self.plant.x+109, 1500)
        self.run_until({'SIDESTEPPING'})
        self.finish(goal)

    def test_remembers_an_object_that_leaves_the_sensor_cone(self):
        # The box is ahead of the robot's left half. The sensor on the right corner
        # sees it from far back, then loses it about 340 mm out as the cone narrows.
        self.plant = Plant(800, 760, 0)
        self.plant.boxes = [(1500, 770, 1600, 870)]
        goal = (2400, 760)
        self.go(goal)
        self.run_until({'OBSTACLE_AHEAD'})
        self.settle()
        self.assertEqual(self.plant.range_mm('front_top'), None)  # Out of view when it stops.
        self.assertLess(self.plant.x+109, 1500)
        self.run_until({'SIDESTEPPING'})
        self.finish(goal)

    def test_wide_obstacle_takes_several_sidesteps(self):
        self.plant = Plant(800, 760, 0)
        self.plant.boxes = [(1500, 560, 1650, 1000)]
        goal = (2600, 760)
        self.go(goal)
        self.finish(goal, seconds=400)
        self.assertGreaterEqual(self.statuses.count('SIDESTEPPING'), 2)

    def test_dodges_right_when_only_the_right_side_is_open(self):
        # A box close on the left: the left side sensor reads under 250 mm, the right reads open.
        self.plant = Plant(800, 500, 0)
        self.plant.boxes = [(1500, 440, 1600, 540), (1000, 700, 1700, 760)]
        goal = (2400, 500)
        self.go(goal)
        self.run_until({'SIDESTEPPING'})
        lowest = self.plant.y
        for _ in range(4000):
            self.tick()
            lowest = min(lowest, self.plant.y)
        # Right of a +X heading is -Y. It takes the extra step after the front clears.
        self.assertLess(lowest, 500-250)
        self.finish(goal)
        self.assertEqual(self.statuses.count('SIDESTEPPING'), 2)

    def test_goal_just_in_front_of_a_wall_is_reached_without_dodging(self):
        self.plant = Plant(2600, 760, 0)
        goal = (FIELD_MM[0]-240, 760)  # The front-top sensor ends up about 120 mm from the wall.
        self.go(goal)
        self.finish(goal)
        self.assertNotIn('SIDESTEPPING', self.statuses)
        self.assertNotIn('OBSTACLE_AHEAD', self.statuses)

    def test_waits_out_something_that_moves_away(self):
        self.plant = Plant(800, 760, 0)
        self.plant.boxes = [(1500, 700, 1600, 800)]
        goal = (2400, 760)
        self.go(goal)
        self.run_until({'OBSTACLE_AHEAD'})
        for _ in range(30):
            self.tick()
        self.plant.boxes = []  # The other robot drives off while we are reading the Vive.
        self.finish(goal)
        self.assertNotIn('SIDESTEPPING', self.statuses)

    def test_boxed_in_stops_and_reports_it(self):
        self.plant = Plant(800, 760, 0)
        # A wall ahead, and walls close on both sides.
        self.plant.boxes = [(1500, 300, 1560, 1200), (700, 960, 1560, 1000), (700, 520, 1560, 560)]
        self.go((2400, 760))
        data = self.run_until({'ARRIVED', 'GAVE_UP', 'BOXED_IN'}, seconds=240)
        self.assertEqual(data['state']['status'], 'BOXED_IN', self.statuses)
        for _ in range(100):
            self.tick()
        self.assertEqual(self.requested, (0, 0))
        self.assertFalse(self.plant.touched)

    def test_wall_across_the_field_gives_up_without_contact(self):
        self.plant = Plant(800, 760, 0)
        self.plant.boxes = [(1500, 0, 1560, FIELD_MM[1])]
        self.go((2400, 760))
        data = self.run_until({'ARRIVED', 'GAVE_UP', 'BOXED_IN'}, seconds=600)
        self.assertIn(data['state']['status'], ('GAVE_UP', 'BOXED_IN'), self.statuses)
        self.assertFalse(self.plant.touched)

    def test_failed_front_sensor_drives_on_like_plain_go_to_point(self):
        self.plant = Plant(800, 760, 0)
        goal = (1400, 760)
        self.go(goal)
        original = self.plant.distance
        self.plant.distance = lambda: {**original(), 'front_top': None}
        data = self.run_until({'ARRIVED', 'GAVE_UP', 'BOXED_IN'})
        self.assertEqual(data['state']['status'], 'ARRIVED', self.statuses)


if __name__ == '__main__':
    unittest.main()
