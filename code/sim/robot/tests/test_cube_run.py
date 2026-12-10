"""Drive the compiled AUTONOMOUS_CUBE_RUN state against a model with cubes, a pocket and a low goal."""
import json
import math
import unittest
from test_dashboard_bridge import Firmware, command, readings
from test_go_to_point import Plant, FIELD_MM, TICK_MS, BODY

CUBE_RUN = 10
INCH = 25.4
CUBE_MM = 51.0
GOAL_Y_MM = 22.5*INCH            # The "red low" / "blue low" spot in mapInfo.h.
SLOT_HALF_MM = 2.5*INCH          # The low goal opening is 5 in wide.
# The scoop spans from 60 mm left to 50 mm right of the centerline (controller page drawing),
# so a 51 mm cube fits when its center is within about 35 mm of a line 5 mm left of center.
POCKET_CENTER_LEFT_MM = 5.0
POCKET_HALF_WIDTH_MM = 35.0
# Cube spawn points from code/sim/world/config/field.json, in inches.
FIELD_CUBES_IN = [(60, 22), (58, 12), (63, 6), (70, 5), (78, 7), (84, 10),
                  (83, 21), (78, 28), (71, 31), (64, 29), (66, 20), (76, 12)]


class CubePlant(Plant):
    """Adds loose cubes, the pocket's cube-bay sensor, and the scoop's kick."""

    def __init__(self, *arguments, **keywords):
        super().__init__(*arguments, **keywords)
        self.cubes = []          # Free cubes, [x, y] centers in field mm.
        self.held = False        # A cube is in the pocket.
        self.scored = 0
        self.missed = 0
        self.stuck = False       # A kick does not release the cube.
        self.pocket_half_width = POCKET_HALF_WIDTH_MM
        self.kicking = False

    def robot_frame(self, x, y):
        dx, dy = x-self.x, y-self.y
        return (dx*math.cos(self.yaw)+dy*math.sin(self.yaw), -dx*math.sin(self.yaw)+dy*math.cos(self.yaw))

    def step(self, requested_rpm):
        super().step(requested_rpm)
        for cube in list(self.cubes):
            forward, left = self.robot_frame(*cube)
            in_line = abs(left-POCKET_CENTER_LEFT_MM) <= self.pocket_half_width
            if not self.held and 30 <= forward <= BODY[1]+10 and in_line:
                self.held = True
                self.cubes.remove(cube)
            elif 0 < forward <= BODY[1]+CUBE_MM/2 and abs(left) <= BODY[3]+CUBE_MM/2 and (
                    not in_line or self.held):
                # A cube that misses the pocket, or finds it full, is pushed along ahead.
                cube[0], cube[1] = self.to_field(BODY[1]+CUBE_MM/2+1, left)

    def scoop(self, degrees):
        """Swinging the scoop all the way out throws the held cube forward."""
        out = degrees >= 150
        if out and not self.kicking and self.held and not self.stuck:
            x, y = self.to_field(BODY[1]+45, 0)
            at_end_wall = x <= 60 or x >= FIELD_MM[0]-60
            if at_end_wall and abs(y-GOAL_Y_MM) <= SLOT_HALF_MM-CUBE_MM/2:
                self.scored += 1
            else:
                self.missed += 1
                self.cubes.append([min(max(x, 30), FIELD_MM[0]-30), y])
            self.held = False
        self.kicking = out

    def distance(self):
        result = super().distance()
        # The front-bottom sensor also sees cubes; the front-top sensor looks over them.
        walls = self.boxes
        self.boxes = walls+[(x-CUBE_MM/2, y-CUBE_MM/2, x+CUBE_MM/2, y+CUBE_MM/2) for x, y in self.cubes]
        low = self.range_mm('front_top')  # Same mounting spot, lower down.
        self.boxes = walls
        result['front_bottom'] = {'status': 'NoWallDetected'} if low is None else round(low)
        result['cube_bay'] = 35 if self.held else 85
        return result


class CubeRunTests(unittest.TestCase):
    def setUp(self):
        self.firmware = Firmware()
        self.addCleanup(self.firmware.close)
        self.inputs = readings()
        self.now = 0
        self.plant = CubePlant(400, 500, 0)
        self.plant.cubes = [[x*INCH, y*INCH] for x, y in FIELD_CUBES_IN]
        self.statuses = []
        self.score_times = []
        self.requested = (0.0, 0.0)

    def tick(self, cmd=None):
        self.now += TICK_MS
        self.inputs['time_ms'] = self.now
        self.inputs['encoder_counts'] = self.plant.encoder_counts()
        self.inputs['vive'] = self.plant.vive()
        self.inputs['distance'] = self.plant.distance()
        if cmd is not None:
            result = self.firmware.step(self.inputs, 'POST', json.dumps(cmd))
            self.assertEqual(result['http_status'], 202, result['http_body'])
        data = json.loads(self.firmware.step(self.inputs, 'GET')['http_body'])
        self.requested = (data['motor']['leftRequestedRPM'], data['motor']['rightRequestedRPM'])
        self.plant.step(self.requested)
        before = self.plant.scored
        self.plant.scoop(data['arms']['scoop']['requestedAngleDegrees'] or 0)
        if self.plant.scored > before:
            self.score_times.append(self.now/1000)
        status = data['state']['status'].split(' ')[0]
        if not self.statuses or self.statuses[-1] != status:
            self.statuses.append(status)
        self.text = data['state']['status']
        return data

    def start(self):
        return self.tick(command(CUBE_RUN, 0, 0))

    def run_until(self, wanted, seconds=600):
        for _ in range(int(seconds*1000/TICK_MS)):
            self.tick()
            if self.statuses[-1] in wanted:
                return
        self.fail(f'Never reached {wanted}; statuses were {self.statuses[-12:]}, score {self.plant.scored}')

    def test_finds_and_scores_three_cubes_at_the_far_goal(self):
        data = self.start()
        self.assertEqual(data['state']['current_state_name'], 'STATE_AUTONOMOUS_CUBE_RUN')
        self.run_until({'DONE', 'GAVE_UP'})
        self.assertEqual(self.statuses[-1], 'DONE', self.statuses[-12:])
        self.assertEqual(self.text, 'DONE 3/3')
        self.assertEqual((self.plant.scored, self.plant.missed), (3, 0))
        self.assertFalse(self.plant.touched, 'the robot touched a wall')
        # Started at the red end, so it scored at the blue end.
        self.assertGreater(self.plant.x, FIELD_MM[0]/2)
        for _ in range(100):
            self.tick()
        self.assertEqual(self.requested, (0, 0))
        print('\nthree cubes scored at', self.score_times, 's')

    def test_starting_with_a_cube_goes_straight_to_the_goal(self):
        self.plant.held = True
        self.start()
        self.run_until({'SEARCHING', 'CARRYING'})
        self.assertEqual(self.statuses[-1], 'CARRYING')
        self.run_until({'DONE', 'GAVE_UP'})
        self.assertEqual((self.statuses[-1], self.plant.scored, self.plant.missed), ('DONE', 3, 0))
        self.assertNotIn('SEARCHING', self.statuses[:self.statuses.index('KICKING')])
        print('\npreloaded: three cubes scored at', self.score_times, 's')

    def test_starting_at_the_blue_end_scores_at_the_red_end(self):
        self.plant = CubePlant(FIELD_MM[0]-400, 900, 180)
        self.plant.cubes = [[x*INCH, y*INCH] for x, y in FIELD_CUBES_IN]
        self.start()
        self.run_until({'KICKING', 'GAVE_UP'})
        self.assertEqual(self.statuses[-1], 'KICKING')
        self.assertLess(self.plant.x, FIELD_MM[0]/2)
        self.run_until({'DONE', 'GAVE_UP'})
        self.assertEqual((self.statuses[-1], self.plant.scored, self.plant.missed), ('DONE', 3, 0))
        self.assertFalse(self.plant.touched)

    def test_turns_right_to_grab_a_cube_seen_by_the_front_bottom_sensor(self):
        # One cube, in line with the sensors on the right rather than with the pocket.
        self.plant = CubePlant(56*INCH, 10*INCH, 90)
        self.plant.cubes = [[56*INCH+64, 24*INCH]]
        self.start()
        self.run_until({'GRABBING', 'GAVE_UP', 'DONE'})
        self.assertEqual(self.statuses[-1], 'GRABBING')
        self.run_until({'CARRYING', 'SEARCHING'})
        self.assertEqual(self.statuses[-1], 'CARRYING')
        self.assertTrue(self.plant.held)

    def test_a_dropped_cube_sends_it_back_to_searching(self):
        self.plant.held = True
        self.start()
        self.run_until({'CARRYING'})
        for _ in range(300):
            self.tick()
        self.plant.held = False
        self.run_until({'SEARCHING', 'KICKING', 'GAVE_UP'})
        self.assertEqual(self.statuses[-1], 'SEARCHING')

    def test_a_cube_that_will_not_leave_the_pocket_ends_in_gave_up(self):
        self.plant.held = True
        self.plant.stuck = True
        self.start()
        self.run_until({'DONE', 'GAVE_UP'})
        self.assertEqual(self.statuses[-1], 'GAVE_UP')
        self.assertEqual(self.text, 'GAVE_UP 0/3')
        # Two visits to the goal, two kicks each.
        self.assertEqual(self.statuses.count('KICKING'), 2)
        self.assertEqual(self.requested, (0, 0))

    def test_no_cubes_gives_up_after_two_sweeps(self):
        self.plant.cubes = []
        self.start()
        self.run_until({'DONE', 'GAVE_UP'}, seconds=900)
        self.assertEqual(self.statuses[-1], 'GAVE_UP')
        self.assertFalse(self.plant.touched)

    def test_zero_stamina_holds_then_carries_on(self):
        self.start()
        self.run_until({'SEARCHING'})
        for _ in range(200):
            self.tick()
        self.inputs['stamina'] = 0
        for _ in range(5):
            self.tick()
        for _ in range(1000):
            self.tick()
            self.assertEqual(self.requested, (0, 0))
        self.inputs['stamina'] = 100
        self.run_until({'DONE', 'GAVE_UP'})
        self.assertEqual((self.statuses[-1], self.plant.scored), ('DONE', 3))

    def test_something_tall_in_a_lane_is_skipped_and_the_run_still_finishes(self):
        # A beacon-sized object in the first lanes, tall enough for the front-top sensor.
        box = (57*INCH, 17*INCH, 63*INCH, 23*INCH)
        self.plant.boxes = [box]
        self.plant.cubes = [[x*INCH, y*INCH] for x, y in FIELD_CUBES_IN if not (56 <= x <= 64 and 16 <= y <= 24)]
        self.start()
        deepest = 0.0
        for _ in range(60000):
            self.tick()
            # How far the front edge's middle gets into the object: it must not drive into it.
            x, y = self.plant.to_field(BODY[1], 0)
            if box[0] < x < box[2] and box[1] < y < box[3]:
                deepest = max(deepest, min(x-box[0], box[2]-x, y-box[1], box[3]-y))
            if self.statuses[-1] in ('DONE', 'GAVE_UP'):
                break
        self.assertEqual((self.statuses[-1], self.plant.scored, self.plant.missed), ('DONE', 3, 0))
        self.assertEqual(deepest, 0.0)


if __name__ == '__main__':
    unittest.main()
