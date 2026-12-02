import json
import math
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'controllers/robot_io'))
from simulation_feedback import snapshot


class SimulationFeedbackTests(unittest.TestCase):
    def test_joint_calibration_and_signed_actual_wheel_velocity(self):
        servos = {'scoop': {'zero_degrees': 0, 'scale': -1},
                  'swing': {'zero_degrees': 90, 'scale': 1}}
        data = snapshot({'scoop': -math.pi/4, 'swing': math.pi/6},
                        [.02, -.04], [0, 0], .01, servos, 100)
        self.assertAlmostEqual(data['servo_angle_degrees']['scoop'], 45)
        self.assertAlmostEqual(data['servo_angle_degrees']['swing'], 120)
        self.assertAlmostEqual(data['motor_rpm']['left'], 60/math.pi)
        self.assertAlmostEqual(data['motor_rpm']['right'], -120/math.pi)
        self.assertEqual(data['observed_at_ms'], 100)

    def test_invalid_and_uninitialized_feedback_is_not_faked(self):
        data = snapshot({'scoop': math.nan}, [2, math.inf], [None, 0], .01,
                        {'scoop': {'zero_degrees': 0, 'scale': -1}}, 10)
        self.assertIsNone(data['servo_angle_degrees']['scoop'])
        self.assertIsNone(data['motor_rpm']['left'])
        self.assertIsNone(data['motor_rpm']['right'])
        json.dumps(data, allow_nan=False)
