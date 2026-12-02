"""Ideal Webots sensor feedback, separate from firmware command telemetry."""
import math


def snapshot(servo_radians, wheel_radians, previous_wheel_radians, dt, servos, time_ms):
    def finite(value):
        return value if math.isfinite(value) else None

    return {
        'observed_at_ms': time_ms,
        'servo_joint_radians': {name: finite(angle) for name, angle in servo_radians.items()},
        'servo_angle_degrees': {
            name: finite(math.degrees(angle)/servos[name]['scale'] + servos[name]['zero_degrees'])
            for name, angle in servo_radians.items()
        },
        'motor_rpm': {
            side: finite((angle-previous)*30/(math.pi*dt))
            if previous is not None and dt > 0 else None
            for side, angle, previous in zip(('left', 'right'), wheel_radians, previous_wheel_radians)
        },
    }
