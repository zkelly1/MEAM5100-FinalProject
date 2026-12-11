"""Generate raw Vive readings from the Webots drive axle pose."""
import math


# Receiver mounts in meters from the axle, in (forward, left) order.
FRONT_MOUNT = (-0.0816, -0.045)
BACK_MOUNT = (-0.1086, -0.001)


def vive_reading(x, y, yaw):
    cos_yaw, sin_yaw = math.cos(yaw), math.sin(yaw)

    def receiver_point(forward, left):
        # Rotate the mount with the chassis before projecting it into raw Vive units.
        field_x = x + forward*cos_yaw - left*sin_yaw
        field_y = y + forward*sin_yaw + left*cos_yaw
        return [round(1000+(field_x/0.0254+72)*7000/144),
                round(1000+(field_y/0.0254+30)*7000/60)]

    front = receiver_point(*FRONT_MOUNT)
    back = receiver_point(*BACK_MOUNT)
    return {'front': front, 'back': back, 'heading': vive_heading(front, back)}


def vive_heading(front, back):
    # Match the hardware driver's atan2 in raw Vive coordinates. Physical yaw
    # differs because the field's X and Y axes have different coordinate scales.
    dx, dy = front[0] - back[0], front[1] - back[1]
    return math.degrees(math.atan2(dy, dx)) if dx or dy else None
