#!/usr/bin/env python3
"""Generate the provisional Webots robot PROTO."""
import json
import math
from pathlib import Path

ROOT = Path(__file__).resolve().parent

def vec(values):
    return ' '.join(f'{v:.9g}' for v in values)

def generate():
    c = json.loads((ROOT / 'config/robot.json').read_text())
    d, a, f = c['documented'], c['assumed'], c['firmware']
    assert a['track_width'] + d['wheel_width'] <= d['planned_width'] + 1e-9
    assert a['body_width'] < a['track_width'] - d['wheel_width']
    assert 0 < d['front_bay_width'] < a['body_width']
    assert 0 < d['front_bay_depth'] < d['planned_length']
    front, length = d['axle_from_front'], d['planned_length']
    z, t = a['plate_center_height'], a['plate_thickness']
    rail = (a['body_width'] - d['front_bay_width']) / 2
    # U-shaped chassis preserves the open cube bay rather than filling it with a box.
    boxes = [((front-length/2, side*(d['front_bay_width']+rail)/2, z),
              (length, rail, t)) for side in (-1, 1)]
    rear_length = length-d['front_bay_depth']
    boxes += [((front-length+rear_length/2, 0, z),
               (rear_length, d['front_bay_width'], t)),
              ((front-length+rear_length/2, 0, z+0.025),
               (rear_length*0.85, a['body_width']*0.8, 0.045))]
    children, bounds = [], []
    for i, (pos, size) in enumerate(boxes):
        geo = f'Box {{ size {vec(size)} }}'
        children.append(f'Pose {{ translation {vec(pos)} children [ Shape {{ appearance PBRAppearance {{ baseColor 0.32 0.42 0.5 roughness 0.8 metalness 0 }} geometry {geo} }} ] }}')
        bounds.append(f'Pose {{ translation {vec(pos)} children [ {geo} ] }}')
    for side, sign in [('left', 1), ('right', -1)]:
        anchor = vec((0, sign*a['track_width']/2, d['wheel_radius']))
        # Cylinder's local z is rotated onto y. Both hinge axes use +y:
        # positive motor angular velocity drives the chassis toward +x.
        children.append(f'''HingeJoint {{
          jointParameters HingeJointParameters {{ axis 0 1 0 anchor {anchor} }}
          device [
            RotationalMotor {{ name "{side}_motor" maxVelocity {f['max_rpm']*math.pi/30} maxTorque {a['motor_max_torque']} }}
            PositionSensor {{ name "{side}_encoder" }}
          ]
          endPoint Solid {{
            translation {anchor}
            rotation 1 0 0 -1.57079632679
            name "{side}_wheel"
            contactMaterial "tire"
            children [ Shape {{ appearance PBRAppearance {{ baseColor 0.05 0.12 0.65 roughness 1 metalness 0 }}
              geometry DEF {side.upper()}_WHEEL Cylinder {{ radius {d['wheel_radius']} height {d['wheel_width']} subdivision 32 }} }} ]
            boundingObject USE {side.upper()}_WHEEL
            physics Physics {{ density -1 mass {a['wheel_mass']} }}
          }}
        }}''')
    children.append(f'''Solid {{
      translation {a['caster_x']} 0 {a['caster_radius']}
      name "rear_support" contactMaterial "caster"
      children [ Shape {{ appearance PBRAppearance {{ baseColor 0.2 0.2 0.2 roughness 1 metalness 0 }} geometry Sphere {{ radius {a['caster_radius']} }} }} ]
      boundingObject Sphere {{ radius {a['caster_radius']} }}
      physics Physics {{ density -1 mass {a['caster_mass']} }}
    }}''')
    for side, yaw in [('front', 0), ('right', -math.pi/2)]:
        children.append(f'''DistanceSensor {{
          translation {vec(a[side+'_sensor'])} rotation 0 0 1 {yaw}
          name "distance_{side}" type "generic" numberOfRays 1
          lookupTable [ 0 0 0, {a['sensor_max_range']} {a['sensor_max_range']*1000} 0 ]
          children [ Shape {{ appearance PBRAppearance {{ baseColor 0.1 0.8 0.2 metalness 0 roughness 1 }} geometry Box {{ size 0.003 0.012 0.012 }} }} ]
        }}''')
    children += ['GPS { name "ground_truth_position" }', 'InertialUnit { name "ground_truth_attitude" }']
    proto = '''#VRML_SIM R2025a utf8
# Provisional geometry: see ../readme.md and ../config/robot.json.
PROTO Team12Robot [
  field SFVec3f translation 0 0 0.001
  field SFRotation rotation 0 0 1 0
  field SFString name "Team12"
  field SFString controller "robot_io"
  field MFString controllerArgs []
] {
  Robot {
    translation IS translation
    rotation IS rotation
    name IS name
    controller IS controller
    controllerArgs IS controllerArgs
    children [
''' + '\n'.join(children) + f'''
    ]
    boundingObject Group {{ children [ {' '.join(bounds)} ] }}
    physics Physics {{ density -1 mass {a['body_mass']} }}
  }}
}}
'''
    (ROOT / 'protos/Team12Robot.proto').write_text(proto)
    print('Generated Team12Robot.proto')

if __name__ == '__main__':
    generate()
