#!/usr/bin/env python3
"""Generate the provisional Webots robot PROTO."""
import json
import math
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT.parent))
from beacon_signal import CHANNEL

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
               (rear_length, d['front_bay_width'], t))]
    children, bounds = [], []
    palette = {'blue': ('0.055 0.25 0.55', .34, .35),
               'black': ('0.035 0.045 0.055', .7, 0),
               'metal': ('0.55 0.60 0.66', .28, .75),
               'orange': ('0.95 0.35 0.055', .45, 0),
               'pcb': ('0.035 0.26 0.16', .65, 0)}
    def shape(pos, geometry, material='blue', rotation='0 0 1 0'):
        color, rough, metal = palette[material]
        return f'Pose {{ translation {vec(pos)} rotation {rotation} children [ Shape {{ appearance PBRAppearance {{ baseColor {color} roughness {rough} metalness {metal} }} geometry {geometry} }} ] }}'
    def box(pos, size, material='blue', physical=False):
        geo = f'Box {{ size {vec(size)} }}'
        children.append(shape(pos, geo, material))
        if physical:
            bounds.append(f'Pose {{ translation {vec(pos)} children [ {geo} ] }}')
    for pos, size in boxes:
        box(pos, size, physical=True)
    # Separate battery holder, LiPo, controller board and raised Top Hat deck.
    box((-.12, 0, z+.012), (.078, .044, .021), 'black', True)
    box((-.12, 0, z+.025), (.073, .034, .0185), 'metal')
    box((-.12, 0, .085), (.082, .11, .003), 'pcb', True)
    box((-.125, -.02, .091), (.035, .024, .009), 'black')
    box((-.115, .033, .091), (.046, .018, .008), 'black')
    for x in (-.15, -.085):
        for y in (-.045, .045):
            children.append(shape((x,y,.063), 'Cylinder { radius .003 height .041 subdivision 12 }', 'metal'))
            children.append(shape((x,y,.088), 'Cylinder { radius .0035 height .002 subdivision 6 }', 'metal'))
    # Visible servo bodies and bearing towers flank the front cube bay.
    for y in (-.058, .058):
        box((-.055,y,.073), (.025,.012,.062), 'blue', True)
    box((-.055,-.073,.096), (.041,.020,.040), 'black', True)
    box((-.115,0,.165), (.023,.013,.029), 'blue', True)
    for side in (-1, 1):
        box((0,side*.068,.035), (.027,.012,.014), 'metal')
        # Exposed mounting screws on the long chassis rails.
        for x in (-.16,-.075,.064):
            children.append(shape((x,side*.075,z+.0025), 'Cylinder { radius .0025 height .002 subdivision 6 }','metal'))
    # Low-complexity collision shapes also allow the scoop/paddle to push objects.
    mechanisms = {
        'scoop': [((.050, -.034, -.042),(.112,.008,.008),'blue'),
                  ((.050, .034, -.042),(.112,.008,.008),'blue'),
                  ((.105,0,-.085),(.068,.078,.003),'orange'),
                  ((.074,0,-.072),(.003,.078,.026),'orange'),
                  ((.105,-.038,-.075),(.068,.003,.020),'orange'),
                  ((.105,.038,-.075),(.068,.003,.020),'orange')],
        'swing': [((.043,0,0),(.086,.009,.006),'orange'),
                  ((.084,0,.012),(.009,.026,.030),'orange')]
    }
    for name, cfg in c['servos'].items():
        initial = math.radians((90-cfg['zero_degrees'])*cfg['scale'])
        visuals, collisions = [], []
        for i,(pos,size,material) in enumerate(mechanisms[name]):
            # Lift rails connect the pivot to the low scoop floor.
            rotation = '0 1 0 .704' if name == 'scoop' and i < 2 else '0 0 1 0'
            geo = f'Box {{ size {vec(size)} }}'
            visuals.append(shape(pos,geo,material,rotation))
            collisions.append(f'Pose {{ translation {vec(pos)} rotation {rotation} children [ {geo} ] }}')
        visuals.append(shape((0,0,0),'Cylinder { radius .010 height .012 subdivision 32 }','metal','1 0 0 1.570796327' if name=='scoop' else '0 0 1 0'))
        children.append(f'''HingeJoint {{
          jointParameters HingeJointParameters {{ axis {vec(cfg['axis'])} anchor {vec(cfg['pivot'])} position {initial} dampingConstant .01 }}
          device [ RotationalMotor {{ name "{name}_servo" minPosition {cfg['min_position']} maxPosition {cfg['max_position']} maxVelocity {cfg['max_velocity']} maxTorque {cfg['max_torque']} }} PositionSensor {{ name "{name}_position" }} ]
          endPoint Solid {{ translation {vec(cfg['pivot'])} rotation {vec(cfg['axis'])} {initial}
            name "{name}_arm" children [ {' '.join(visuals)} ]
            boundingObject Group {{ children [ {' '.join(collisions)} ] }}
            physics Physics {{ density -1 mass {cfg['mass']} }}
          }}
        }}''')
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
            children [ Shape {{ appearance PBRAppearance {{ baseColor 0.025 0.03 0.04 roughness 0.95 metalness 0 }}
              geometry DEF {side.upper()}_WHEEL Cylinder {{ radius {d['wheel_radius']} height {d['wheel_width']} subdivision 64 }} }}
              Shape {{ appearance PBRAppearance {{ baseColor .04 .24 .72 roughness .35 metalness .2 }} geometry Cylinder {{ radius {d['wheel_radius']*.77} height {d['wheel_width']+.0005} subdivision 48 }} }}
              Shape {{ appearance PBRAppearance {{ baseColor .6 .65 .7 roughness .25 metalness .8 }} geometry Cylinder {{ radius .006 height {d['wheel_width']+.001} subdivision 24 }} }} ]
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
    children.append(f'''Receiver {{
      translation {vec(a['beacon_receiver_position'])}
      name "beacon_ir_receiver" type "infra-red" channel {CHANNEL}
      aperture {math.radians(a['beacon_receiver_aperture_degrees'])}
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
