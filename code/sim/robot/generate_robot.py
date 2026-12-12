#!/usr/bin/env python3
"""Generate the articulated robot from the checked-in STEP-derived mesh manifest."""
import json
import math
import struct
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parent
sys.path.insert(0,str(ROOT.parent))
sys.path.insert(0,str(ROOT))
from beacon_signal import CHANNEL
from supplemental_hardware import fixed_hardware, swing_arm


def vec(values):
    return ' '.join(f'{v:.9g}' for v in values)


def generate():
    c=json.loads((ROOT/'config/robot.json').read_text())
    assembly=json.loads((ROOT/'meshes/cad/assembly.json').read_text())
    parts={p['id']:p for p in assembly['parts']}
    cad,a,f=c['cad'],c['assumed'],c['firmware']
    groups=cad['groups']
    assigned=[i for group in groups.values() for i in group]
    assert sorted(assigned)==sorted(parts), 'Every CAD instance must be assigned exactly once'
    children=[]
    def visuals(ids):
        result=[]
        for i in ids:
            p=parts[i]
            result.append('# '+p['name'])
            for j,m in enumerate(p['meshes']):
                assert (ROOT/'meshes/cad'/m['file']).is_file()
                result.append(f'''Shape {{
  appearance PBRAppearance {{ baseColor {vec(m['color'])} roughness {m.get('roughness', .52)} metalness {m.get('metalness', 0)} }}
  geometry DEF CAD_{i}_{j} Mesh {{ url [ "../meshes/cad/{m['file']}" ] }}
}}''')
        return '\n'.join(result)
    def mesh_bounds(ids):
        # Material surfaces are open shells. Rejoin each complete CAD part for
        # collision/mass calculation, independently of visual material splits.
        directory=ROOT/'meshes/collision'
        directory.mkdir(exist_ok=True)
        result=[]
        for i in ids:
            records=b''.join((ROOT/'meshes/cad'/m['file']).read_bytes()[84:] for m in parts[i]['meshes'])
            filename=f'part_{i:02d}.stl'
            (directory/filename).write_bytes(b'Team12 closed CAD collision'.ljust(80,b'\0')+struct.pack('<I',len(records)//50)+records)
            # CAD meshes preserve through-openings and concave component profiles.
            # The optional boxes mode is only a coarse performance fallback.
            if cad.get('collision_model') == 'boxes':
                result.append(box_bound(i))
            else:
                result.append(f'Mesh {{ url [ "../meshes/collision/{filename}" ] }}')
        return ' '.join(result)
    def box_bound(i, offset=(0, 0, 0)):
        lo,hi=parts[i]['bbox_m']
        return f'Pose {{ translation {vec((x+y)/2-o for x,y,o in zip(lo,hi,offset))} children [ Box {{ size {vec(y-x for x,y in zip(lo,hi))} }} ] }}'
    children.append(visuals(groups['body']))
    hardware_visuals,hardware_bounds=fixed_hardware(c)
    children.append(hardware_visuals)
    for side in ('left','right'):
        wheel=cad['wheels'][side]
        pivot=wheel['pivot']
        children.append(f'''HingeJoint {{
  jointParameters HingeJointParameters {{ axis 0 1 0 anchor {vec(pivot)} }}
  device [ RotationalMotor {{ name "{side}_motor" maxVelocity {f['max_rpm']*math.pi/30} maxTorque {a['motor_max_torque']} }} PositionSensor {{ name "{side}_encoder" }} ]
  endPoint Solid {{
    translation {vec(pivot)} name "{side}_wheel" contactMaterial "tire"
    children [ Pose {{ translation {vec(-x for x in pivot)} children [
      {visuals(groups[side+'_wheel'])}
    ] }} ]
    boundingObject Pose {{ rotation 1 0 0 -1.57079632679 children [ Cylinder {{ radius {wheel['radius']} height {wheel['tire_width']} subdivision 64 }} ] }}
    physics Physics {{ density -1 mass {a['wheel_mass']} }}
  }}
}}''')
    caster=cad['caster']
    children.append(f'''Solid {{
  name "rear_support" contactMaterial "caster"
  children [ {visuals(groups['caster'])} ]
  boundingObject Pose {{ translation {vec(caster['pivot'])} children [ Sphere {{ radius {caster['radius']} }} ] }}
  physics Physics {{ density -1 mass {a['caster_mass']} }}
}}''')
    for name,cfg in c['servos'].items():
        pivot=cfg['pivot']
        # Preserve CAD coordinates; rotate the endpoint to the startup command pose.
        initial=math.radians((90-cfg['zero_degrees'])*cfg['scale'])
        assert cfg['min_position'] <= initial <= cfg['max_position']
        ids=groups[name]
        # Both moving mechanisms retain their CAD profiles and joint frames.
        visible=visuals(ids)
        collision=''
        if ids:
            # Refresh the archived collision mesh even when using box contacts.
            archived_bounds = mesh_bounds(cad['servo_collision_parts'][name])
            if cad.get('collision_model') == 'boxes':
                collision='boundingObject Group { children [ '+ ' '.join(box_bound(i, pivot) for i in cad['servo_collision_parts'][name])+' ] }'
            else:
                collision=f'boundingObject Pose {{ translation {vec(-x for x in pivot)} children [ {archived_bounds} ] }}'
        extra_visual = ''
        if name == 'swing' and not ids:
            extra_visual,arm_bounds=swing_arm(c)
            collision='boundingObject '+arm_bounds
        inertia = ''
        if name == 'swing' and not ids:
            # Provisional arm/output inertia: avoid the solver's thin-body edge case.
            inertia = f'centerOfMass [ 0 {-c["supplemental_hardware"]["arm_size"][0]/2} 0 ] inertiaMatrix [ .000006 .000001 .000006, 0 0 0 ]'
        children.append(f'''HingeJoint {{
  jointParameters HingeJointParameters {{ axis {vec(cfg['axis'])} anchor {vec(pivot)} position {initial} dampingConstant .01 }}
  device [ RotationalMotor {{ name "{name}_servo" minPosition {cfg['min_position']} maxPosition {cfg['max_position']} maxVelocity {cfg['max_velocity']} maxTorque {cfg['max_torque']} }} PositionSensor {{ name "{name}_position" }} ]
  endPoint Solid {{
    translation {vec(pivot)} rotation {vec(cfg['axis'])} {initial} name "{name}_arm"
    children [ Pose {{ translation {vec(-x for x in pivot)} children [ {visible} ] }} {extra_visual} ]
    {collision}
    physics Physics {{ density -1 mass {cfg['mass']} {inertia} }}
  }}
}}''')
    for side,yaw in [('front_bottom',0),('front_top',0),('front_right',-math.pi/2),('back_right',-math.pi/2),('cube_bay',math.pi/2)]:
        # All five mounts use the VL53L0X. Sample its full 25-degree cone.
        children.append(f'''DistanceSensor {{
  translation {vec(a[side+'_sensor'])} rotation 0 0 1 {yaw}
  name "{side.replace('_', ' ')}" type "generic" numberOfRays 9 aperture {math.radians(25):.6f}
  lookupTable [ 0 0 0, {a['sensor_max_range']} {a['sensor_max_range']*1000} 0 ]
}}''')
    children.append(f'''Receiver {{
  translation {vec(a['beacon_receiver_position'])}
  name "beacon_ir_receiver" type "infra-red" channel {CHANNEL}
  aperture {math.radians(a['beacon_receiver_aperture_degrees'])}
}}''')
    children.extend(['GPS { name "ground_truth_position" }','InertialUnit { name "ground_truth_attitude" }'])
    collision=hardware_bounds+' '+mesh_bounds(cad['body_collision_mesh_parts'])+' '+ ' '.join(box_bound(i) for i in cad['body_collision_box_parts'])
    proto='''#VRML_SIM R2025a utf8
# STEP-derived visual geometry; simplified physics documented in ../readme.md.
PROTO Team12Robot [
  field SFVec3f translation 0 0 0.001
  field SFRotation rotation 0 0 1 0
  field SFString name "Team12"
  field SFString controller "robot_io"
  field MFString controllerArgs []
] {
  Robot {
    supervisor TRUE
    translation IS translation
    rotation IS rotation
    name IS name
    controller IS controller
    controllerArgs IS controllerArgs
    children [
'''+ '\n'.join(children)+f'''
    ]
    boundingObject Group {{ children [ {collision} ] }}
    physics Physics {{ density -1 mass {a['body_mass']} centerOfMass [ {vec(a['body_center_of_mass'])} ] inertiaMatrix [ {vec(a['body_inertia'])}, 0 0 0 ] }}
  }}
}}
'''
    (ROOT/'protos/Team12Robot.proto').write_text('\n'.join(line.rstrip() for line in proto.splitlines())+'\n',encoding='utf-8')
    print('Generated Team12Robot.proto from',len(parts),'CAD instances')

if __name__=='__main__':generate()
