"""Fitted hardware absent from STEP, kept separate from the imported geometry."""


def vec(values):
    return ' '.join(f'{v:.9g}' for v in values)


def shape(position, geometry, color, metalness=0, roughness=.45):
    return f'Pose {{ translation {vec(position)} children [ Shape {{ appearance PBRAppearance {{ baseColor {vec(color)} metalness {metalness} roughness {roughness} }} geometry {geometry} }} ] }}'


def fixed_hardware(config):
    h=config['supplemental_hardware']
    visuals,bounds=[],[]
    for x,y,bottom,top in h['standoffs']:
        center=(x,y,(bottom+top)/2)
        geometry=f'Cylinder {{ radius .0035 height {top-bottom:.9g} subdivision 6 }}'
        visuals.append(shape(center,geometry,(.57,.61,.65),.65,.3))
        bounds.append(f'Pose {{ translation {vec(center)} children [ {geometry} ] }}')
        visuals.append(shape((x,y,top+.0008),'Cylinder { radius .0027 height .0016 subdivision 12 }',(.18,.2,.22),.65,.35))
    x,y,z=h['servo_body_center']
    size=h['servo_body_size']
    geometry=f'Box {{ size {vec(size)} }}'
    visuals.append(shape((x,y,z),geometry,(.025,.10,.38)))
    bounds.append(f'Pose {{ translation {vec((x,y,z))} children [ {geometry} ] }}')
    mount=h['servo_mount_z']
    visuals.append(shape((x,y,mount),'Box { size .032 .012 .002 }',(.025,.10,.38)))
    px,py,pz=config['servos']['swing']['pivot']
    visuals.append(shape((px,py,pz-.006),'Cylinder { radius .0055 height .008 subdivision 32 }',(.025,.10,.38)))
    visuals.append(shape((x,y-.0061,z),'Box { size .017 .0003 .012 }',(.74,.48,.07),.1,.6))
    for dx in (-.0145,.0145):
        visuals.append(shape((x+dx,y,mount+.0017),'Cylinder { radius .002 height .0014 subdivision 12 }',(.57,.61,.65),.65,.3))
    return '\n'.join(visuals),' '.join(bounds)


def swing_arm(config):
    h=config['supplemental_hardware']
    length,width,thickness=h['arm_size']
    bar=f'Box {{ size {vec((width,length,thickness))} }}'
    horn='Cylinder { radius .006 height .004 subdivision 32 }'
    visual=shape((0,-length/2,0),bar,(.85,.87,.84),0,.65)
    visual+=shape((0,0,0),horn,(.85,.87,.84),0,.6)
    visual+=shape((0,0,.0025),'Cylinder { radius .002 height .001 subdivision 12 }',(.5,.55,.6),.7,.3)
    bound=f'Group {{ children [ Pose {{ translation 0 {-length/2} 0 children [ {bar} ] }} {horn} ] }}'
    return visual,bound
