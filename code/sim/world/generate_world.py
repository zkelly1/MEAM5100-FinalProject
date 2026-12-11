#!/usr/bin/env python3
"""Generate the field in Webots SI units and an SVG plan from inch-based data.

No third-party dependencies. Run from any directory with Python 3.
See readme.md for dimension provenance and unresolved construction details.
"""
import json
import math
import runpy
import random
import struct
import zlib
import sys
from pathlib import Path
from xml.sax.saxutils import escape

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT.parent))
from beacon_signal import CHANNEL
CONFIG = json.loads((ROOT / 'config/field.json').read_text(encoding='utf-8'))
D, A = CONFIG['measured'], CONFIG['assumed']
INCH = 0.0254
L, W = D['field_length'], D['field_width']
START, RUN = D['ramp_start_from_end'], D['ramp_run']
X0, X1 = START + RUN, L - START - RUN
Y0, H = W - D['ramp_width'], D['platform_height']
T = A['perimeter_thickness']
COLORS = dict(wood=(0.50, .29, .10), ramp=(.61, .39, .17), rail=(.34, .19, .07),
              red=(.78, .06, .08), blue=(.04, .26, .66), cube=(.40, .09, .62),
              beacon=(.32, .12, .04), marker=(.07, .08, .10))
parts = []
solids = []


def num(v):
    return f'{v:.9g}'


def vec(values):
    return ' '.join(num(v) for v in values)


def xyz(p):
    """Lower-left plan coordinates -> centered ENU world, ground surface z=0."""
    return vec(((p[0] - L / 2) * INCH, (p[1] - W / 2) * INCH, p[2] * INCH))


def wood_texture():
    """Small deterministic seamless grain texture; no downloaded assets or dependencies."""
    rng = random.Random(12)
    size = 512
    raw = bytearray()
    for y in range(size):
        raw.append(0)  # PNG scanline filter
        for x in range(size):
            wave = math.sin(2*math.pi*x/size)*2 + math.sin(6*math.pi*x/size)*.6
            grain = math.sin((y+wave)*math.tau/16)*3 + math.sin((y+wave)*math.tau/64)*4
            noise = rng.uniform(-2,2)
            raw.extend(round(base+grain+noise) for base in (197,167,119))
    def chunk(kind, data):
        return struct.pack('!I',len(data))+kind+data+struct.pack('!I',zlib.crc32(kind+data))
    png = b'\x89PNG\r\n\x1a\n'+chunk(b'IHDR',struct.pack('!2I5B',size,size,8,2,0,0,0))
    png += chunk(b'IDAT',zlib.compress(raw,9))+chunk(b'IEND',b'')
    path = ROOT/'textures/plywood.png'
    path.parent.mkdir(exist_ok=True)
    path.write_bytes(png)


def appearance(color):
    if isinstance(color, str) and color in ('wood', 'ramp', 'rail'):
        tint = '1 1 1' if color != 'rail' else '.7 .64 .52'
        scale = '4 2' if color == 'wood' else '2 1'
        return f'PBRAppearance {{ baseColor {tint} baseColorMap ImageTexture {{ url [ "../textures/plywood.png" ] }} textureTransform TextureTransform {{ scale {scale} }} roughness .72 metalness 0 }}'
    color = COLORS.get(color, color) if isinstance(color, str) else color
    return f'PBRAppearance {{ baseColor {vec(color)} roughness 0.85 metalness 0 }}'


def solid(name, pos, geometry, color, material='field', mass=None, yaw=0):
    ident = name.upper()
    physics = '' if mass is None else f'physics Physics {{ density -1 mass {num(mass)} }}'
    parts.append(f'''DEF {ident} Solid {{
  translation {xyz(pos)}
  rotation 0 0 1 {num(yaw)}
  name "{name}"
  contactMaterial "{material}"
  children [ Shape {{ appearance {appearance(color)} geometry DEF {ident}_GEOMETRY {geometry} }} ]
  boundingObject USE {ident}_GEOMETRY
  {physics}
}}
''')
    solids.append({'def': ident, 'center_inches': pos, 'mass_kg': mass})


def box(name, center, size, color, **kwargs):
    assert all(v > 0 for v in size), (name, size)
    solid(name, center, f'Box {{ size {vec(v * INCH for v in size)} }}', color, **kwargs)


def cylinder(name, center, diameter, height, color, **kwargs):
    solid(name, center, f'Cylinder {{ radius {num(diameter * INCH / 2)} height {num(height * INCH)} subdivision 48 }}', color, **kwargs)


def paint(name, center, size, color):
    # Visual only: lines never create a physical step or snag a future robot.
    parts.append(f'''DEF {name.upper()} Pose {{ translation {xyz(center)} children [
  Shape {{ appearance {appearance(color)} geometry Box {{ size {vec(v * INCH for v in size)} }} }}
] }}''')


def wedge(name, xa, xb, reverse=False):
    assert math.isclose(xb - xa, RUN)
    # Closed triangular prism, with outward winding, no entry lip.
    vertices = [(0, 0, 0), (RUN, 0, 0), (RUN, D['ramp_width'], 0),
                (0, D['ramp_width'], 0), (RUN, 0, H), (RUN, D['ramp_width'], H)]
    faces = [(0, 2, 1), (0, 3, 2), (0, 1, 4), (3, 5, 2),
             (1, 2, 5), (1, 5, 4), (0, 4, 5), (0, 5, 3)]
    if reverse:
        vertices = [(RUN - x, y, z) for x, y, z in vertices]
        faces = [tuple(reversed(f)) for f in faces]
    geometry = ('IndexedFaceSet { coord Coordinate { point [ ' +
                ', '.join(vec(v * INCH for v in p) for p in vertices) +
                ' ] } coordIndex [ ' + ', '.join(' '.join(map(str, f)) + ' -1' for f in faces) + ' ] }')
    solid(name, (xa, Y0, 0), geometry, 'ramp')


def railing(name, xa, xb, y, za, zb, continuous=False):
    width, height = A['rail_post_width'], A['rail_height']
    if continuous:
        # Solid rear panel follows the ramp surface without gaps between posts.
        run, rise = xb - xa, zb - za
        bottom = [(0, 0, 0), (run, 0, rise), (run, width, rise), (0, width, 0)]
        vertices = bottom + [(x, yy, z + height) for x, yy, z in bottom]
        faces = [(0, 3, 2, 1), (0, 1, 5, 4), (1, 2, 6, 5),
                 (2, 3, 7, 6), (3, 0, 4, 7), (4, 5, 6, 7)]
        geometry = ('IndexedFaceSet { coord Coordinate { point [ ' +
                    ', '.join(vec(v * INCH for v in p) for p in vertices) +
                    ' ] } coordIndex [ ' + ', '.join(' '.join(map(str, f)) + ' -1' for f in faces) + ' ] }')
        solid(name + '_wall', (xa, y - width / 2, za), geometry, 'rail')
        return

    count = max(1, math.ceil((xb - xa) / A['rail_post_spacing']))
    for i in range(count + 1):
        f = i / count
        box(f'{name}_post_{i:02}', (xa + f * (xb - xa), y, za + f * (zb - za) + height / 2),
            (width, width, height), 'rail')
    # A sloped box rail; local x rotates toward +z with a negative y rotation.
    slope = math.atan2(zb - za, xb - xa)
    ident = name.upper() + '_TOP'
    size = (math.hypot(xb - xa, zb - za), width, width)
    center = ((xa + xb) / 2, y, (za + zb) / 2 + height - width / 2)
    geom = f'Box {{ size {vec(v * INCH for v in size)} }}'
    parts.append(f'''DEF {ident} Solid {{
  translation {xyz(center)} rotation 0 1 0 {num(-slope)} name "{name}_top"
  contactMaterial "field"
  children [ Shape {{ appearance {appearance('rail')} geometry DEF {ident}_G {geom} }} ]
  boundingObject USE {ident}_G
}}''')


def high_goal(side, cx):
    # Three-sided open-top bin. The platform edge is the fourth side; entry is
    # flush with platform z=H. Bin floor sits exactly drop inches below H.
    t = A['goal_wall_thickness']
    w, depth, drop = D['high_goal_width'], D['high_goal_depth'], D['high_goal_drop']
    cy = Y0 - depth / 2
    box(f'{side}_high_goal_floor', (cx, cy - t / 2, H - drop - t / 2),
        (w + 2 * t, depth + t, t), side)
    for sign in (-1, 1):
        box(f'{side}_high_goal_side_{"left" if sign < 0 else "right"}', (cx + sign * (w + t) / 2, cy, H - drop / 2),
            (t, depth, drop), side)
    box(f'{side}_high_goal_front', (cx, Y0 - depth - t / 2, H - drop / 2),
        (w + 2 * t, t, drop), side)


def build_world():
    wood_texture()
    robot_root = ROOT.parent / 'robot'
    runpy.run_path(str(robot_root / 'generate_robot.py'), run_name='__main__')
    robot_config = json.loads((robot_root / 'config/robot.json').read_text())
    parts.clear()
    solids.clear()
    # Camera: Webots default viewing direction is +x, local +z is up.
    # Quaternion composition Rz(90 degrees) Ry(48 degrees).
    a, b = math.pi / 2, math.radians(48)
    q = (-math.sin(a/2)*math.sin(b/2), math.cos(a/2)*math.sin(b/2), math.sin(a/2)*math.cos(b/2))
    qw = math.cos(a/2)*math.cos(b/2)
    norm = math.sqrt(sum(v*v for v in q))
    orient = vec((*[v/norm for v in q], 2*math.acos(qw)))
    # Robot-specific contacts precede the field's catch-all material pair.
    contacts = '\n'.join(
        f'ContactProperties {{ material1 "{material}" material2 "field" coulombFriction [ {friction} ] bounce 0 bumpSound "" rollSound "" slideSound "" }}'
        for material, friction in [('tire', 0.8), ('caster', 0.01)]
    ) + '\n'
    for mat, friction in [('foam', A['friction']['foam_field']), ('beacon', A['friction']['beacon_field'])]:
        contacts += f'''ContactProperties {{ material1 "{mat}" material2 "field" coulombFriction [ {friction} ] bounce {A['bounce']} bumpSound "" rollSound "" slideSound "" }}\n'''
    contacts += f'''ContactProperties {{ material1 "any" material2 "any" coulombFriction [ {A['friction']['other']} ] bounce {A['bounce']} bumpSound "" rollSound "" slideSound "" }}'''
    parts.append(f'''#VRML_SIM R2025a utf8
# Generated by ../generate_world.py; edit field/robot configuration and regenerate.
EXTERNPROTO "../../robot/protos/Team12Robot.proto"
# Sources and unresolved details: ../readme.md. All Webots lengths are meters.
WorldInfo {{
  title "MEAM 5100 SportsBall field - Fall 2026"
  info [ "Rules v3, page 7. Inferred details documented in code/sim/world/readme.md." ]
  coordinateSystem "ENU"
  # Resolve the torque plant's back-EMF feedback without wheel-speed oscillation.
  basicTimeStep 2
  # Keep torque-driven bodies responsive after the robot has been idle.
  physicsDisableLinearThreshold 0
  physicsDisableAngularThreshold 0
  randomSeed 12
  contactProperties [ {contacts} ]
}}
Viewpoint {{ orientation {orient} position 0 -3.7 4.25 near 0.01 ambientOcclusionRadius 0.15 exposure 1 bloomThreshold -1 description "Full field from the open lane" }}
Background {{ skyColor [ 0.14 0.18 0.23 ] }}
DirectionalLight {{ direction -0.3 0.4 -1 intensity 1.8 ambientIntensity 0.32 castShadows TRUE }}
DirectionalLight {{ direction 0.5 -0.3 -1 intensity 0.7 castShadows FALSE }}
''')
    # Studio ground is visual only; it cannot alter collisions or sensor returns.
    parts.append('Pose { translation 0 0 -.065 children [ Shape { appearance PBRAppearance { baseColor .13 .17 .22 roughness 1 metalness 0 } geometry Plane { size 200 200 } } ] }')
    box('field_floor', (L/2, W/2, -A['floor_thickness']/2), (L, W, A['floor_thickness']), 'wood')
    for name, y in [('south', T/2), ('north', W-T/2)]:
        box(f'{name}_perimeter', (L/2, y, D['perimeter_height']/2), (L, T, D['perimeter_height']), 'wood')
    for side, x in [('red', T/2), ('blue', L-T/2)]:
        gy, gw, sill = A['low_goal_center_y'], D['low_goal_width'], A['low_goal_sill_height']
        for index, (lo, hi) in enumerate([(T, gy-gw/2), (gy+gw/2, W-T)]):
            box(f'{side}_end_wall_{index}', (x, (lo+hi)/2, D['perimeter_height']/2), (T, hi-lo, D['perimeter_height']), 'wood')
        box(f'{side}_low_goal_sill', (x, gy, sill/2), (T, gw, sill), "wood")
        bx = T if side == 'red' else L-T-D['goal_box_depth']
        by, dx, dy = D['goal_box_offset_from_front'], D['goal_box_depth'], D['goal_box_width']
        for i, y in enumerate((by, by+dy)):
            paint(f'{side}_goal_box_horizontal_{i}', (bx+dx/2, y, .006), (dx, .12, .01), side)
        for i, xx in enumerate((bx, bx+dx)):
            paint(f'{side}_goal_box_vertical_{i}', (xx, by+dy/2, .006), (.12, dy, .01), side)
        for index, (lo, hi) in enumerate([(T, gy-gw/2), (gy+gw/2, W-T)]):
            paint(f'{side}_end_color_{index}', (x, (lo+hi)/2, D['perimeter_height']+.006), (T, hi-lo, .01), side)
        # The white liner wraps the sill and both jambs of the open notch.
        white = (.94, .94, .92)
        paint(f'{side}_sill_color', (x, gy, sill+.006), (T, gw, .01), white)
        for sign in (-1, 1):
            paint(f'{side}_goal_liner_{sign+1}', (x, gy+sign*gw/2, (sill+D['perimeter_height'])/2),
                  (T, .02, D['perimeter_height']-sill), white)
    paint('center_line', (L/2, Y0/2, .006), (.10, Y0-T, .01), 'marker')
    wedge('red_ramp', START, X0)
    wedge('blue_ramp', X1, L-START, reverse=True)
    box('central_platform', ((X0+X1)/2, (Y0+W)/2, H/2), (X1-X0, D['ramp_width'], H), 'ramp')
    for edge, y in [('outer', W-A['rail_post_width']/2), ('inner', Y0+A['rail_post_width']/2)]:
        railing('red_'+edge, START, X0, y, 0, H, continuous=edge == 'outer')
        railing('blue_'+edge, X1, L-START, y, H, 0, continuous=edge == 'outer')
    railing('platform_outer', X0, X1, W-A['rail_post_width']/2, H, H, continuous=True)
    gt = A['goal_wall_thickness']
    opening = D['high_goal_width'] + 2*gt
    railing('platform_inner', X0+opening, X1-opening, Y0+A['rail_post_width']/2, H, H)
    high_goal('red', X0+opening/2)
    high_goal('blue', X1-opening/2)
    for obstacle in A['obstacles']:
        pos = (*obstacle['center'], A['obstacle_height']/2)
        if obstacle['shape'] == 'box':
            box(obstacle['name'], pos, (D['obstacle_footprint'], D['obstacle_footprint'], A['obstacle_height']), obstacle['color'])
        else:
            cylinder(obstacle['name'], pos, D['obstacle_footprint'], A['obstacle_height'], obstacle['color'])
    # Beacon and goal structures are fixed; only purple cubes are movable.
    cylinder('beacon', (*A['beacon_center'], D['beacon_height']/2), D['beacon_diameter'], D['beacon_height'], 'beacon', material='beacon')
    # Append emitter shapes to the fixed beacon.
    beacon = parts.pop().replace('DEF BEACON Solid {', 'DEF BEACON Robot {', 1)
    beacon = beacon.replace('  name "beacon"', '  controller "beacon_emitter"\n  name "beacon"', 1)
    markers = []
    for i in range(12):
        angle = i * math.tau / 12
        radius = D['beacon_diameter']/2
        p = (radius*math.cos(angle)*INCH, radius*math.sin(angle)*INCH, (D['beacon_emitter_height']-D['beacon_height']/2)*INCH)
        markers.append(f'Pose {{ translation {vec(p)} children [ Shape {{ appearance PBRAppearance {{ baseColor 0.12 0.10 0.16 metalness 0 roughness 0.4 }} geometry Sphere {{ radius 0.002 }} }} ] }}')
    markers.append(f'''Emitter {{
      translation 0 0 {num((D['beacon_emitter_height']-D['beacon_height']/2)*INCH)}
      name "beacon_ir_emitter" type "infra-red" channel {CHANNEL}
      range {A['beacon_ir_range_m']} aperture -1
    }}''')
    beacon = beacon.replace(' ]\n  boundingObject', '\n'+'\n'.join(markers)+' ]\n  boundingObject')
    parts.append(beacon)
    for i, (p, degrees) in enumerate(zip(A['cube_centers_xy'], A['cube_yaw_degrees'])):
        if i == 0:
            # Start the first cube in the bay, using the same local offset as the goal trials.
            x, y, _ = robot_config['assumed']['spawn']
            p = (L/2 + (x+.095)/INCH, W/2 + (y+.009)/INCH)
            degrees = 0
        box(f'cube_{i+1:02}', (*p, D['cube_size']/2+.015), (D['cube_size'],)*3, 'cube', material='foam', mass=D['cube_mass_kg'], yaw=math.radians(degrees))
    parts.append(f'Team12Robot {{ translation {vec(robot_config["assumed"]["spawn"])} }}')
    output = ROOT / 'worlds/full_game_map.wbt'
    content = '\n'.join(parts)
    output.write_text('\n'.join(line.rstrip() for line in content.splitlines()) + '\n', encoding='utf-8')
    return output


def build_plan():
    """Plan uses the same coordinates as the collision geometry, without perspective."""
    s = 8
    ox, oy = 95, 110
    def px(x): return ox+x*s
    def py(y): return oy+(W-y)*s
    svg = ['<svg xmlns="http://www.w3.org/2000/svg" width="1342" height="805" viewBox="0 0 1342 805">',
           '<rect width="1342" height="805" fill="#f5f6f8"/>',
           '<style>text{font-family:Arial,sans-serif;fill:#233047} .title{font-size:25px;font-weight:bold} .label{font-size:16px} .small{font-size:13px}</style>']
    def text(x,y,t,cls='label',anchor='middle'):
        svg.append(f'<text x="{x}" y="{y}" class="{cls}" text-anchor="{anchor}">{escape(t)}</text>')
    def rect(x,y,w,h,fill,stroke='#714f2f',sw=1):
        svg.append(f'<rect x="{px(x)}" y="{py(y+h)}" width="{w*s}" height="{h*s}" fill="{fill}" stroke="{stroke}" stroke-width="{sw}"/>')
    def line(x1,y1,x2,y2,color='#233047',width=1,dash=''):
        svg.append(f'<line x1="{px(x1)}" y1="{py(y1)}" x2="{px(x2)}" y2="{py(y2)}" stroke="{color}" stroke-width="{width}" stroke-dasharray="{dash}"/>')
    text(ox,42,'SportsBall field | Webots map','title','start')
    text(ox,70,'Fall 2026 · dimensions in inches · physical field only; no robot','label','start')
    rect(0,0,L,W,'#ceaa72')
    for x in (START,X1): rect(x,Y0,RUN,D['ramp_width'],'#b98a4f')
    rect(X0,Y0,X1-X0,D['ramp_width'],'#d8b87c')
    # Plan rails and perimeter match the saved world, including high-goal access.
    for x in (START,X1):
        for y in (Y0+.25,W-.25): line(x,y,x+RUN,y,'#76512d',3)
    line(X0,W-.25,X1,W-.25,'#76512d',3)
    opening=D['high_goal_width']+2*A['goal_wall_thickness']
    line(X0+opening,Y0+.25,X1-opening,Y0+.25,'#76512d',3)
    for side, color, x in [('red','#bd2738',T/2),('blue','#2456a5',L-T/2)]:
        rect(x-T/2,0,T,W,color)
        # White notch with colored sill.
        rect(x-T/2,A['low_goal_center_y']-2.5,T,5,color,'white',2)
        bx=T if side=='red' else L-T-10
        rect(bx,10,10,25,'none',color,2)
    rect(T,0,L-2*T,T,'#76512d')
    rect(T,W-T,L-2*T,T,'#76512d')
    for cx, col in [(X0+opening/2,'#bd2738'),(X1-opening/2,'#2456a5')]:
        rect(cx-opening/2,Y0-D['high_goal_depth']-A['goal_wall_thickness'],opening,D['high_goal_depth']+A['goal_wall_thickness'],col)
    line(L/2,T,L/2,Y0,'#827256',1,'6 4')
    for ob in A['obstacles']:
        x,y=ob['center']; color='rgb('+','.join(str(round(c*255)) for c in ob['color'])+')'
        if ob['shape']=='box': rect(x-1.5,y-1.5,3,3,color)
        else: svg.append(f'<circle cx="{px(x)}" cy="{py(y)}" r="{1.5*s}" fill="{color}" stroke="#714f2f"/>')
    x,y=A['beacon_center']
    svg.append(f'<circle cx="{px(x)}" cy="{py(y)}" r="{D["beacon_diameter"]/2*s}" fill="#713d20" stroke="#41200b"/>')
    for (x,y),a in zip(A['cube_centers_xy'],A['cube_yaw_degrees']):
        svg.append(f'<rect x="{px(x-1)}" y="{py(y+1)}" width="16" height="16" fill="#7134a0" stroke="#482465" transform="rotate({-a} {px(x)} {py(y)})"/>')
    for x,t in [(START+RUN/2,'Ramp 37.5 × 19.5'),(L-START-RUN/2,'Ramp 37.5 × 19.5'),(L/2,'Platform 36 × 19.5')]:
        text(px(x),py(52),t)
    text(px(START+RUN/2),py(47),'rise → 8.5','small')
    text(px(L-START-RUN/2),py(47),'8.5 ← rise','small')
    text(px(L/2),py(47),'height 8.5','small')
    text(px(20),py(4),'RED SIDE',anchor='start')
    text(px(124),py(4),'BLUE SIDE',anchor='end')
    line(0,-4,L,-4)
    for x in (0,L): line(x,-2,x,-6)
    text(px(L/2),py(-8),'144 in / 3.6576 m')
    line(-5,0,-5,W)
    for y in (0,W): line(-3,y,-7,y)
    svg.append(f'<text x="{px(-9)}" y="{py(W/2)}" class="label" text-anchor="middle" transform="rotate(-90 {px(-9)} {py(W/2)})">60 in / 1.524 m</text>')
    text(ox,695,'Purple: twelve 2-inch cubes · Brown circle: 6-inch beacon','label','start')
    text(ox,723,f'Low goals: 5-inch notch, {A["low_goal_sill_height"]:g}-inch sill · High goals: 5 × 5-inch opening, 2-inch drop · Goal boxes: 10 × 25 inches','small','start')
    text(ox,751,'Cube placements are one sample layout. Undimensioned details and height datums are documented in readme.md.','small','start')
    text(ox,777,'Source: SportsBall rules v3, page 7 and G1–G16. Written dimensions take precedence over the illustrative scale.','small','start')
    svg.append('</svg>')
    (ROOT/'previews/field_plan.svg').write_text('\n'.join(svg), encoding='utf-8')


def validate():
    assert math.isclose(X1-X0,D['platform_length']), 'Ramp runs must meet the 36-inch platform'
    assert len(A['cube_centers_xy']) == len(A['cube_yaw_degrees']) == D['cube_count']
    assert A['low_goal_sill_height'] < D['perimeter_height']
    # Conservative collision envelopes validate the initial sample placements.
    disks = []
    for p in A['cube_centers_xy']:
        disks.append(('cube',p,D['cube_size']/math.sqrt(2)))
    disks.append(('beacon',A['beacon_center'],D['beacon_diameter']/2))
    for ob in A['obstacles']:
        disks.append((ob['name'],ob['center'],D['obstacle_footprint']/(2 if ob['shape']=='cylinder' else math.sqrt(2))))
    for i,(name,(x,y),r) in enumerate(disks):
        assert T < x-r and x+r < L-T and T < y-r and y+r < Y0, name
        for other,(xx,yy),rr in disks[i+1:]:
            assert math.hypot(x-xx,y-yy)>r+rr, (name,other,'initial overlap')
    print(f'Validated: {L} × {W} in; ramp angle {math.degrees(math.atan2(H,RUN)):.3f}°; {D["cube_count"]} non-overlapping cubes.')


if __name__ == '__main__':
    validate()
    path = build_world()
    runpy.run_path(str(ROOT / 'generate_map_obstacles.py'), run_name='__main__')
    build_plan()
    print(f'Wrote {path} and previews/field_plan.svg')
