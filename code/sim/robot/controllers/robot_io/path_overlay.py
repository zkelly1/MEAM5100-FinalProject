"""Display the firmware's planned route without adding collision geometry."""
import math
import json
from pathlib import Path

FIELD = json.loads((Path(__file__).resolve().parents[3]/'world/config/field.json').read_text())
D = FIELD['measured']

def surface_height(x, y):
    if y < D['field_width'] - D['ramp_width']:
        return 0.0
    along_ramp = min(x, D['field_length']-x) - D['ramp_start_from_end']
    return max(0, min(1, along_ramp/D['ramp_run'])) * D['platform_height'] * .0254



def world_points(points):
    return [((x-1000)*144/7000*.0254-72*.0254,
             (y-1000)*60/7000*.0254-30*.0254,
             surface_height((x-1000)*144/7000, (y-1000)*60/7000) + .012)
            for x, y in points if all(math.isfinite(v) for v in (x, y))]


class PathOverlay:
    def __init__(self, supervisor):
        self.children = supervisor.getRoot().getField('children')
        self.node = None
        self.previous = None

    def update(self, points):
        key = tuple(tuple(p) for p in points)
        if key == self.previous:
            return
        self.previous = key
        if self.node:
            self.node.remove()
            self.node = None
        vertices = world_points(points)
        if not vertices:
            return
        coordinates = ', '.join(' '.join(f'{v:.8g}' for v in p) for p in vertices)
        indices = ' '.join(str(i) for i in range(len(vertices))) + ' -1'
        # A surface-following ribbon stays visible on the ramps; a thin
        # IndexedLineSet alone was hidden by elevated terrain and hard to see.
        quads = []
        faces = []
        for start, end in zip(vertices, vertices[1:]):
            dx, dy = end[0]-start[0], end[1]-start[1]
            length = math.hypot(dx, dy)
            if not length:
                continue
            ox, oy = -dy/length*.006, dx/length*.006
            base = len(quads)
            quads.extend([(start[0]+ox,start[1]+oy,start[2]),
                          (start[0]-ox,start[1]-oy,start[2]),
                          (end[0]-ox,end[1]-oy,end[2]),
                          (end[0]+ox,end[1]+oy,end[2])])
            faces.append(f'{base} {base+1} {base+2} {base+3} -1')
        ribbon = ', '.join(' '.join(f'{v:.8g}' for v in p) for p in quads)
        goal = ' '.join(f'{v:.8g}' for v in vertices[-1])
        self.children.importMFNodeFromString(-1, f'''DEF TEAM12_NAV_PATH Group {{ children [
          Shape {{
            appearance DEF NAV_COLOR Appearance {{ material Material {{ diffuseColor 0 .9 .8 emissiveColor 0 .9 .8 }} }}
            geometry IndexedLineSet {{ coord Coordinate {{ point [ {coordinates} ] }} coordIndex [ {indices} ] }}
          }}
          Shape {{ appearance USE NAV_COLOR
            geometry IndexedFaceSet {{ coord Coordinate {{ point [ {ribbon} ] }} coordIndex [ {' '.join(faces)} ] }}
          }}
          DEF TEAM12_NAV_GOAL Pose {{ translation {goal} children [
            Shape {{ appearance USE NAV_COLOR geometry Sphere {{ radius .025 }} }}
          ] }}
        ] }}''')
        self.node = self.children.getMFNode(-1)
