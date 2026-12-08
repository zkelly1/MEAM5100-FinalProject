#!/usr/bin/env python3
"""Rasterize the saved Webots full-game map into firmware obstacle points.

This reads the generated world's static collision geometry without regenerating
or modifying the world. Boxes and meshes use conservative projected bounds;
upright cylinders use circle/rectangle intersection. Terrain stays traversable.
"""
import itertools
import json
import math
import os
from pathlib import Path
import re

ROOT = Path(__file__).resolve().parent
ROBOT = ROOT.parents[1] / 'src/robot'
WORLD = ROOT / 'worlds/full_game_map.wbt'
OUTPUT = ROBOT / 'src/data/mapInfo.h'
# These settings generate the shared firmware map information. Navigation and
# Vive validation both read the resulting header instead of defining their own.
VIVE_MIN_COORD = 1000
VIVE_MAX_COORD = 8000
VIVE_UNITS_PER_CELL = 100
TERRAIN = {'FIELD_FLOOR', 'RED_RAMP', 'BLUE_RAMP', 'CENTRAL_PLATFORM'}
# Passage clearance uses half the documented 203.2 mm robot width, rounded
# up, plus 5 mm. This deliberately allows narrow aligned passages instead
# of requiring the full chassis/arm turning circle at every waypoint.
# The 2D planner does not guarantee clearance during turns or arm sweeps.
ROBOT_RADIUS_MM = 102
CLEARANCE_MARGIN_MM = 5
OBSTACLE_PADDING_M = (ROBOT_RADIUS_MM + CLEARANCE_MARGIN_MM) / 1000
NUMBER = r'[-+]?(?:\d+(?:\.\d*)?|\.\d+)(?:[eE][-+]?\d+)?'


def code_only(text):
    # Preserve offsets while hiding strings/comments that could contain braces.
    return re.sub(r'"(?:\\.|[^"\\])*"|#[^\n]*',
                  lambda match: ' ' * len(match.group()), text)


def braced(text, opening):
    depth = 0
    for index in range(opening, len(text)):
        depth += (text[index] == '{') - (text[index] == '}')
        if depth == 0:
            return text[opening + 1:index]
    raise ValueError('Unclosed Webots node')


def values(text, field, count, default=None):
    match = re.search(r'\b' + field + r'\s+(' + NUMBER +
                      (r'\s+' + NUMBER) * (count - 1) + ')', text)
    if match:
        return tuple(map(float, match[1].split()))
    if default is not None:
        return default
    raise ValueError(f'Missing {field} in collision geometry')


def rotate(point, rotation):
    x, y, z, angle = rotation
    norm = math.sqrt(x*x + y*y + z*z)
    if abs(angle) < 1e-12:
        return point
    if norm == 0:
        raise ValueError('Rotation axis cannot be zero')
    axis = (x/norm, y/norm, z/norm)
    dot = sum(a*b for a, b in zip(axis, point))
    cross = (axis[1]*point[2] - axis[2]*point[1],
             axis[2]*point[0] - axis[0]*point[2],
             axis[0]*point[1] - axis[1]*point[0])
    return tuple(p*math.cos(angle) + c*math.sin(angle) + a*dot*(1-math.cos(angle))
                 for p, c, a in zip(point, cross, axis))


def footprints(world_text):
    text = code_only(world_text)
    result = []
    for match in re.finditer(r'^DEF\s+(\w+)\s+(Solid|Robot)\s*\{', text, re.M):
        name = match[1]
        node = braced(text, match.end() - 1)
        if name in TERRAIN or re.search(r'\bphysics\s+Physics\s*\{', node):
            continue

        # The generated field references collision geometry defined in each node.
        # Fail on an unfamiliar solid instead of silently leaving it traversable.
        reference = re.search(r'\bboundingObject\s+USE\s+(\w+)', node)
        if not reference:
            raise ValueError(f'{name}: expected a boundingObject USE reference')
        geometry = re.search(r'\bDEF\s+' + re.escape(reference[1]) +
                             r'\s+(Box|Cylinder|IndexedFaceSet)\s*\{', node)
        if not geometry:
            raise ValueError(f'{name}: unsupported collision geometry')
        shape = geometry[1]
        body = braced(node, geometry.end() - 1)
        translation = values(node, 'translation', 3, (0, 0, 0))
        rotation = values(node, 'rotation', 4, (0, 0, 1, 0))

        if shape == 'Cylinder':
            # The field's cylinders are upright along Webots' local Z axis.
            axis = rotate((0, 0, 1), rotation)
            if abs(abs(axis[2]) - 1) > 1e-8:
                raise ValueError(f'{name}: tilted cylinders need explicit projection')
            radius, = values(body, 'radius', 1)
            result.append((name, 'circle', (*translation[:2], radius)))
            continue

        if shape == 'Box':
            size = values(body, 'size', 3)
            points = itertools.product(*[(-side/2, side/2) for side in size])
        else:
            coordinates = re.search(r'\bpoint\s*\[([^]]+)\]', body)
            if not coordinates:
                raise ValueError(f'{name}: mesh has no coordinates')
            numbers = list(map(float, re.findall(NUMBER, coordinates[1])))
            if len(numbers) % 3:
                raise ValueError(f'{name}: incomplete mesh vertex')
            points = zip(numbers[::3], numbers[1::3], numbers[2::3])

        transformed = [tuple(a+b for a, b in zip(rotate(point, rotation), translation))
                       for point in points]
        xs, ys = [p[0] for p in transformed], [p[1] for p in transformed]
        result.append((name, 'box', (min(xs), min(ys), max(xs), max(ys))))
    return result


def grid_config():
    return VIVE_MIN_COORD, VIVE_MAX_COORD, VIVE_UNITS_PER_CELL


def intersects(bounds, shape, padding=0.0):
    x0, y0, x1, y1 = bounds
    _, kind, coordinates = shape
    if kind == 'box':
        left, bottom, right, top = coordinates
        # Distance between the cell rectangle and obstacle rectangle. Comparing
        # with a radius gives rounded padding at corners instead of square bumps.
        dx = max(left - x1, 0, x0 - right)
        dy = max(bottom - y1, 0, y0 - top)
        return dx*dx + dy*dy <= padding*padding
    x, y, radius = coordinates
    dx = max(x0 - x, 0, x - x1)
    dy = max(y0 - y, 0, y - y1)
    return dx*dx + dy*dy <= (radius + padding)**2


def make_map(world_text, padding=OBSTACLE_PADDING_M):
    if not math.isfinite(padding) or padding < 0:
        raise ValueError('Obstacle padding must be finite and nonnegative')
    shapes = footprints(world_text)
    # Opt-in experiment: extend the inner ramp rail's exclusion toward the
    # entrance and into the ramp, encouraging alignment before climbing.
    # Zero preserves the production map. Units are physical meters.
    extra = float(os.environ.get('TEAM12_RAMP_ENTRY_EXCLUSION_M', '0'))
    if not math.isfinite(extra) or not 0 <= extra <= .15:
        raise ValueError('Ramp entry exclusion must be between 0 and .15 m')
    if extra:
        for name, kind, coordinates in list(shapes):
            if name in ('RED_INNER_TOP', 'BLUE_INNER_TOP'):
                x0, y0, x1, y1 = coordinates
                if name.startswith('RED'):
                    x1 = min(x1, x0 + .35)
                    x0 -= extra
                else:
                    x0 = max(x0, x1 - .35)
                    x1 += extra
                shapes.append((name + '_ENTRY_EXCLUSION', 'box',
                               (x0, y0, x1, y1 + extra)))
    # Derive the extents from the saved floor, matching the adapter's centered
    # ENU -> 1000..8000 Vive mapping (different scale along each field axis).
    floor = re.search(r'DEF\s+FIELD_FLOOR\s+Solid\s*\{', code_only(world_text))
    if not floor:
        raise ValueError('Missing field floor')
    node = braced(code_only(world_text), floor.end() - 1)
    length, width, _ = values(node, 'size', 3)
    center_x, center_y, _ = values(node, 'translation', 3)
    minimum, maximum, cell_size = grid_config()
    count = (maximum - minimum) // cell_size + 1
    corridor_width = float(os.environ.get('TEAM12_RAMP_CORRIDOR_WIDTH_M', '0'))
    corridor_center = float(os.environ.get('TEAM12_RAMP_CORRIDOR_CENTER_Y_M', '.51'))
    if not math.isfinite(corridor_center) or not .40 <= corridor_center <= .60:
        raise ValueError('Ramp corridor center must be between .40 and .60 m')
    corridor_entry = float(os.environ.get('TEAM12_RAMP_CORRIDOR_ENTRY_X_M', '1.50'))
    if not math.isfinite(corridor_width) or not 0 <= corridor_width <= .25:
        raise ValueError('Ramp corridor width must be between 0 and .25 m')
    if not math.isfinite(corridor_entry) or not 1.4097 <= corridor_entry <= 1.60:
        raise ValueError('Ramp corridor entry must be between 1.4097 and 1.60 m')
    cells = []
    for y in range(count):
        for x in range(count):
            # Navigation targets cell centers. Testing the entire tile adds up to
            # half a cell of unintended clearance (26 mm along the long axis).
            cx = min((x + .5) * cell_size, maximum-minimum)
            cy = min((y + .5) * cell_size, maximum-minimum)
            px = center_x - length/2 + cx/(maximum-minimum)*length
            py = center_y - width/2 + cy/(maximum-minimum)*width
            bounds = (px, py, px, py)
            # Work in meters so padding has the same physical size on both axes,
            # even though an X cell is wider than a Y cell in this field.
            # Experimental receiver-position corridor, not a physical wall.
            # Narrow both inclines and a short flat approach, releasing exactly
            # at the platform edges. Preserve the original physical obstacles.
            outside_corridor = (corridor_width > 0 and
                .4572 <= abs(px) <= corridor_entry and py >= .2667 and
                abs(py - corridor_center) > corridor_width / 2)
            if outside_corridor or any(intersects(bounds, shape, padding) for shape in shapes):
                cells.append((x, y))
    return cells, shapes, (minimum, maximum, cell_size, count)


def render(world_text):
    cells, shapes, (minimum, maximum, cell_size, count) = make_map(world_text)
    text = code_only(world_text)
    floor = re.search(r'DEF\s+FIELD_FLOOR\s+Solid\s*\{', text)
    node = braced(text, floor.end() - 1)
    length, width, _ = values(node, 'size', 3)
    center_x, center_y, _ = values(node, 'translation', 3)
    lines = [
        '#pragma once', '', '#include <utility>', '',
        '// Generated from code/sim/world/worlds/full_game_map.wbt.',
        '// Regenerate: python code/sim/world/generate_map_obstacles.py',
        '// Points are {column, row} grid coordinates, not raw Vive coordinates.',
        '// Includes static walls, rails, goal bins, and fixed obstacles.',
        '// Floor, ramps, and platform are traversable; dynamic objects are omitted.',
        f'// Inflated by {ROBOT_RADIUS_MM} mm robot radius + {CLEARANCE_MARGIN_MM} mm clearance.',
        '// Width-based passage envelope; does not cover full turns or arm sweeps.',
        '// Cell centers inside inflated footprints are blocked, including walls.',
        f'// {len(shapes)} static collision shapes occupy {len(cells)} cells.', '',
        '// Normalized planning bounds; hardware raw coordinates are transformed by vive_calibration.h.',
        f'constexpr int MAP_VIVE_MIN_COORD = {minimum};',
        f'constexpr int MAP_VIVE_MAX_COORD = {maximum};',
        'constexpr int MAP_VIVE_ORIGIN_X = MAP_VIVE_MIN_COORD;',
        'constexpr int MAP_VIVE_ORIGIN_Y = MAP_VIVE_MIN_COORD;', '',
        '// Keep the maximum coordinate in an extra last row and column.',
        f'constexpr int MAP_VIVE_UNITS_PER_CELL = {cell_size};',
        f'constexpr int MAP_GRID_WIDTH = {count};',
        f'constexpr int MAP_GRID_HEIGHT = {count};',
        'constexpr int MAP_CELL_COUNT = MAP_GRID_WIDTH * MAP_GRID_HEIGHT;', '',
        '// Physical field size and lower corner in Webots world coordinates.',
        f'constexpr float MAP_FIELD_LENGTH_MM = {length*1000:.6f}f;',
        f'constexpr float MAP_FIELD_WIDTH_MM = {width*1000:.6f}f;',
        f'constexpr float MAP_FIELD_ORIGIN_X_MM = {(center_x-length/2)*1000:.6f}f;',
        f'constexpr float MAP_FIELD_ORIGIN_Y_MM = {(center_y-width/2)*1000:.6f}f;', '',
        'struct MapGoals {',
        '    const char *name;',
        '    std::pair<int, int> coordinates;',
        '};',
        '',
        '// Website goal centers in normalized planning coordinates; convert with mapToVive.',
        'constexpr MapGoals MAP_GOALS[] = {',
        '    {"red low",   {1261, 3625}},',
        '    {"red high",  {3759, 5419}},',
        '    {"blue low",  {7739, 3625}},',
        '    {"blue high", {5241, 5419}},',
        '};',
        '',
        '// Padding used when generating the blocked cells below.',
        f'constexpr int MAP_ROBOT_RADIUS_MM = {ROBOT_RADIUS_MM};',
        f'constexpr int MAP_CLEARANCE_MARGIN_MM = {CLEARANCE_MARGIN_MM};', '',
        'constexpr std::pair<int, int> MAP_OBSTACLE_POINTS[] = {'
    ]
    for y in sorted({cell[1] for cell in cells}):
        row = [f'{{{x}, {y}}}' for x, yy in cells if yy == y]
        lines.append(f'    // Row {y}')
        for start in range(0, len(row), 8):
            lines.append('    ' + ', '.join(row[start:start+8]) + ',')
    lines += ['};', '']
    return '\n'.join(lines)


if __name__ == '__main__':
    OUTPUT.parent.mkdir(parents=True, exist_ok=True)
    OUTPUT.write_text(render(WORLD.read_text()), encoding='utf-8', newline='\n')
    cells, _, (minimum, maximum, cell_size, count) = make_map(WORLD.read_text())
    browser_grid = {'width': count, 'height': count, 'origin': [minimum, minimum],
                    'unitsPerCell': cell_size, 'blockedCells': cells}
    dashboard = ROOT.parents[1]/'src/desktop_controller/navigation-grid.js'
    dashboard.write_text('// Generated with firmware mapInfo.h; do not edit by hand.\n'
                         'window.ROBOT_MAP_CONFIG.navigationGrid = '+json.dumps(browser_grid)+';\n',
                         encoding='utf-8')
    print(OUTPUT)
