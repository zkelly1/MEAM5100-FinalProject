"""Check the deliverable CAD bundle without needing the offline CAD library."""
import hashlib
from collections import Counter
import json
import math
from pathlib import Path
import struct
import unittest

ROOT = Path(__file__).resolve().parents[1]


class CadGeometryTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.manifest = json.loads((ROOT/'meshes/cad/assembly.json').read_text())
        cls.config = json.loads((ROOT/'config/robot.json').read_text())
        cls.parts = {p['id']: p for p in cls.manifest['parts']}

    def test_complete_source_and_mesh_bundle(self):
        source = ROOT.parents[2]/self.manifest['source']
        self.assertEqual(hashlib.sha256(source.read_bytes()).hexdigest(), self.manifest['source_sha256'])
        self.assertEqual(len(self.parts), 39)
        assigned = [i for group in self.config['cad']['groups'].values() for i in group]
        self.assertEqual(sorted(assigned), sorted(self.parts))
        proto = (ROOT/'protos/Team12Robot.proto').read_text()
        files = set()
        total = 0
        for part in self.parts.values():
            for mesh in part['meshes']:
                path = ROOT/'meshes/cad'/mesh['file']
                data = path.read_bytes()
                count = struct.unpack_from('<I', data, 80)[0]
                self.assertEqual(len(data), 84+50*count)
                self.assertEqual(count, mesh['triangles'])
                self.assertLessEqual(count, 20000)  # Webots per-Shape shadow limit.
                self.assertEqual(hashlib.sha256(data).hexdigest(), mesh['sha256'])
                self.assertEqual(proto.count('../meshes/cad/'+mesh['file']+'"'), 1)
                files.add(mesh['file'])
                total += count
        self.assertEqual(total, 687948)  # No geometry lost by splitting large shapes.
        self.assertEqual(files, {p.name for p in (ROOT/'meshes/cad').glob('*.stl')})

    def test_cad_units_frame_and_ground_support(self):
        lo, hi = self.parts[0]['bbox_m']
        self.assertAlmostEqual(hi[0]-lo[0], .2286, places=6)
        self.assertAlmostEqual(lo[2], .04, places=6)
        wheels = self.config['cad']['wheels']
        self.assertAlmostEqual(wheels['left']['pivot'][1]-wheels['right']['pivot'][1], .1455, places=6)
        for side in ('left', 'right'):
            wheel = wheels[side]
            self.assertAlmostEqual(wheel['pivot'][2]-wheel['radius'], 0, places=7)
            lo, hi = self.parts[wheel['part']]['bbox_m']
            self.assertAlmostEqual((lo[0]+hi[0])/2, 0, places=6)
            self.assertLess(lo[2], .00015)
            self.assertGreater(hi[2], .0698)
        caster = self.config['cad']['caster']
        self.assertLess(abs(caster['pivot'][2]-caster['radius']), .0002)

    def test_collision_parts_rejoin_all_material_surfaces(self):
        ids=self.config['cad']['body_collision_mesh_parts']+self.config['cad']['servo_collision_parts']['scoop']
        proto=(ROOT/'protos/Team12Robot.proto').read_text()
        for part_id in ids:
            expected=Counter()
            for mesh in self.parts[part_id]['meshes']:
                data=(ROOT/'meshes/cad'/mesh['file']).read_bytes()
                expected.update(data[i:i+50] for i in range(84,len(data),50))
            filename=f'part_{part_id:02d}.stl'
            data=(ROOT/'meshes/collision'/filename).read_bytes()
            self.assertEqual(len(data),84+50*struct.unpack_from('<I',data,80)[0])
            self.assertEqual(Counter(data[i:i+50] for i in range(84,len(data),50)),expected)
            self.assertIn('../meshes/collision/'+filename,proto)
        self.assertEqual(self.config['cad']['collision_model'], 'cad_meshes')

    def test_chassis_mass_properties_are_independent_of_collision_envelopes(self):
        assumed = self.config['assumed']
        x, y, z = assumed['body_center_of_mass']
        self.assertLess(x, 0)  # Behind the axle, towards the rear support.
        self.assertGreater(x, self.config['cad']['caster']['pivot'][0])
        self.assertGreater(z, 0)
        inertia = assumed['body_inertia']
        self.assertTrue(all(i > 0 for i in inertia))
        self.assertLessEqual(max(inertia), sum(inertia)-max(inertia))
        proto = (ROOT/'protos/Team12Robot.proto').read_text()
        self.assertIn('centerOfMass [ -0.035 0 0.085 ]', proto)

    def test_scoop_tucks_out_and_up_without_clipping_the_floor(self):
        cfg = self.config['servos']['scoop']
        pivot = cfg['pivot']
        vertices = []
        for mesh in self.parts[24]['meshes']:
            data = (ROOT/'meshes/cad'/mesh['file']).read_bytes()
            for offset in range(84, len(data), 50):
                values = struct.unpack_from('<12fH', data, offset)[3:12]
                vertices.extend(tuple(values[i:i+3]) for i in (0, 3, 6))
        tip = min(vertices, key=lambda p: p[0])
        def rotated(point, command):
            angle = math.radians((command-cfg['zero_degrees'])*cfg['scale'])
            x, z = point[0]-pivot[0], point[2]-pivot[2]
            return (pivot[0]+x*math.cos(angle)+z*math.sin(angle),
                    pivot[2]-x*math.sin(angle)+z*math.cos(angle))
        self.assertLess(rotated(tip, 0)[0], pivot[0])
        self.assertGreater(rotated(tip, 150)[0], pivot[0])
        self.assertGreater(rotated(tip, 180)[1], pivot[2])
        for command in range(181):
            angle = math.radians((command-cfg['zero_degrees'])*cfg['scale'])
            self.assertGreaterEqual(angle+1e-10, cfg['min_position'])
            self.assertLessEqual(angle-1e-10, cfg['max_position'])
            self.assertGreater(min(rotated(p, command)[1] for p in vertices), 0)

    def test_kicker_axis_matches_cad_and_upper_axis_is_horizontal_sweep(self):
        scoop = self.config['servos']['scoop']
        for part_id, radius in ((21, .006), (29, .003683)):
            cylinder = next(c for c in self.parts[part_id]['cylinders'] if abs(c['radius_m']-radius)<1e-7)
            self.assertAlmostEqual(cylinder['point'][0], scoop['pivot'][0], places=7)
            self.assertAlmostEqual(cylinder['point'][2], scoop['pivot'][2], places=7)
            self.assertAlmostEqual(abs(cylinder['axis'][1]), 1, places=7)
        self.assertEqual(scoop['axis'], [0,1,0])
        self.assertEqual(scoop['zero_degrees'], 0)
        swing = self.config['servos']['swing']
        self.assertEqual(swing['axis'], [0,0,1])
        lo, hi = self.parts[5]['bbox_m']
        for axis in (0,1):
            self.assertGreater(swing['pivot'][axis], lo[axis])
            self.assertLess(swing['pivot'][axis], hi[axis])
        self.assertGreater(swing['pivot'][2], hi[2])
        self.assertEqual(self.config['cad']['groups']['swing'], [38])
        hardware = self.config['supplemental_hardware']
        self.assertEqual(len(hardware['standoffs']), 12)

    def test_december_revision_retains_supplemental_hardware_at_mount_holes(self):
        self.assertIn('WholeCar1202.STEP', self.manifest['source'])
        self.assertEqual(self.parts[36]['name'], 'Part3^WholeCar1202')
        self.assertEqual(self.parts[37]['name'], 'MirrorTopHatMount^WholeCar1202')
        for part in (36, 37):
            self.assertIn(part, self.config['cad']['groups']['body'])
            self.assertIn(part, self.config['cad']['body_collision_mesh_parts'])
        holes = [c['point'] for c in self.parts[5]['cylinders']
                 if abs(c['radius_m'] - .0017) < 1e-8]
        hardware = self.config['supplemental_hardware']
        for x, y, bottom, top in hardware['standoffs'][8:]:
            self.assertTrue(any(abs(x-h[0]) < 1e-7 and abs(y-h[1]) < 1e-7 for h in holes))
        self.assertNotIn('arm_size', hardware)
        self.assertAlmostEqual(self.config['servos']['swing']['pivot'][0], -.05934070976491876)
        self.assertAlmostEqual(self.config['servos']['swing']['pivot'][1], -.044)


if __name__ == '__main__':
    unittest.main()
