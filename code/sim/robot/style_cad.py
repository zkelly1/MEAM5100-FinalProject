"""Apply documented component materials without changing any mesh triangles."""
from collections import defaultdict
import hashlib
import json
from pathlib import Path
import struct

MATERIALS = {
    'wood_face': {'color': [.64,.47,.28], 'roughness': .84, 'metalness': 0},
    'wood_edge': {'color': [.24,.13,.055], 'roughness': .95, 'metalness': 0},
    'rubber': {'color': [.025,.028,.032], 'roughness': .95, 'metalness': 0},
    'blue_plastic': {'color': [.035,.18,.65], 'roughness': .42, 'metalness': 0},
    'black_plastic': {'color': [.035,.042,.05], 'roughness': .48, 'metalness': 0},
    'metal': {'color': [.57,.61,.65], 'roughness': .32, 'metalness': .65},
    'brass': {'color': [.57,.39,.11], 'roughness': .35, 'metalness': .65},
    'pcb_blue': {'color': [.025,.19,.40], 'roughness': .65, 'metalness': 0},
    'pcb_green': {'color': [.025,.22,.085], 'roughness': .65, 'metalness': 0},
    'foil': {'color': [.65,.67,.70], 'roughness': .3, 'metalness': .55},
}


def material_for(part_id, record):
    values = struct.unpack('<12fH', record)
    points = [values[i:i+3] for i in (3,6,9)]
    center = [sum(p[i] for p in points)/3 for i in range(3)]
    if part_id in (0,1,2,3,4,5,36,37):
        normal_axis = {3:0,4:1,37:1}.get(part_id,2)
        return 'wood_face' if abs(values[normal_axis])>.95 else 'wood_edge'
    if part_id in (6,11):
        # Outer tire and inner blue hub meet at the STEP's 30.5 mm radius.
        return 'rubber' if min((p[0]**2+(p[2]-.035)**2)**.5 for p in points)>.030505 else 'blue_plastic'
    if part_id in (7,10):
        along=abs(center[1])
        return 'pcb_green' if along<.034 else 'brass' if .052<along<.065 else 'metal'
    if part_id==13:
        r=((center[0]+.07793)**2+(center[2]-.02476)**2)**.5
        return 'metal' if r<.010 else 'black_plastic'
    if part_id in (25,28):
        return 'black_plastic' if center[1]<-.0785 else 'pcb_blue'
    if part_id in (26,27):
        return 'black_plastic' if center[0]>.1152 else 'pcb_blue'
    if part_id in (15,17,18,19,20,22):return 'metal'
    if part_id==31:return 'foil'
    return 'black_plastic'


def style(directory):
    directory=Path(directory)
    path=directory/'assembly.json'
    manifest=json.loads(path.read_text())
    old_files={m['file'] for p in manifest['parts'] for m in p['meshes']}
    for part in manifest['parts']:
        groups=defaultdict(list)
        for mesh in part['meshes']:
            data=(directory/mesh['file']).read_bytes()
            count=struct.unpack_from('<I',data,80)[0]
            for i in range(count):
                record=data[84+50*i:84+50*(i+1)]
                groups[material_for(part['id'],record)].append(record)
        meshes=[]
        for material,records in sorted(groups.items()):
            for first in range(0,len(records),20000):
                chunk=records[first:first+20000]
                data=b'Team12 STEP AP214; meters'.ljust(80,b'\0')+struct.pack('<I',len(chunk))+b''.join(chunk)
                filename=f"part_{part['id']:02d}_{len(meshes):02d}.stl"
                (directory/filename).write_bytes(data)
                meshes.append({'file':filename,**MATERIALS[material],'material':material,'triangles':len(chunk),
                               'sha256':hashlib.sha256(data).hexdigest()})
        part['meshes']=meshes
    manifest['appearance_note']='Component material assignments are simulator styling; original STEP has a generic blue-gray appearance. Triangle coordinates are unchanged.'
    current={m['file'] for p in manifest['parts'] for m in p['meshes']}
    for name in old_files-current:
        target=(directory/name).resolve()
        assert target.parent==directory.resolve() and target.name.startswith('part_') and target.suffix=='.stl'
        target.unlink()
    path.write_text(json.dumps(manifest,indent=2)+'\n',encoding='utf-8')
    print('Styled',len(manifest['parts']),'parts in',len(current),'meshes')


if __name__=='__main__':
    style(Path(__file__).resolve().parent/'meshes/cad')
