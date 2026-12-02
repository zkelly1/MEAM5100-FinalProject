"""Convert the supplied STEP assembly to color-separated, meter-scale STL meshes.

Offline only: Python 3.11 + requirements-cad.txt. Webots needs only generated files.
No component is recentered independently: nested STEP instance transforms are
composed before the single CAD-to-robot frame transform is applied.
"""
from collections import defaultdict
import hashlib
import json
import math
from pathlib import Path
import struct

from OCP.Bnd import Bnd_Box
from OCP.BRep import BRep_Tool
from OCP.BRepAdaptor import BRepAdaptor_Surface
from OCP.BRepBndLib import BRepBndLib
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.GeomAbs import GeomAbs_Cylinder
from OCP.IFSelect import IFSelect_RetDone
from OCP.Quantity import Quantity_Color
from OCP.STEPCAFControl import STEPCAFControl_Reader
from OCP.TCollection import TCollection_ExtendedString
from OCP.TDataStd import TDataStd_Name
from OCP.TDF import TDF_Label, TDF_LabelSequence
from OCP.TDocStd import TDocStd_Document
from OCP.TopAbs import TopAbs_FACE, TopAbs_REVERSED
from OCP.TopExp import TopExp_Explorer
from OCP.TopLoc import TopLoc_Location
from OCP.TopoDS import TopoDS
from OCP.XCAFDoc import XCAFDoc_DocumentTool, XCAFDoc_ColorSurf, XCAFDoc_ColorGen

ROOT = Path(__file__).resolve().parent
SOURCE = ROOT.parents[2]/'admin/project_documents/robot_building/WholeCar1202.STEP'
OUT = ROOT/'meshes/cad'
DEFLECTION_MM = .15
ANGLE_RAD = .22
MAX_TRIANGLES_PER_MESH = 20000  # Webots shadow-volume limit is 21845 per Shape.


def label_name(label):
    attr = TDataStd_Name()
    return attr.Get().ToExtString() if label.FindAttribute(TDataStd_Name.GetID_s(), attr) else str(label.Tag())


def write_stl(path, triangles):
    with path.open('wb') as stream:
        stream.write(b'Team12 STEP AP214; meters'.ljust(80,b'\0'))
        stream.write(struct.pack('<I',len(triangles)))
        for triangle in triangles:
            a,b,c = triangle
            u,v = [b[i]-a[i] for i in range(3)], [c[i]-a[i] for i in range(3)]
            normal = [u[1]*v[2]-u[2]*v[1],u[2]*v[0]-u[0]*v[2],u[0]*v[1]-u[1]*v[0]]
            length = math.sqrt(sum(x*x for x in normal))
            normal = [x/length for x in normal] if length else [0,0,0]
            stream.write(struct.pack('<12fH',*normal,*a,*b,*c,0))


def convert():
    doc = TDocStd_Document(TCollection_ExtendedString('Team12'))
    reader = STEPCAFControl_Reader()
    reader.SetColorMode(True)
    reader.SetNameMode(True)
    print('Reading STEP...',flush=True)
    assert reader.ReadFile(str(SOURCE)) == IFSelect_RetDone
    assert reader.Transfer(doc)
    shapes = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
    colors = XCAFDoc_DocumentTool.ColorTool_s(doc.Main())
    leaves=[]
    def walk(label, location, path):
        referred = TDF_Label()
        if shapes.GetReferredShape_s(label,referred):
            walk(referred,location.Multiplied(shapes.GetLocation_s(label)),path+'/'+label_name(label))
            return
        path += '/'+label_name(label)
        if shapes.IsAssembly_s(label):
            seq=TDF_LabelSequence();shapes.GetComponents_s(label,seq)
            for i in range(1,seq.Length()+1):walk(seq.Value(i),location,path)
        else:
            shape=shapes.GetShape_s(label)
            box=Bnd_Box();BRepBndLib.AddOptimal_s(shape.Moved(location),box)
            leaves.append((label_name(label),path,shape,label,location,list(box.Get())))
    roots=TDF_LabelSequence();shapes.GetFreeShapes(roots)
    for i in range(1,roots.Length()+1):walk(roots.Value(i),TopLoc_Location(),'')
    wheels=[x for x in leaves if x[0]=='pololu-wheel-70x8mm-blue']
    assert len(wheels)==2
    # CAD +Y is vertical, -X is forward, +Z is left. Origin: axle ground projection.
    origin=[sum((w[5][0]+w[5][3])/2 for w in wheels)/2,
            min(w[5][1] for w in wheels),
            sum((w[5][2]+w[5][5])/2 for w in wheels)/2]
    def robot_point(p):
        return [-(p[0]-origin[0])*.001,(p[2]-origin[2])*.001,(p[1]-origin[1])*.001]
    def direction(v):return [-v[0],v[2],v[1]]
    def color_of(item, fallback):
        c=Quantity_Color()
        for kind in (XCAFDoc_ColorSurf,XCAFDoc_ColorGen):
            if (colors.GetColor_s(item,kind,c) if isinstance(item,TDF_Label) else colors.GetColor(item,kind,c)):return [round(c.Red(),6),round(c.Green(),6),round(c.Blue(),6)]
        return fallback
    OUT.mkdir(parents=True,exist_ok=True)
    previous_files=set()
    if (OUT/'assembly.json').exists():
        previous=json.loads((OUT/'assembly.json').read_text())
        previous_files={m['file'] for p in previous['parts'] for m in p['meshes']}
    parts=[]
    for index,(name,path,shape,label,loc,bounds) in enumerate(leaves):
        base=color_of(label,[.55,.58,.62])
        mesh=BRepMesh_IncrementalMesh(shape,DEFLECTION_MM,False,ANGLE_RAD,True);mesh.Perform()
        groups=defaultdict(list);cylinders=[]
        ex=TopExp_Explorer(shape,TopAbs_FACE)
        while ex.More():
            face=TopoDS.Face_s(ex.Current());face_loc=TopLoc_Location()
            tri=BRep_Tool.Triangulation_s(face,face_loc)
            color=tuple(color_of(face,base))
            if tri:
                transform=loc.Multiplied(face_loc).Transformation()
                verts=[robot_point(tri.Node(i).Transformed(transform).Coord()) for i in range(1,tri.NbNodes()+1)]
                for i in range(1,tri.NbTriangles()+1):
                    ids=list(tri.Triangle(i).Get())
                    if face.Orientation()==TopAbs_REVERSED:ids[1],ids[2]=ids[2],ids[1]
                    points=[verts[j-1] for j in ids]
                    groups[color].append(points)
            surface=BRepAdaptor_Surface(face)
            if surface.GetType()==GeomAbs_Cylinder:
                cyl=surface.Cylinder();t=loc.Transformation()
                cylinders.append({'radius_m':cyl.Radius()*.001,
                    'point':robot_point(cyl.Location().Transformed(t).Coord()),
                    'axis':direction(cyl.Axis().Direction().Transformed(t).Coord())})
            ex.Next()
        all_points=[v for triangles in groups.values() for tri in triangles for v in tri]
        bbox=[[min(p[i] for p in all_points) for i in range(3)],
              [max(p[i] for p in all_points) for i in range(3)]]
        files=[]
        for color,triangles in sorted(groups.items()):
            # Split without decimating: preserve every CAD triangle and permit shadows.
            for first in range(0,len(triangles),MAX_TRIANGLES_PER_MESH):
                chunk=triangles[first:first+MAX_TRIANGLES_PER_MESH]
                filename=f'part_{index:02d}_{len(files):02d}.stl'
                write_stl(OUT/filename,chunk)
                files.append({'file':filename,'color':color,'triangles':len(chunk),
                              'sha256':hashlib.sha256((OUT/filename).read_bytes()).hexdigest()})
        parts.append({'id':index,'name':name,'assembly_path':path,'bbox_m':bbox,'meshes':files,'cylinders':cylinders})
        print(index,name,sum(f['triangles'] for f in files),'triangles',flush=True)
    manifest={'source':str(SOURCE.relative_to(ROOT.parents[2])).replace('\\','/'),
              'source_sha256':hashlib.sha256(SOURCE.read_bytes()).hexdigest(),
              'converter':'cadquery-ocp 7.8.1.1','linear_deflection_mm':DEFLECTION_MM,'angular_deflection_rad':ANGLE_RAD,'max_triangles_per_mesh':MAX_TRIANGLES_PER_MESH,
              'cad_origin_mm':origin,'frame':'robot x=-CAD X, y=CAD Z, z=CAD Y; meters; axle ground projection',
              'parts':parts}
    (OUT/'assembly.json').write_text(json.dumps(manifest,indent=2)+'\n',encoding='utf-8')
    print('Converted',len(parts),'instances',flush=True)
    from style_cad import style
    style(OUT)
    current=json.loads((OUT/'assembly.json').read_text())
    current_files={m['file'] for p in current['parts'] for m in p['meshes']}
    for name in previous_files-current_files:
        target=(OUT/name).resolve()
        assert target.parent==OUT.resolve() and target.name.startswith('part_') and target.suffix=='.stl'
        target.unlink(missing_ok=True)

if __name__=='__main__':convert()
