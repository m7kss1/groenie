import bpy,json,struct,math
from mathutils import Vector
import zipfile, xml.etree.ElementTree as ET
for letter in ("A","B"):
  with zipfile.ZipFile("Plate-"+letter+".3mf") as z:
    assert z.testzip()==None
    t=ET.fromstring(z.read("3D/3dmodel.model"))
    assert len(t.findall('.//{*}item'))==5
    assert len(t.findall('.//{*}object'))==4
    for ob in t.findall('.//{*}object'):
        nums=len(ob.findall('.//{*}vertex'))
        assert nums>0 and all(0<=int(v)<nums for tri in ob.findall('.//{*}triangle') for v in tri.attrib.values())
for ob in list(bpy.data.objects):
    if ob.type=='MESH' and ob.name.startswith('RGB |'):bpy.data.objects.remove(ob,do_unlink=True)
dg=bpy.context.evaluated_depsgraph_get()
scene=bpy.context.scene
for name,nx,ny,fov,aspect in [('head_camera',33,19,85,16/9),('tof',9,9,45,1),('tof',19,19,57.6,1)]:
    o=bpy.data.objects[name].evaluated_get(dg)
    tr=o.matrix_world
    for j in range(ny):
        for i in range(nx):
            x=(2*(i)/(nx-1)-1)*math.tan(math.radians(fov/2))
            y=(1-2*(j)/(ny-1))*math.tan(math.radians(fov/2))/aspect
            v=tr.to_3x3()@Vector((x,y,-1))
            ok,loc,norm,face_id,ob,mt=scene.ray_cast(dg,tr.translation,v.normalized(),distance=.3)
            assert not ok or ob.name.startswith('Studio'), (name,ob.name)
    print('Clear paths',name,nx*ny)
raw=open('GroeniePirate.glb','rb').read()
d=json.loads(raw[20:20+struct.unpack_from('<I',raw,12)[0]])
assert len([n for n in d['nodes'] if 'file' in n.get('extras',{})])==10
assert d['cameras'][0]['name']=='head_camera'
bpy.ops.wm.read_factory_settings(use_empty=True)
bpy.ops.import_scene.gltf(filepath='GroeniePirate.glb')
assert len(d['meshes'])==len([o for o in bpy.data.objects if o.type=='MESH'])
print('Validated 3MF, Blender & GLB.')

