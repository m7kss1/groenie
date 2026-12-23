"""Groenie Pirate • Groene AI | visual prototype, all design dimensions in mm.
Run with Blender 4.3.2 in a fresh scene:
    blender -b --factory-startup --python-exit-code 1 -P display.py -- build
Outputs are written to the current directory. For design work use the included
.blend or save a copy of this script, edit the controls and run again.
"""
import bpy, bmesh, sys, os, math
from math import sin,cos,pi,radians,sqrt
from mathutils import Vector, Matrix
from pathlib import Path
if len(bpy.data.objects)>3 or bpy.data.filepath:
    raise RuntimeError("Run in a new factory startup scene only.")
args=sys.argv[sys.argv.index('--')+1:] if '--' in sys.argv else []
BUILD='build' in args
OUT=Path.cwd()
MM=.001
HEAD_TILT=-7
HEAD_YAW=8
SHELL='#F7F9EA'
LEAF='#9CDE35'
GREEN='#009254'
LED='#4BFFA3'
STANCE=21.5

bpy.ops.object.select_all(action='SELECT')
bpy.ops.object.delete(use_global=False)
scene=bpy.context.scene
scene.unit_settings.system='METRIC'
scene.unit_settings.length_unit='MILLIMETERS'
scene.unit_settings.scale_length=1
def collection(name,parent=None):
    c=bpy.data.collections.new(name)
    (parent or scene.collection).children.link(c)
    return c
design=collection('GROENIE PIRATE   /   05')
stage=collection('STUDIO   /   Cycles')
C=design
def color(h):
    x=tuple(int(h[n:n+2],16)/255 for n in (1,3,5))
    return tuple(c/12.92 if c<=.04045 else ((c+.055)/1.055)**2.4 for c in x)+(1,)
def material(n,h,r=.34,m=0,emit=0,coat=0,spec=.4):
    a=bpy.data.materials.new(n)
    a.use_nodes=True
    p=a.node_tree.nodes.get('Principled BSDF')
    p.inputs['Base Color'].default_value=color(h)
    p.inputs['Roughness'].default_value=r
    p.inputs['Metallic'].default_value=m
    p.inputs['Coat Weight'].default_value=coat
    p.inputs['Coat Roughness'].default_value=.22
    p.inputs['Specular IOR Level'].default_value=spec
    if emit:
        p.inputs['Emission Color'].default_value=color(h)
        p.inputs['Emission Strength'].default_value=emit
    a.diffuse_color=color(h)
    return a
def rad(x):return tuple(radians(v) for v in x)
def mm(x):return Vector(x)*MM
def new(n,data,p,loc,rot=(0,0,0),mat=None):
    ob=bpy.data.objects.new(n,data)
    C.objects.link(ob)
    ob.parent=p
    ob.location=mm(loc)
    ob.rotation_euler=rad(rot)
    if mat: data.materials.append(mat)
    if not data:
        ob.empty_display_type='PLAIN_AXES'
        ob.empty_display_size=.006
    return ob
def joint(n,p=None,loc=(0,0,0),rot=(0,0,0)):
    return new(n,None,p,loc,rot)
def mesh(n,p,verts,faces,mat,loc=(0,0,0),rot=(0,0,0),smooth=True):
    data=bpy.data.meshes.new(n)
    data.from_pydata([mm(v) for v in verts],[],faces)
    data.update()
    bm=bmesh.new()
    bm.from_mesh(data)
    bmesh.ops.recalc_face_normals(bm,faces=list(bm.faces))
    bm.to_mesh(data)
    bm.free()
    if smooth:
        data.polygons.foreach_set('use_smooth',[True]*len(data.polygons))
    return new(n,data,p,loc,rot,mat)
def rings(n,p,v,N,mat,loc,rot):
    f=[]
    for i in range(len(v)//N-1):
        for j in range(N):
            a=i*N+j
            b=i*N+(j+1)%N
            f.append((a,b,b+N,a+N))
    f.extend([tuple(reversed(range(N))),tuple(range(len(v)-N,len(v)))])
    return mesh(n,p,v,f,mat,loc,rot)
def signpow(x,t):
    return math.copysign(abs(x)**t,x)
# Variable cross-section moulds in XZ or XY. Each ring defines its own
# width, height, exponent, and (optionally) offset.
def loft(n,p,loc,profile,mat,axis='Y',rot=(0,0,0),N=80):
    v=[]
    for h,x,y,u,*offset in profile:
        dx,dy=offset if offset else (0,0)
        for i in range(N):
            a=2*pi*i/N
            A=dx+x*signpow(cos(a),2/u)
            B=dy+y*signpow(sin(a),2/u)
            v.append((A,h,B) if axis=='Y' else (A,B,h))
    return rings(n,p,v,N,mat,loc,rot)
def bevel(ob,b,s=5):
    if b:
        m=ob.modifiers.new('Soft tooling radius','BEVEL')
        m.width=b*MM;m.segments=s;m.harden_normals=True
        m.limit_method='ANGLE';m.angle_limit=.42
        w=ob.modifiers.new('Face normals','WEIGHTED_NORMAL')
        w.keep_sharp=True
    return ob
def box(n,p,loc,dim,b,mat,rot=(0,0,0)):
    x,y,z=[i/2 for i in dim]
    v=[(i*x,j*y,k*z) for k in (-1,1) for j in (-1,1) for i in (-1,1)]
    f=[(3,2,0,1),(4,6,7,5),(0,4,5,1),(1,5,7,3),(3,7,6,2),(2,6,4,0)]
    ob=mesh(n,p,v,f,mat,loc,rot,False)
    return bevel(ob,b,7)
def disk(n,p,loc,r,h,mat,axis='Z',b=0,N=48):
    rot={'X':(0,90,0),'Y':(90,0,0),'Z':(0,0,0)}.get(axis,axis)
    v=[(r*cos(2*pi*i/N),r*sin(2*pi*i/N),z) for z in (-h/2,h/2) for i in range(N)]
    ob=rings(n,p,v,N,mat,loc,rot)
    for f in ob.data.polygons[-2:]:f.use_smooth=False
    return bevel(ob,b,4)
def ball(n,p,loc,d,mat,rot=(0,0,0),N=32):
    data=bpy.data.meshes.new(n)
    bm=bmesh.new()
    bmesh.ops.create_uvsphere(bm,u_segments=N,v_segments=N//2,radius=.0005)
    bmesh.ops.scale(bm,vec=Vector(d),verts=list(bm.verts))
    bm.to_mesh(data);bm.free()
    for f in data.polygons:f.use_smooth=True
    return new(n,data,p,loc,rot,mat)
def rod(n,p,pts,r,mat,ends=True,N=12):
    pts=[Vector(v) for v in pts]
    v=[]
    for i,x in enumerate(pts):
        d=(pts[min(len(pts)-1,i+1)]-pts[max(i-1,0)]).normalized()
        a=d.cross(Vector((0,1,0)) if abs(d.y)<.98 else Vector((1,0,0))).normalized()
        b=a.cross(d).normalized()
        for j in range(N):
            t=2*pi*j/N
            v.append(x+(r*cos(t))*a+(r*sin(t))*b)
    o=rings(n,p,v,N,mat,(0,0,0),(0,0,0))
    if ends:
        for i in (0,-1):ball(n+'  cap',p,pts[i],(2*r,)*3,mat,N=16)
    return o
def check(n,p,y,z,k,mat):
    for a,b in [((-4.6,.15),(-1.35,-3.18)),((-1.35,-3.18),(4.95,3.54))]:
        rod(n,p,[(i*k,y,z+j*k) for i,j in (a,b)],1.22*k,mat)
def lettering(n,p,loc,word,width,mat,rot=(90,0,0),bold=True):
    ft=bpy.data.curves.new(n,'FONT')
    ft.body=word
    ft.align_x='CENTER';ft.align_y='CENTER'
    ft.extrude=.016;ft.resolution_u=8
    fn=('/usr/share/fonts/truetype/artifacts/dm-sans/DMSans_700Bold.ttf' if bold
        else '/usr/share/fonts/truetype/dejavu/DejaVuSansMono.ttf')
    if os.path.exists(fn):ft.font=bpy.data.fonts.load(fn,check_existing=True)
    obj=new(n,ft,p,loc,rot,mat)
    bpy.context.view_layer.update()
    scale=width*.001/(obj.bound_box[6][0]-obj.bound_box[0][0])
    obj.scale=(scale,)*3
    bpy.ops.object.select_all(action='DESELECT')
    bpy.context.view_layer.objects.active=obj
    obj.select_set(True)
    bpy.ops.object.convert(target='MESH')
    obj.select_set(False)
    return obj

import json
from mathutils import Euler
import numpy as np
pack=json.loads(Path('parts.json').read_text());geom=pack['shapes']
mint=material('Shell | spring green','#2E543F',.39,coat=.075)
warm=material('Shell | oat','#F7F6E9',.4)
mask=material('Face | midnight','#131518',.48,spec=.26)
sole=material('Pad | spring green','#C4ED19',.44)
rail=material('Frame | graphite','#2E3236',.38,.26)
black=material('Servo | black','#14171C',.41,.2)
jet=material('Interior','#070A0B',.62)
silver=material('Frame | satin alloy','#BDC5C0',.29,.62)
ti=material('Frame | steel','#5D676A',.28,.6)
glass=material('Lens | glass','#121F33',.13,.37,coat=.27)
dark=material('Graphics | dark ink','#071914',.45)
jade=material('Graphics | clover','#098846',.39)
chart=material('Graphics | lime','#C7F719',.4,emit=.53)
ivory=material('Graphics | cream','#FFFEEA',.37,emit=.16)
pink=material('Graphics | apricot','#FFA36C',.4)
blue=material('Lens | reflected light','#7DB3E0',.2,.26)
floor=material('Photo sweep','#ECE2DE',.83)
C=collection('01 | Printed parts',design)
printC=C
rig=joint('Groenie Pirate 05')
head=joint('Head pivot',rig,(0,0,237),(0,0,0))
head['about']='Display tilt only. The STEP file uses the neutral upright pose.'
def printmesh(key,name,p,xyz,angles,ma):
    o=geom[key]
    # Merge seams of the CAD tessellation and smooth curved surfaces only.
    v=np.round(np.array(o['v']),5)
    pts,idx=np.unique(v,axis=0,return_inverse=True)
    faces=idx.reshape(-1)[np.array(o['f'])]
    ob=mesh(name,p,pts.tolist(),faces.tolist(),ma,xyz,angles,True)
    bm=bmesh.new();bm.from_mesh(ob.data)
    for e in bm.edges:
        if e.calc_face_angle(2.0)>.28:e.smooth=False
    bm.to_mesh(ob.data);bm.free()
    ob['file']=key+'.stl'
    return ob
coal=material('Patch | charcoal','#353237',.51)
green=material('Spring | green','#57A946',.48)
pcb=material('PCB | reserved volume','#18705f',.36)
cu=material('PCB | contacts','#E7BF66',.3,.53)
names=['','Hood','Ear frame','Mask','Patch','Body','Sole','Shoe','Sprout']
for i,x,y,z,ang,col in pack['poses']:
    key=list(geom)[i-1]
    par=head if i in [1,2,3,4,8] else rig
    mat=[None,mint,mint,mask,coal,mint,sole,mint,green][i]
    ob=printmesh(key,'%02d | '%i+names[i],par,(x,y,z-(237 if par==head else 0)),(ang,0,0),mat)
    if i==4:ob.scale.z=-1
C=collection('02 | Surface graphics',design)
decals=joint('Graphics | face',head,(0,-55.15,0))
for s in (-1,1):
    for j in [0,1]:
        rod('Whiskers',decals,[(s*(35+j*.5),0,-16-5*j),(s*(45-j*.75),0,-15.6-5*j)],1.05,chart)
    pts=[]
    for j in range(24):
        a=pi*(.05+.81*j/23)
        pts.append((s*(5.2-5.2*cos(a)),0,-13-4.1*sin(a)))
    rod('Smile',decals,pts,1.14,chart)
    pts=[(s*x,y,z) for y in (0,-.17) for x,z in [(29,42),(42,53),(47,56),(50,56),(52,54),(53,51),(56,34),(46,39),(36,41)]]
    q=9
    mesh('Ear | inlay',decals,pts,[tuple(range(q)),tuple(range(q,2*q))]+[(i,(i+1)%q,(i+1)%q+q,i+q) for i in range(q)],sole,smooth=False)
def annulus(label,p,loc,r1,r2,z,ma):
    # Closed ring with a fully unobstructed bore.
    N=96
    v=[(r*cos(t*2*pi/N),y,r*sin(t*2*pi/N)) for r,y in [(r1,z/2),(r2,z/2),(r2,-z/2),(r1,-z/2)] for t in range(N)]
    f=[(j*N+i,j*N+(i+1)%N,((j+1)%4)*N+(i+1)%N,((j+1)%4)*N+i) for j in range(4) for i in range(N)]
    return bevel(mesh(label,p,v,f,ma,loc,smooth=False),.3,4)
annulus('Light guide | lime',decals,(-18.6,-.62,9),12.5,16.3,1.46,chart)
annulus('Light guide | rim',decals,(-18.6,-.28,9),16.33,17.35,.72,rail)
# White ClickHouse glyph from the supplied image, normalized by a factor of 18 / 290.
label=joint('Graphics | chest',rig,(0,-47.08,138))
f=18/290
for x,w,h in [(0,32,289),(65,32,289),(129,32,289),(193,32,289),(257,33,65)]:
    box('ClickHouse | bar',label,((x+w/2-145)*f,0,0),(w*f,.15,h*f),.067,ivory)
lettering('ClickHouse Inc',label,(0,100.16,7),'ClickHouse Inc',48,ivory,(90,0,180))
# Sprout, pirate band and service marks.
ball('Leaf | lime inset',decals,(11,31.12,67),(32,.43,13.4),sole,(0,-48,0))
for s in (-1,1):
    P=joint('Tools | crossed spanners',decals,(30,-12.58-(.14 if s==1 else 0),-.4),(0,s*48,0))
    box('Tool | handle',P,(0,0,0),(2.03,.22,20.1),.093,ivory)
    for k in (-1,1):
        vv=[(k*x,y,k*(z+10)) for y in [-.12,.12] for x,z in [(-1,-2.35),(-2.2,-1.65),(-2.7,.1),(-2.25,1.6),(-1.25,2.4),(-1.25,-.2),(0,-.92),(1.25,-.2),(1.25,2.4),(2.25,1.6),(2.7,.1),(2.2,-1.65),(1,-2.35)]]
        e=13
        mesh('Tool | jaws',P,vv,[tuple(range(e)),tuple(range(e,e*2))]+[(i,(i+1)%e,(i+1)%e+e,i+e) for i in range(e)],ivory,smooth=False)
def band(points):
    vv=[]
    for x,y,z in points:
        d=Vector((x,y+5,0)).normalized()
        for u,w in [(0,-3.1),(1.05,-3.1),(1.05,3.1),(0,3.1)]:
            vv.append((x+d.x*u,y+u*d.y,z+w))
    rings('Patch | strap',decals,vv,4,coal,(0,55.15,0),(0,0,0))
band([(-64,-49,28),(-55,-55,31),(-40,-55.2,32),(-30,-55.2,31),(-3,-55.4,24),(5,-56,23)])
band([(45,-56,18),(55,-55,17),(67,-49,15)])
# A continuous 6 mm strap rides just outside the cheek radius.
pts=[]
for s in (-1,1):
    group=[]
    for n in range(21):
        u=n/20;h=(28 if s==-1 else 15)*(1-u)+18*u
        roll=max(h-10,0)
        x=34+sqrt(36**2-roll**2)
        group.append((s*x,-49+91*u,h))
    if s>0:group.reverse()
    if s>0:pts.extend([(-64.8,45.19,18),(0,45.35,18),(64.8,45.19,18)])
    pts.extend(group)
band(pts)
C=collection('03 | Layout references • unverified hardware',design)
hardware=joint('Frame | mockup',rig)
sensor=joint('Optics | mockup',head)
for s in (-1,1):
    disk('Hood | screw',decals,(40*s,100.70,-3),2.95,1.31,silver,'Y',.47)
    disk('Hood | hex',decals,(40*s,101.41,-3),1.25,.17,black,'Y',.04,6)
# Aperture pair moved together relative to the stock optical frames.
# |dX|=24.0 mm, |dY|=10.2912 mm. The small PCB blocks are placeholders.
box('RGB | PCB reserve',sensor,(-17.5,-39,9),(24,1.6,24),.4,pcb)
box('RGB | mount',sensor,(-17.5,-43,9),(17,6.6,17),1.12,black)
for y,r,h,ma in [(-48.7,8.2,10.6,rail),(-54.05,10,2.65,ti),(-55.04,9.23,1.12,black),(-55.39,7.06,.76,rail),(-55.62,6.5,.4,jet),(-55.79,4.91,.37,glass),(-55.94,3.16,.22,jet)]:
    disk('RGB | M12 reference',sensor,(-17.5,y,9),r,h,ma,'Y',min(h*.38,.59),64)
disk('RGB | glint',sensor,(-19.1,-56.03,11.1),1.02,.08,blue,'Y',.03,32)
disk('RGB | glint',sensor,(-19.55,-56.11,11.5),.55,.09,ivory,'Y',.03,26)
box('ToF | carrier reserve',sensor,(6.5,-63.9,9),(14,1.0,10),.28,black)
box('ToF | VL53L8CX',sensor,(6.5,-64.8962,9),(6.4,1.75,3),.2,jet)
box('ToF | dark baffle',sensor,(13,-64.6,9),(6.6,.6,8),.24,black)
camD=bpy.data.cameras.new('head_camera')
camD.type='PERSP';camD.sensor_fit='HORIZONTAL';camD.sensor_width=36
camD.lens=18/math.tan(radians(42.5));camD.clip_start=.0002;camD.clip_end=8;camD.display_size=.01
rgb=new('head_camera',camD,sensor,(-17.5,-55.55,9),(90,0,180))
tof=joint('tof',sensor,(6.5,-65.8412,9),(90,0,180))
rgb['note']='Virtual origin in lens. Nominal 85 degree pinhole. Confirm and recalibrate for the actual module.'
tof['note']='Nominal 8x8, 45 degrees. Verify both emitter and receiver cones with real hardware.'
# Separate blocks for the SoC assembly and cooling. These are size budgets.
box('RK3566 | 68 x 42 reserve',sensor,(0,4,29),(68,42,1.6),.42,pcb)
box('RK3566 | sink',sensor,(0,3,31.05),(26,26,2),.61,ti)
for j in range(-5,6):box('RK3566 | fin',sensor,(j*2.35,3,33.38),(1,25,3.5),.34,ti)
disk('Fan | envelope',sensor,(0,3,38.2),14,5.9,rail,'Z',.58,48)
for j in range(7):
    a=j*360/7
    p=joint('Cooling',sensor,(0,3,41.43),(0,0,a))
    box('Fan | rotor',p,(8,0,0),(9,3.2,1.2),.45,black,(0,0,25))
disk('Fan | hub',sensor,(0,3,41.55),4.3,1.38,black,'Z',.22)

def between(n,p,A,B,dim,b,ma):
    a=Vector(A);v=Vector(B)-a
    o=box(n,p,a+v/2,(dim[0],dim[1],v.length),b,ma)
    o.rotation_euler=v.to_track_quat('Z','X').to_euler()
    return o
# Origin points and axes computed from the Pollen MJCF in the HOME pose.
# Mesh origins aren't the measured centres. Offset to the estimated casing.
poses=json.loads(Path('positions.json').read_text())
servo_names=['L hip yaw','R hip yaw','L hip roll','L knee','L hip pitch','L ankle','Neck pitch','Head pitch','Head yaw','Head roll','Jaw','R hip roll','R knee','R hip pitch','R ankle']
for key,(pos,basis) in poses.items():
    if not key.startswith('xl330'):continue
    ix=int(key.split('_')[-1])
    pos=np.array(pos)-np.array((0,0,2.82))
    pivot=joint('XL330 | '+servo_names[ix],hardware,pos)
    pivot.rotation_euler=Matrix(basis).to_euler()
    # Envelope 26 across shaft, 20 wide and 34 tall. External plate is a separate item.
    box('Motor | '+servo_names[ix],pivot,(0,0,-7),(26,20,34),2.16,black)
    box('Motor | seam',pivot,(0,0,-16),(26.1,20.05,.8),.28,rail)
    for k in (-1,1):
        for off,scale,thick,ma in [(13,9.72,2.2,rail),(14.3,8.48,1.9,jet),(15.4,6.86,1.42,silver),(16.21,3.37,1,ti)]:
            disk('Joint | '+servo_names[ix],pivot,(off*k,0,0),scale,thick,ma,'X',min(thick*.3,.5),40)
        disk('Axis | cap',pivot,(16.79*k,0,0),1.6,.24,jet,'X',.04,6)
        for j in range(4):
            t=math.pi*j/2
            disk('Axis | holes',pivot,(16.17*k,cos(t)*4.95,sin(t)*4.95),.8,.22,jet,'X',.02,12)
for side in [-1,1]:
    def v(x,y,z):return (x*side,y,z)
    for a,b,thick in [((17.5,24.5,156),(17.5,15,194),4),((66,-5,96),(63,17,61),3.7),((36,17,62),(32,-1,24),4),((36,17,62),(37,-5,98),3.5),((61,-1,23),(61,-1,10),3.8)]:
        if a[2]==156: a=(14,-27,149.68);b=(14,-10,196.69)
        between('Frame | pivot link',hardware,v(*a),v(*b),(thick,16),1.44,rail)
    box('Frame | centre brace',hardware,v(31,-4,98),(20,21,21),3.03,rail)
    box('Frame | boot plate',hardware,v(42.43,-1.3,10.1),(36.55,41,7.1),2.56,rail)
    for p,q in [((68,-5,96),(40,-5,96)),((65,17,61),(37,17,61))]:
        disk('Leg | pivot cover',hardware,v(*p),6.31,1.6,ti,'X',.56)
        disk('Leg | hex',hardware,v(p[0]+.89,p[1],p[2]),2.4,.48,jet,'X',.14,6)
    curve=[]
    for i in range(22):
        t=i/21;curve.append(v(8+5*sin(pi*t),-12+15*sin(pi*t),153+44*t))
    rod('Neck | harness',hardware,curve,1.47,rail,N=10)
box('Trunk | support',hardware,(0,2,114),(63,32,3.5),.87,rail)
box('NP-F550 | 70.6 x 38.4 x 26 reference',hardware,(0,33,115.2),(70.6,26,38.4),3.1,rail)
box('NP-F550 | side',hardware,(0,46,115.5),(62,.57,31),.25,black)
lettering('Battery label',hardware,(0,46.47,107),'NP-F550',25,ivory,(90,0,180))
box('Power | PCB reserve',hardware,(0,34,140),(61,30,1.6),.58,pcb)
box('Power | connector PCB reserve',hardware,(10,47.5,130.62),(15,6.1,1.32),.27,pcb)
# The visible inner stadium has a width of 5.78 + 2.56 = 8.34 mm.
def usb():
    N=20;points=[];faces=[]
    for y,r in [(48,1.28),(53.2,1.28),(53.2,1.58),(48,1.58)]:
        for k in [1,-1]:
            for i in range(N+1):
                u=pi*(i/N-.5)
                points.append((10+k*(2.89+r*cos(u)),y,133+k*r*sin(u)))
    M=(N+1)*2
    for j in range(4):
        for i in range(M):
            faces.append((j*M+i,j*M+(i+1)%M,((j+1)%4)*M+(i+1)%M,((j+1)%4)*M+i))
    mesh('USB-C | 8.34 x 2.56',hardware,points,faces,silver,smooth=False)
    box('USB-C | tongue',hardware,(10,50.5,133),(6.51,4.35,.67),.23,rail)
    box('USB-C | rear',hardware,(10,47.9,133),(9,.32,3.27),.15,jet)
    for j in range(12):box('USB-C | contact',hardware,(7.25+.5*j,51.58,133.34),(.21,1.39,.06),.019,cu)
usb()
for x in [-2,-7,-12]:disk('Battery | LED',hardware,(x,51.7,133),.98,3.04,chart,'Y',.23)

for s in [-1,1]:
    # External aluminium links make the load path visible in the study.
    for a,b in [((54*s,-9,58),(51*s,-14,31)),((49*s,-18,98),(57*s,-13,82)),((17*s,-30,99),(31*s,-29,97))]:
        between('Frame | outer strap',hardware,a,b,(6.4,3.8),1.45,ti)
        for x,y,z in (a,b):
            disk('Strap | end',hardware,(x,y-.46,z),4.15,3.9,silver,'Y',.7,32)
            disk('Strap | end hex',hardware,(x,y-2.5,z),1.64,.32,jet,'Y',0,6)
    between('Frame | lower rail',hardware,(51*s,-9,58),(51*s,14,62),(4.5,8),1.67,rail)
    between('Frame | upper rail',hardware,(49*s,-18,96),(51*s,0,96),(4.5,8),1.67,rail)
    between('Frame | shin brace',hardware,(54*s,-13,31),(49*s,-4,25),(5,9),1.72,rail)
    for z in [169,181]:
        disk('Neck | bolts',hardware,(s*10.4,-32.08+(z-165)*.37,z),1.78,1.3,ti,'Y',.48)
# Microphone and status light positions remain an engineering decision.

# Indicative, non-load-rated fixtures to locate the electronics.
for x in [-29,29]:
    box('Compute | rail',sensor,(x,3,20),(3,21,16.9),.94,rail)
    for y in [-12,20]:
        disk('Compute | standoff',sensor,(x,y,22.72),1.81,10.97,cu,'Z',.43,24)
    box('Trunk | locator',hardware,(x,34,136.82),(3,19,4.82),.45,ti)
box('Head | lower bridge',hardware,(0,-7,210.6),(26,16,15.2),2,rail)
box('Head | rear bridge',hardware,(0,7,215.05),(16,26,6.6),2,rail)
for i in [-1,1]:
    box('Neck | sidewall',hardware,(i*10,-19.05,172.6),(4.5,20.05,47),1.3,rail,(-20,0,0))
for i in [-1,1]:
    between('Optics | support',sensor,(-17.5+i*10.7,-38,9),(-17.5+i*10.7,-27,24),(2.8,2.8),.9,rail)
box('ToF | riser',sensor,(6.5,-57.75,9),(12,11.4,8.5),.94,black)
box('ToF | flex',sensor,(6.5,-45.1,9),(5.4,14.4,1),.36,cu)
box('RGB | flex',sensor,(.3,-38.7,9),(13.8,1,6.4),.28,cu)

C=stage
# Wide, curved seamless backdrop
cyc=[(-2000,-.08),(220,-.08)]
for i in range(1,49):
    a=pi*.5*i/48
    cyc.append((220+380*sin(a),-.08+380*(1-cos(a))))
cyc.append((600,4000))
mesh('Studio | cove',None,[(x,y,z) for (y,z) in cyc for x in (-3500,3500)],
     [(i,i+1,i+3,i+2) for i in range(0,len(cyc)*2-2,2)],floor,rot=(0,0,29))
def track(ob,point):
    ob.rotation_euler=(mm(point)-ob.location).to_track_quat('-Z','Y').to_euler()
def lamp(name,loc,at,power,size,rgb,w=0,spec=1):
    da=bpy.data.lights.new(name,'AREA');da.energy=power
    da.shape='RECTANGLE' if w else 'DISK'
    da.size=size*.001
    if w:da.size_y=w*.001
    da.color=rgb
    ob=new(name,da,None,loc)
    ob.visible_glossy=bool(spec)
    track(ob,at)
    return ob
lamp('Key',(-310,-330,500),(0,0,101),4.3,265,(1,.958,.88),295)
lamp('Fill',(330,-235,280),(0,0,98),1.75,270,(.8,.93,1),250,spec=0)
lamp('Edge',(160,185,365),(0,0,125),4.05,205,(.94,1,.95),280)
lamp('Left strip',(-270,-30,195),(0,0,125),1,75,(.9,1,1),260)
lamp('Visor strip',(-180,-260,300),(0,0,141),.24,240,(.82,.94,1),42)
lamp('Bounce',(-40,-380,60),(0,0,80),.37,180,(1,.93,.87),spec=0)
world=scene.world
world.use_nodes=True
world.node_tree.nodes.get('Background').inputs[0].default_value=(.69,.82,.91,1)
world.node_tree.nodes.get('Background').inputs[1].default_value=.48
camdata=bpy.data.cameras.new('Portrait | 76 mm')
cam=new('Portrait',camdata,None,(0,0,0));scene.camera=cam
camdata.lens=76
camdata.clip_start=.003
def position(az=-13,el=7,dist=822,aim=160):
    theta,phi=radians(az),radians(el)
    cam.location=mm((dist*sin(theta)*cos(phi),-dist*cos(theta)*cos(phi),aim+dist*sin(phi)))
    track(cam,(0,0,aim))
position()
scene.render.engine='CYCLES'
scene.cycles.samples=32 if BUILD else 6
scene.cycles.sample_clamp_indirect=3.0
scene.cycles.use_adaptive_sampling=True
scene.cycles.adaptive_threshold=.03
scene.cycles.use_denoising=False
scene.cycles.max_bounces=6
scene.cycles.diffuse_bounces=2
scene.cycles.glossy_bounces=3
scene.render.resolution_percentage=100
scene.render.resolution_x=1080 if BUILD else 600
scene.render.resolution_y=scene.render.resolution_x
scene.render.image_settings.file_format='PNG'
scene.render.image_settings.color_mode='RGB'
scene.view_settings.view_transform='AgX'
scene.view_settings.look='AgX - Medium High Contrast'
scene.view_settings.exposure=-.5
scene.render.filepath=str(OUT/('GroeniePirate.png' if BUILD else 'test.png'))
bpy.context.view_layer.update()
if BUILD:
    bpy.ops.object.select_all(action='DESELECT')
    for item in design.all_objects:item.select_set(True)
    bpy.context.view_layer.objects.active=rig
    dims=scene.render.resolution_x,scene.render.resolution_y
    scene.render.resolution_x=1280;scene.render.resolution_y=720
    bpy.ops.export_scene.gltf(filepath=str(OUT/'GroeniePirate.glb'),export_format='GLB',use_selection=True,
        export_cameras=True,export_animations=False,export_apply=True,export_yup=True,export_extras=True)
    scene.render.resolution_x,scene.render.resolution_y=dims
    bpy.ops.object.select_all(action='DESELECT')
    for area in bpy.context.screen.areas:
        if area.type=='VIEW_3D':
            sv=area.spaces.active
            sv.overlay.show_overlays=False
            sv.shading.type='SOLID';sv.shading.color_type='MATERIAL'
            sv.shading.show_cavity=True;sv.shading.cavity_type='WORLD';sv.clip_start=.001
            sv.region_3d.view_distance=.53
            sv.region_3d.view_location=(0,0,.153)
            sv.region_3d.view_rotation=cam.matrix_world.to_quaternion()
    for name in ['GroeniePirate.py','display.py']:
        bpy.data.texts.new(name).from_string(Path(name).read_text())
    bpy.data.texts.new('Read me').from_string('''Groenie Pirate 05   •   industrial design mockup
01 contains ten printed pieces. Use the supplied STLs for printing.
02 contains optional flat artwork. 03 is a visual reference only.
The neck and leg geometry is indicative and has no mechanical validation.
The 3D view shows a provisional standing pose. The STEP is in a level pose.
To rebuild, run python3 GroeniePirate.py --visual, then
blender -b --factory-startup --python-exit-code 1 -P display.py -- build
''')
    scene.render.filepath='//GroeniePirate.png'
    bpy.context.preferences.filepaths.save_version=0
    bpy.ops.wm.save_as_mainfile(filepath=str(OUT/'GroeniePirate.blend'),compress=True)
if not 'exportonly' in args:
    if 'bare' in args:decals.users_collection[0].hide_render=True
    if 'back' in args:position(146,12);bpy.data.objects['Studio | cove'].rotation_euler.z=radians(146)
    if 'level' in args:head.rotation_euler=rad((0,0,0));position(0,4)
    if not BUILD:scene.render.filepath=str(OUT/((args[0] if args else 'preview')+'.png'))
    bpy.ops.render.render(write_still=True)
