"""Groene AI | Groenie Pirate. Print-first exterior mockup in mm.
Run with Python and CadQuery 2.7 in an empty directory.
Only the removable shells/pads are fabricated. No donor meshes are required.
"""
from pathlib import Path
import math, json, cadquery as cq
from cadquery import exporters
from cadquery import Workplane as WP

OUT=Path.cwd()
stl=OUT/'STL'
stl.mkdir(exist_ok=True)
def rr(w,h,r,t,x=0,y=0,z=0):
    return WP('XY',origin=(x,y,z)).box(w,h,t,centered=(True,True,False)).edges('|Z').fillet(r)
def peg(x,y,r,z,t):
    return WP('XY', origin=(x,y,z)).circle(r).extrude(t)
def block(x,y,z,w,h,d):
    return WP('XY',origin=(x,y,z)).box(w,h,d,centered=(True,True,False))
# All dimensions in mm, face profile in XY on the print bed.
H=237
green='#31513f'; black='#121418'; lime='#c8ed1c'; coal='#333235'
hood=rr(140,92,36,85).faces('<Z').edges().chamfer(4,3.8)
hood=hood.cut(rr(136,88,34,86,z=2).faces('<Z').edges().chamfer(3,2.7))
hood=hood.cut(block(0,-46,30,42,18,60))
for i in [-2.5,-1.5,-.5,.5,1.5,2.5]:hood=hood.cut(rr(3.9,22,1.92,5,i*8,-3,-1))
for k in [-1,1]:hood=hood.cut(peg(40*k,-3,1.7,-1,5))
# Rear flat rim for the printed ear frame. The face is glued to a shallow shelf.
rim=rr(140,92,36,15)
for s in [-1,1]:
    rim=rim.union(WP('XY').polyline([(s*x,y) for x,y in [(10,36),(53,74),(66,12),(40,3)]]).close().extrude(15))
rim=rim.clean().edges('|Z').fillet(10)
rim=rim.faces('>Z').edges().fillet(7)
rim=rim.cut(rr(108,66,23,21,z=-1)).cut(rr(116.6,74.6,27.3,4,z=12.6))
# Keep the rear rim relatively light and avoid a large unsupported roof.
# Plate and patch offset preserve the optical baseline in Pollen's MJCF.
camx,tx,cz=-17.5,6.5,9
plate=rr(116,74,27,2.4).cut(peg(camx,cz,10.6,-1,6))
plate=plate.cut(rr(18.8,13.4,2,6,tx,cz,-1))
for x,y in [(camx-13.25,cz),(camx,cz+13.25),(camx,cz-13.25)]:
    plate=plate.cut(peg(x,y,1.15,-1,5))
# Shield with a rounded bottom. Front on the bed, hollow behind the sensor.
def shield(d,z,t):
    X=21.5; Y=8; r=25.5-d; R=8-d; top=29-d
    return (WP('XY',origin=(0,0,z)).moveTo(X-r,Y)
        .threePointArc((X,Y-r),(X+r,Y)).lineTo(X+r,top-R)
        .radiusArc((X+r-R,top),-R).lineTo(X-r+R,top)
        .radiusArc((X-r,top-R),-R).close().extrude(t))
patch=shield(0,0,12.5).faces('<Z').edges().chamfer(.7)
patch=patch.cut(shield(1.8,1.6,14))
patch=patch.cut(rr(20,7.6,2.3,5,9,cz,-1))
# Chest. Its open bottom allows a removable battery cradle below the frame.
body=rr(98,100,20,44).faces('<Z').edges().chamfer(4,3.8)
body=body.cut(rr(94,96,18,46,z=2).faces('<Z').edges().chamfer(3.3,3))
body=body.cut(rr(38,35,6,7,0,26,-1))
# USB-C case cutout 10.6 x 4.8 versus connector opening 8.34 x 2.56.
# Body origin Y=3. Rotate print 180 about X, so rear is Y=+53.
def rearhole(x,z,w,h,r):
    return rr(w,h,r,9).rotate((0,0,0),(1,0,0),90).translate((x,-46,160-z))
body=body.cut(rearhole(10,133,10.6,4.8,2.25))
for i in [-2,-7,-12]:body=body.cut(rearhole(i,133,2.15,2.15,1.06))
# Sole and open shoe rim, duplicated on the left and right.
sole=rr(55,74,18,6.5).faces('>Z').edges().fillet(1.8)
for x in [-12,12]:sole=sole.cut(rr(3.6,19,1.75,9,x,-1,-1))
boot=rr(55,74,18,14).faces('>Z').edges().fillet(9)
boot=boot.cut(rr(37.8,44,7,20,0,5,-1))
def leaf(x,y,l,w,a):
    return WP('XY').ellipse(l,w).extrude(4).rotate((0,0,0),(0,0,1),a).translate((x,y,0))
plant=rr(6.6,16,2.3,4,0,9).union(rr(18,3.5,1.35,4,0,1.75))
plant=plant.union(leaf(-9,17,13,6.9,-41)).union(leaf(11,21,17,7.4,48))
parts={'01_Hood':hood,'02_EarFrame':rim,'03_Face':plate,'04_Patch':patch,'05_Chest':body,'06_Sole_x2':sole,'07_Shoe_x2':boot,'08_Sprout':plant}
poses=[(1,0,45,H,90,green),(2,0,-40,H,90,green),(3,0,-52.6,H,90,black),
       (4,0,-67.5,H,90,coal),(5,0,3,160,180,green)]
for s in (-1,1):
    poses.extend([(6,42.43*s,-6.26,0,0,lime),(7,42.43*s,-6.26,6.5,0,green)])
poses.append((8,0,-20,H+46,90,'#55a74e'))
def outputs():
    records={}
    for key,p in parts.items():
        shape=p.val()
        assert shape.isValid() and len(p.solids().vals())==1,key
        bb=shape.BoundingBox()
        assert abs(bb.zmin)<1e-4,key
        exporters.export(p,str(stl/(key+'.stl')),tolerance=.035,angularTolerance=.09)
        vs,fs=shape.tessellate(.035,.09)
        records[key]={'size':[round(q,3) for q in (bb.xlen,bb.ylen,bb.zlen)],'cc':round(shape.Volume()/1000,3),'v':[v.toTuple() for v in vs],'f':fs}
        print(key,records[key]['size'],records[key]['cc'])
    scene=cq.Assembly(name='GroeniePirate')
    placed=[]
    for j,(idx,x,y,z,a,col) in enumerate(poses):
        key=list(parts)[idx-1];p=parts[key]
        if idx==4:p=p.mirror('XY')
        if a:p=p.rotate((0,0,0),(1,0,0),a)
        p=p.translate((x,y,z))
        scene.add(p,name=key+'_'+str(j),color=cq.Color(*[int(col[i:i+2],16)/255 for i in [1,3,5]]))
        for k,q in enumerate(placed):
            overlap=p.intersect(q).val().Volume()
            assert overlap<.001,(k,key,overlap)
        placed.append(p)
    scene.export(str(OUT/'GroeniePirate.step'))
    if '--visual' in __import__('sys').argv:
        (OUT/'parts.json').write_text(json.dumps({'shapes':records,'poses':poses}))
if __name__=='__main__':outputs()
