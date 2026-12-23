import cadquery as cq
from cadquery import Workplane as WP
import numpy as np,json
from scipy.spatial.transform import Rotation as R
meta=json.load(open("positions.json"))
items={}
def block(label,c,d,r=np.eye(3)):
    v=WP("XY").box(*d)
    aa=R.from_matrix(r).as_rotvec(); t=np.linalg.norm(aa)
    if t>1e-8:v=v.rotate((0,0,0),tuple(aa/t),float(np.rad2deg(t)))
    items[label]=v.translate(tuple(c)).val()
for n,(p,r) in meta.items():
    if not n.startswith('xl330'):continue
    block(n,np.array(p)-[0,0,2.82]+np.array(r)@[0,0,-7],(26,20,34),r)
block('NP_F550',(0,33,115.2),(70.6,26,38.4))
block('Power',(0,34,140),(61,30,1.6))
block('Compute',(0,4,266),(68,42,1.6))
block('Cooling',(0,3,273.5),(29,29,12.9))
block('RGB',(-17.5,-39,246),(24,1.6,24))
block('ToF',(6.5,-63.9,246),(14,1,10))
print('Checked volumes',len(items)); assert len(items)==21
shapes=cq.importers.importStep('GroeniePirate.step').solids().vals()
view=cq.Assembly(name="LayoutStudy")
for i,v in enumerate(shapes):
    nm='Shell_%02d'%(i+1)
    view.add(v,name=nm,color=cq.Color(.27,.46,.34))
for i,(n,v) in enumerate(items.items()):
    view.add(v,name=n,color=cq.Color(.21,.23,.27) if n.startswith('xl') else cq.Color(.83,.57,.14))
    for k,j in list(items.items())[:i]+[('shell'+str(t+1),s) for t,s in enumerate(shapes)]:
        a=v.BoundingBox();b=j.BoundingBox()
        if any(getattr(a,L+'max')<=getattr(b,L+'min') or getattr(b,L+'max')<=getattr(a,L+'min') for L in 'xyz'):continue
        common=v.intersect(j).Volume()
        if common>1e-3:print('overlap',n,k,round(common,2))
print('BRep test done')
view.export("LayoutStudy.step")
