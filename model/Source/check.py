from pathlib import Path
import numpy as np, struct
from collections import Counter
import cadquery as cq
solids=cq.importers.importStep('GroeniePirate.step').solids().vals()
print('STEP',len(solids),all(s.isValid() for s in solids));assert len(solids)==10
for path in sorted(Path('STL').glob('*.stl')):
    raw=path.read_bytes()
    n=struct.unpack_from('<I',raw,80)[0]
    assert len(raw)==84+50*n
    v=np.ndarray((n,3,3),'<f4',buffer=raw,offset=96,strides=(50,12,4)).astype('f8')
    unique,ids=np.unique(v.reshape(-1,3),axis=0,return_inverse=True)
    ids=ids.reshape(-1,3)
    edges=Counter((i,j) for f in ids for i,j in zip(f,np.roll(f,-1)))
    bad=sum(1 for (i,j),val in edges.items() if val!=1 or edges[(j,i)]!=1)
    nn=np.cross(v[:,1]-v[:,0],v[:,2]-v[:,0])
    area=np.linalg.norm(nn,axis=1)/2
    normal=nn/np.maximum(2*area[:,None],1e-14)
    vol=np.sum(nn*v[:,0])/6
    above=(v[:,:,2].max(axis=1)>.0001)
    over=(normal[:,2]<-.709)&above
    print(path, 'bad',bad,'zero',sum(area<1e-9),'signed cc',vol/1000,'unsupported >45.15deg mm2',sum(area[over]), 'example',v[over][:1])
    assert not bad and vol>0 and area.min()>1e-9

