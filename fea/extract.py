import numpy as np, sys, json
sys.path.insert(0,'.'); sys.path.insert(0,'..')
from topopt import g, solid, void, X0, Z0, h
from scipy.ndimage import gaussian_filter, binary_opening, binary_closing, label
from skimage import measure
import shapely.geometry as sg, shapely.ops as so
x=np.load('topo_x.npy')
img=x.reshape(g.nx,g.nz)
from scipy.ndimage import zoom
Z=4
img=np.maximum(img,solid.reshape(g.nx,g.nz)); img[void.reshape(g.nx,g.nz)]=0
fine=gaussian_filter(zoom(img,Z,order=1),1.6*Z/2)
vfine=zoom(void.reshape(g.nx,g.nz).astype(float),Z,order=0)>0.5
m=(fine>0.5)&~vfine
h=h/Z
lab,n=label(m); sizes=np.bincount(lab.ravel()); keep=np.argmax(sizes[1:])+1; m=lab==keep
pad=np.pad(m.astype(float),1)
cs=measure.find_contours(pad,0.5)
polys=[]
for c in cs:
    pts=[(X0+(p[0]-1+0.5)*h, Z0+(p[1]-1+0.5)*h) for p in c]
    if len(pts)>4: polys.append(sg.Polygon(pts).buffer(0))
polys.sort(key=lambda p:-p.area)
outer=polys[0]
for p in polys[1:]:
    if outer.contains(p.representative_point()): outer=outer.difference(p)
shape=outer.buffer(-1.5).buffer(3.5).buffer(-2.0).simplify(0.12)
if shape.geom_type!='Polygon': shape=max(shape.geoms,key=lambda p:p.area)
json.dump({'exterior':list(shape.exterior.coords),'holes':[list(i.coords) for i in shape.interiors]},open('plate_profile.json','w'))
print('area cm2',shape.area/100,'holes',len(shape.interiors))
import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
fig,ax=plt.subplots(figsize=(7,6)); ax.fill(*shape.exterior.xy,color='#1D9E75')
for i in shape.interiors: ax.fill(*i.xy,color='white')
ax.set_aspect('equal'); plt.savefig('profile.png',dpi=80)
