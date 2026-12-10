"""Post-process optimised outlines: lug end-stop pads on the plate, cap-leg clearance on the hanger.
Reads the raw outlines from extract.py / hanger_opt.py, writes plate_post.json and hanger_post.json for smooth.py."""
import json, sys, math, numpy as np
sys.path.insert(0,'..'); sys.path.insert(0,'.')
import foldmount as fm
import shapely.geometry as sg, shapely.ops as so, shapely.affinity as sa
def rot(geom, deg, c):            # rotation +deg about Y (x' = x cos + z sin, z' = -x sin + z cos) => clockwise in x-z
    return sa.rotate(geom, -deg, origin=c, use_radians=False)
H=fm.H; P=fm.P
lug=sg.Polygon([(-12,-175),(0.8,-175),(1.6,-165),(-12,-165)])
pl=json.load(open('plate_profile.json')); plate=sg.Polygon(pl['exterior'],pl['holes'])
free=so.unary_union([rot(lug,a,H) for a in np.arange(-2.5,30.01,0.5)]).buffer(0.35)   # closed stop 2.5 deg past nominal: the cap always lands on the table with spring preload
def pad(a0,a1):
    sw=so.unary_union([rot(lug,a,H) for a in np.arange(a0,a1,0.5)])
    p1,p2=so.nearest_points(sw,plate)
    bridge=sg.MultiPoint([*sw.exterior.coords, *p2.buffer(5).exterior.coords]).convex_hull
    return sw.union(bridge).difference(free)
closed=pad(-16,-2.8); opened=pad(30.3,45)
plate2=plate.union(closed).union(opened).buffer(1.0).buffer(-1.0).difference(free)
if plate2.geom_type!='Polygon': plate2=max(plate2.geoms,key=lambda g:g.area)
json.dump({'exterior':list(plate2.exterior.coords),'holes':[list(i.coords) for i in plate2.interiors]},open('plate_post.json','w'))   # read by smooth.py
print('plate area %.1f -> %.1f cm2'%(plate.area/100,plate2.area/100))
# hanger: remove cap-leg sweep (cap 0..30 deg, fold 60..140) + 3 mm, keep a solid top band for the bridge bolts
hg=json.load(open('hanger_profile.json')); hanger=sg.Polygon(hg['exterior'],hg['holes'])
cap=sg.Polygon([(fm.UP_X[0],-176),(fm.UP_X[1],-176),(fm.UP_X[1],fm.CAP_TOP),(-45,fm.CAP_TOP),(-45,0),(fm.UP_X[0],0)]).union(sg.Point(H).buffer(15)).union(sg.Polygon([(5,-177),(5,-154),(-13.5,-163),(-13.5,-177)]))
sweep=so.unary_union([rot(rot(cap,ph,H),th,P) for th in range(60,141,2) for ph in (0,10,20,30)]).buffer(3)
top=sg.box(-170,fm.BRIDGE_BOLTS[0][1]-14,fm.PLANK_BACK-0.3,fm.HANGER_TOP)
hanger2=hanger.union(top).difference(sweep).intersection(sg.box(-171,-300,fm.PLANK_BACK-0.3,fm.HANGER_TOP))
if hanger2.geom_type!='Polygon': hanger2=max(hanger2.geoms,key=lambda g:g.area)
json.dump({'exterior':list(hanger2.exterior.coords),'holes':[list(i.coords) for i in hanger2.interiors]},open('hanger_post.json','w'))   # read by smooth.py
print('hanger area %.1f -> %.1f cm2'%(hanger.area/100,hanger2.area/100))
print('K inside hanger margin %.1f'%(hanger2.exterior.distance(sg.Point(fm.K))))
import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
fig,ax=plt.subplots(1,2,figsize=(11,5))
for a,shp,t in ((ax[0],plate2,'plate + stop pads'),(ax[1],hanger2,'hanger')):
    a.fill(*shp.exterior.xy,color='#1D9E75')
    for i in shp.interiors: a.fill(*i.xy,color='white')
    a.set_aspect('equal'); a.set_title(t)
for a in (0,30): ax[0].fill(*rot(lug,a,H).exterior.xy,color='#D85A30',alpha=.7)
ax[1].fill(*sweep.intersection(sg.box(-180,-200,-60,-30)).buffer(0).exterior.xy if sweep.intersection(sg.box(-180,-200,-60,-30)).geom_type=='Polygon' else ([],[]),color='#D85A30',alpha=.2)
plt.savefig('post.png',dpi=80)
