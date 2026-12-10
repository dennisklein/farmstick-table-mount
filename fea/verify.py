import numpy as np, sys, json
sys.path.insert(0,'.'); sys.path.insert(0,'..')
import foldmount as fm, cadquery as cq, trimesh, shapely.geometry as sg, shapely.ops as so
from fe2d import *
from plate_cases import plate_loads, bolt_forces
from loads import CASES, GRIP_HAND
from scipy.ndimage import distance_transform_edt
from matplotlib.path import Path
h=1.0; X0,X1,Z0,Z1=-150,45,-290,-110
g=Grid(X0,Z0,h,int((X1-X0)/h),int((Z1-Z0)/h))
def section_mask(solid):
    fn='/tmp/_p.stl'; cq.exporters.export(solid,fn,tolerance=0.05,angularTolerance=0.1); m=trimesh.load(fn)
    sec=m.section(plane_origin=[0,fm.Y_IN+3.0,0],plane_normal=[0,1,0])   # below the bearing pocket depth
    polys=[sg.Polygon(np.c_[e[:,0],e[:,2]]) for e in sec.discrete]
    shape=polys[0]
    for p in polys[1:]: shape=shape.symmetric_difference(p)
    inside=np.zeros(g.ne,bool); pts=np.c_[g.cx,g.cz]
    geoms=[shape] if shape.geom_type=='Polygon' else list(shape.geoms)
    for gm in geoms:
        a=Path(np.array(gm.exterior.coords)).contains_points(pts)
        for i in gm.interiors: a&=~Path(np.array(i.coords)).contains_points(pts)
        inside|=a
    return inside, shape.area
def emod(mask):
    d=distance_transform_edt(mask.reshape(g.nx,g.nz))*h
    E=np.where(d.ravel()<=2.2,2200.0,700.0)     # 5 perimeters solid; core = skins + 40% gyroid
    return np.where(mask,E,1e-3)
P=np.array(fm.P); Kc=np.array(fm.K); t=(Kc-P)/np.linalg.norm(Kc-P); tdir=(-t[1],t[0])
pins=[dict(c=tuple(P),r=(10.5,12.5),fix='xz'),dict(c=tuple(Kc),r=(fm.BUSH_OD/2+0.3,fm.BUSH_OD/2+1.8),fix='t',tdir=tdir)]+[dict(c=tuple(b),r=(2.6,4.2),fix=None) for b in fm.PL_HOLES]
RUNS=[('LC1 weight only',['LC1 weight only'],+1),('LC2 push forward 40 N',['LC1 weight only','LC2 push forward 40 N'],+1),
      ('LC3 pull back 40 N',['LC1 weight only','LC3 pull back 40 N'],+1),('LC4 side 40 N',['LC1 weight only','LC4 side 40 N'],+1),
      ('LC5 hand resting 60 N down',['LC1 weight only','LC5 hand resting 60 N down'],+1),('LC6 misuse 300 N on front edge',['LC1 weight only','LC6 misuse 300 N on front edge'],+1)]
def grip_disp(U):
    nd=2*g.nn; b0=U[nd+4:nd+6]; b1=U[nd+6:nd+8]; c0=np.array(fm.PL_HOLES[0]); c1=np.array(fm.PL_HOLES[1])
    d=c1-c0; L=np.linalg.norm(d); n=np.array([-d[1],d[0]])/L
    om=np.dot(b1-b0,n)/L   # small rotation (ccw in x-z)
    Bc=(c0+c1)/2; ub=(b0+b1)/2; r=np.array([GRIP_HAND[0],GRIP_HAND[2]])-Bc
    return ub+om*np.array([-r[1],r[0]])
def analyse(label,solid):
    mask,area=section_mask(solid); E=emod(mask)
    out=[]
    for name,names,sd in RUNS:
        fx,fz,my=plate_loads(names,sd); bf=bolt_forces(fx,fz,my)
        U,reac=solve(g,E,fm.PL_T,pins,[(2+i,*f) for i,f in enumerate(bf)],return_info=True)
        vm=stresses(g,E,U); vm=vm[mask]; gd=grip_disp(U)
        out.append(dict(case=name,grip_mm=float(np.hypot(*gd)),vm_max=float(np.percentile(vm,99.8)),plunger_N=float(np.linalg.norm(reac[1])),pivot_N=float(np.linalg.norm(reac[0]))))
        if name.startswith('LC5'): np.save(f'vm_{label}.npy',np.where(mask,stresses(g,E,U),np.nan))
    return dict(label=label,vol_cm3=mesh_volume(solid)/1000,area_cm2=area/100,res=out)
def mesh_volume(solid):
    """OCC Volume() is unreliable on the spline-lofted solids: measure the exported mesh."""
    import cadquery as cq, trimesh, tempfile, os
    fn=os.path.join(tempfile.mkdtemp(),'v.stl'); cq.exporters.export(solid,fn,tolerance=0.05,angularTolerance=0.1)
    return trimesh.load(fn).volume
if __name__=='__main__':
    R=[analyse('v2',fm.side_plate(+1,optimised=False)),analyse('opt',fm.side_plate(+1,optimised=True))]
    json.dump(R,open('verify.json','w'),indent=1)
    for r in R:
        print(r['label'],'volume %.1f cm3'%r['vol_cm3'])
        for o in r['res']: print('   %-32s grip %.2f mm  vm99.8 %.1f MPa  plunger %.0f N  pivot %.0f N'%(o['case'],o['grip_mm'],o['vm_max'],o['plunger_N'],o['pivot_N']))
    import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
    fig,axs=plt.subplots(1,2,figsize=(13,5.5))
    for ax,l in zip(axs,['v2','opt']):
        v=np.load(f'vm_{l}.npy').reshape(g.nx,g.nz).T
        im=ax.imshow(v,origin='lower',extent=[X0,X1,Z0,Z1],cmap='turbo',vmin=0,vmax=4); ax.set_aspect('equal'); ax.set_title({'v2':'v2 plate','opt':'optimised truss plate'}[l]+' - von Mises, LC5 (MPa)')
    fig.colorbar(im,ax=axs,shrink=.8); plt.savefig('vm_compare.png',dpi=85,bbox_inches='tight')
