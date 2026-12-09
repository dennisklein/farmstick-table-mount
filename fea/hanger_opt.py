import numpy as np, sys, json, math
sys.path.insert(0,'.'); sys.path.insert(0,'..')
import foldmount as fm, scipy.sparse as sp
from fe2d import *
import verify as V
from plate_cases import plate_loads, bolt_forces
from matplotlib.path import Path
# reactions from the optimised plate (force the plate exerts on the hanger = reaction on plate support)
mask,_=V.section_mask(fm.side_plate(+1,True)); E=V.emod(mask)
RE={}
for name,names,sd in V.RUNS:
    fx,fz,my=plate_loads(names,sd); bf=bolt_forces(fx,fz,my)
    U,reac=solve(V.g,E,fm.PL_T,V.pins,[(2,*bf[0]),(3,*bf[1])],return_info=True)
    RE[name]=(-reac[0],-reac[1])     # load on hanger at P and K  (reaction sign flipped)
    print(name,'P',np.round(-reac[0],1),'K',np.round(-reac[1],1))
json.dump({k:[v[0].tolist(),v[1].tolist()] for k,v in RE.items()},open('hanger_loads.json','w'))
P=np.array(fm.P); K=np.array(fm.K)
h=1.5; X0,X1,Z0,Z1=-172,-73,-196,-40
g=Grid(X0,Z0,h,int(round((X1-X0)/h)),int(round((Z1-Z0)/h)))
cx,cz=g.cx,g.cz
# domain = current hanger outline (hull)
pts=[(-170,fm.UNDER),(fm.PLANK_BACK-0.3,fm.UNDER),(fm.PLANK_BACK-0.3,fm.PLANK_BOTTOM+2)]+fm.circ_pts(P,20)+fm.circ_pts(K,18)
hull=fm.hull2d([(round(a,3),round(b,3)) for a,b in pts]); inside=Path(np.array(hull)).contains_points(np.c_[cx,cz])
void=~inside; solid=np.zeros(g.ne,bool)
d=lambda c: np.hypot(cx-c[0],cz-c[1])
solid|=(d(P)>=3.5)&(d(P)<=13); solid|=(d(K)>=3.5)&(d(K)<=17)
solid|=(cz>fm.UNDER-15)                      # top flange band (screws)
solid|=(cx>fm.PLANK_BACK-6)&(cz>fm.PLANK_BOTTOM+2)  # plank bearing face
void|=(d(P)<3.3)|(d(K)<3.3); solid&=~void; design=~void&~solid
# supports: top edge nodes fixed (screws + table contact), plank face nodes fixed in X
topn=np.where(g.nzp>=fm.UNDER-0.01)[0]; plk=np.where((g.nxp>=fm.PLANK_BACK-0.31-h)&(g.nzp>fm.PLANK_BOTTOM+2))[0]
def solveH(Eel,loads):
    nd=2*g.nn; pins=[dict(c=tuple(P),r=(3.0,4.6),fix=None),dict(c=tuple(K),r=(3.0,4.6),fix=None)]
    # reuse solve with fixed node dofs via large springs
    from fe2d import solve as S
    import scipy.sparse.linalg as spl
    sK=(g.KE.ravel()[None,:]*(Eel*fm.KN_T)[:,None]).ravel()
    N=nd+4; I=[g.iK];J=[g.jK];Vv=[sK]
    for pi,p in enumerate(pins):
        rn=np.where((np.hypot(g.nxp-p['c'][0],g.nzp-p['c'][1])>=p['r'][0])&(np.hypot(g.nxp-p['c'][0],g.nzp-p['c'][1])<=p['r'][1]))[0]
        for n in rn:
            v=np.array([g.nxp[n]-p['c'][0],g.nzp[n]-p['c'][1]]); e=v/np.linalg.norm(v); ke=2e6/len(rn)*np.outer(e,e)
            dofs=[2*n,2*n+1,nd+2*pi,nd+2*pi+1]; I.append(np.repeat(dofs,4));J.append(np.tile(dofs,4));Vv.append(np.block([[ke,-ke],[-ke,ke]]).ravel())
    Kmat=sp.coo_matrix((np.concatenate(Vv),(np.concatenate(I).astype(int),np.concatenate(J).astype(int))),shape=(N,N)).tocsc()+sp.diags(np.r_[np.full(nd,1e-6),np.zeros(4)])
    F=np.zeros(N)
    for pi,(fx,fz) in enumerate(loads): F[nd+2*pi]+=fx; F[nd+2*pi+1]+=fz
    fixed=np.r_[2*topn,2*topn+1,2*plk]; free=np.setdiff1d(np.arange(N),fixed)
    U=np.zeros(N); U[free]=spl.spsolve(Kmat[free][:,free],F[free]); return U
LS=[RE[k] for k in ['LC2 push forward 40 N','LC3 pull back 40 N','LC4 side 40 N','LC5 hand resting 60 N down']]
E0,Emin,pen=2300.,2.3e-3,3
from scipy.spatial import cKDTree
rmin=4.0; tree=cKDTree(np.c_[cx,cz]); pr=tree.sparse_distance_matrix(tree,rmin*h,output_type='coo_matrix')
Hf=(sp.coo_matrix((rmin*h-pr.data,(pr.row,pr.col)),shape=(g.ne,g.ne))+sp.eye(g.ne)*rmin*h).tocsr(); Hs=np.array(Hf.sum(1)).ravel()
vf=0.42; x=np.where(solid,1.,np.where(void,0.,vf))
for it in range(70):
    Ee=Emin+x**pen*(E0-Emin); dc=np.zeros(g.ne)
    for L in LS:
        U=solveH(Ee,L); ue=U[g.edof]; ce=np.einsum('ij,jk,ik->i',ue,g.KE,ue); dc+=-pen*x**(pen-1)*(E0-Emin)*ce
    dc=np.asarray(Hf@(x*dc))/Hs/np.maximum(1e-3,x); l1,l2=1e-12,1e12
    while (l2-l1)/(l1+l2)>1e-4:
        lm=.5*(l1+l2); xn=np.clip(x*np.sqrt(np.maximum(-dc,0)/lm),np.maximum(0,x-.2),np.minimum(1,x+.2)); xn[solid]=1; xn[void]=0
        if xn[design].sum()>vf*design.sum(): l1=lm
        else: l2=lm
    x=xn
np.save('hanger_x.npy',x)
# extract outline
from scipy.ndimage import gaussian_filter, zoom
from skimage import measure
import shapely.geometry as sg
Z=4; img=x.reshape(g.nx,g.nz); img=np.maximum(img,solid.reshape(g.nx,g.nz)); img[void.reshape(g.nx,g.nz)]=0
fine=gaussian_filter(zoom(img,Z,order=1),1.6*Z/2); m=fine>0.5
cs=measure.find_contours(np.pad(m.astype(float),1),0.5); hh=h/Z
polys=sorted([sg.Polygon([(X0+(p[0]-1+.5)*hh,Z0+(p[1]-1+.5)*hh) for p in c]).buffer(0) for c in cs if len(c)>4],key=lambda p:-p.area)
outer=polys[0]
for p in polys[1:]:
    if outer.contains(p.representative_point()): outer=outer.difference(p)
shp=outer.buffer(-1.5).buffer(3.5).buffer(-2).simplify(0.12)
if shp.geom_type!='Polygon': shp=max(shp.geoms,key=lambda p:p.area)
json.dump({'exterior':list(shp.exterior.coords),'holes':[list(i.coords) for i in shp.interiors]},open('hanger_profile.json','w'))
print('hanger area cm2 %.1f (hull %.1f)'%(shp.area/100, inside.sum()*h*h/100))
import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
fig,ax=plt.subplots(figsize=(5,6)); ax.fill(*shp.exterior.xy,color='#0F6E56')
for i in shp.interiors: ax.fill(*i.xy,color='white')
ax.set_aspect('equal'); plt.savefig('hanger_profile.png',dpi=80)
