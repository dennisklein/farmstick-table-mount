import numpy as np, sys, math, scipy.sparse as sp
sys.path.insert(0,'.'); sys.path.insert(0,'..')
import foldmount as fm
from fe2d import *
from plate_cases import plate_loads, bolt_forces
from loads import CASES
from matplotlib.path import Path
h=1.5; X0,X1,Z0,Z1=-165,42,-288,-112
g=Grid(X0,Z0,h,int((X1-X0)/h),int((Z1-Z0)/h))
cx,cz=g.cx,g.cz
P=np.array(fm.P); H=np.array(fm.H)
def dist(c): return np.hypot(cx-c[0],cz-c[1])
def ang(c): return np.degrees(np.arctan2(cz-c[1],cx-c[0]))
# ---- keep-outs
void=np.zeros(g.ne,bool)
void|= (cz< -238) & (cx< -9)                    # platform
void|= (cx> 41)                                 # stick / platform notch limit
void|= (cz> -118) & (cx< -42)                   # under plank
# lug sweep (cap open 0..33 deg) + margin
th=np.radians(np.arange(-1,34,1.0))
lug=np.array([(-12,-175),(1.0,-175),(2.0,-165),(-12,-165)])
for a in th:
    c,s=np.cos(a),np.sin(a); d=lug-H; rot=np.c_[d[:,0]*c+d[:,1]*s, -d[:,0]*s+d[:,1]*c]+H
    pth=Path(rot); inside=pth.contains_points(np.c_[cx,cz],radius=-3.0) | pth.contains_points(np.c_[cx,cz],radius=3.0)
    void|=inside
# fold sweep vs table / plank (rotation +theta about P)
for t in np.radians(np.arange(0,141,2)):
    c,s=np.cos(t),np.sin(t); dx,dz=cx-P[0],cz-P[1]; wx=P[0]+dx*c+dz*s; wz=P[1]-dx*s+dz*c
    void|= (wz> -48)                                     # tabletop underside (-40) - 8
    void|= (wx> -82)&(wx< -40)&(wz> -118)                 # plank + 8
# ---- non-design solid
solid=np.zeros(g.ne,bool)
dP,dH=dist(P),dist(H)
solid|=(dP>=11)&(dP<=21); solid|=(dH>=11)&(dH<=19)
aP=ang(P); R=fm.Q_R
solid|=(dP>=R-7)&(dP<=R+7)&(aP>=-145)&(aP<=5)         # plunger track
for c in fm.XB_HOLES+fm.PL_HOLES: solid|=(dist(c)>=3.25)&(dist(c)<=9)
solid|=(dist(fm.SPR_S)<=7)&(dist(fm.SPR_S)>=2)
solid|=(dist(fm.L)>=3.25)&(dist(fm.L)<=8)
holes=(dP<11)|(dH<11)
for c in fm.XB_HOLES+fm.PL_HOLES+[fm.L,fm.SPR_S]: holes|=dist(c)<3.25
void|=holes; solid&=~void
design=~void&~solid
print("elements",g.ne,"design",design.sum(),"solid",solid.sum())
# ---- pins: 0 P pivot, 1 K plunger (deployed hole, tangential), 2,3 platform bolts
Kc=np.array(fm.K); t=(Kc-P)/np.linalg.norm(Kc-P); tdir=(-t[1],t[0])
pins=[dict(c=tuple(P),r=(10.5,12.5),fix='xz'),dict(c=tuple(Kc),r=(2.6,4.4),fix='t',tdir=tdir)]
pins+=[dict(c=tuple(b),r=(2.6,4.4),fix=None) for b in fm.PL_HOLES]
# plunger hole void + its ring solid
solid|=(dist(Kc)>=3.25)&(dist(Kc)<=9); void|=dist(Kc)<3.25; design&=~(dist(Kc)<=9)
LCS=[['LC1 weight only','LC2 push forward 40 N'],['LC1 weight only','LC3 pull back 40 N'],['LC1 weight only','LC5 hand resting 60 N down'],['LC1 weight only','LC4 side 40 N']]
loadsets=[]
for names in LCS:
    fx,fz,my=plate_loads(names,+1); bf=bolt_forces(fx,fz,my); loadsets.append([(2,*bf[0]),(3,*bf[1])])
E0,Emin,pen=2300.0,1e-3*2300,3.0; T=12.0
def run(vf=0.36,iters=80,rmin=4.0):
    x=np.where(solid,1.0,np.where(void,0.0,vf))
    # filter
    from scipy.spatial import cKDTree
    pts=np.c_[cx,cz]; tree=cKDTree(pts); pairs=tree.sparse_distance_matrix(tree,rmin*h,output_type='coo_matrix')
    Hf=sp.coo_matrix((rmin*h-pairs.data,(pairs.row,pairs.col)),shape=(g.ne,g.ne)).tocsr(); Hf=Hf+sp.eye(g.ne)*rmin*h; Hs=np.array(Hf.sum(1)).ravel()
    for it in range(iters):
        Eel=Emin+x**pen*(E0-Emin); dc=np.zeros(g.ne); c=0
        for L in loadsets:
            U=solve(g,Eel,T,pins,L); ue=U[g.edof]; ce=np.einsum('ij,jk,ik->i',ue,g.KE,ue)*T
            c+=((Emin+x**pen*(E0-Emin))*ce).sum(); dc+=-pen*x**(pen-1)*(E0-Emin)*ce
        dc=np.asarray(Hf@(x*dc))/Hs/np.maximum(1e-3,x)
        l1,l2=1e-9,1e9; move=0.2
        while (l2-l1)/(l1+l2)>1e-4:
            lm=0.5*(l1+l2); xn=np.clip(x*np.sqrt(np.maximum(-dc,0)/lm),np.maximum(0,x-move),np.minimum(1,x+move))
            xn[solid]=1; xn[void]=0
            if xn[design].sum()>vf*design.sum(): l1=lm
            else: l2=lm
        ch=np.abs(xn-x).max(); x=xn
        if it%10==0: print(it,"compliance %.1f"%c,"change %.3f"%ch)
    return x
if __name__=='__main__':
    x=run()
    np.save('topo_x.npy',x)
    import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
    img=x.reshape(g.nx,g.nz).T
    fig,ax=plt.subplots(figsize=(8,7)); ax.imshow(img,origin='lower',extent=[X0,X1,Z0,Z1],cmap='Greys',vmin=0,vmax=1)
    vimg=np.ma.masked_where(~void.reshape(g.nx,g.nz).T,np.ones_like(img)); ax.imshow(vimg,origin='lower',extent=[X0,X1,Z0,Z1],cmap='Reds',alpha=.25,vmin=0,vmax=2)
    for c,l in [(fm.P,'P pivot'),(fm.H,'H cap hinge'),(fm.K,'K plunger')]+[(b,'bolt') for b in fm.PL_HOLES]: ax.plot(*c,'o',color='#1240e0'); ax.annotate(l,c,xytext=(4,4),textcoords='offset points',fontsize=8,color='#1240e0')
    ax.set_title('Topology optimisation of the side plate (red = keep-out)'); ax.set_aspect('equal'); plt.savefig('topo.png',dpi=90,bbox_inches='tight')
