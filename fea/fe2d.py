"""Small plane-stress FE on a structured grid (Q4) with pin 'spokes' for bolts/bearings."""
import numpy as np, scipy.sparse as sp, scipy.sparse.linalg as spl
NU=0.35
def ke_q4(nu=NU):
    k=np.array([1/2-nu/6,1/8+nu/8,-1/4-nu/12,-1/8+3*nu/8,-1/4+nu/12,-1/8-nu/8,nu/6,1/8-3*nu/8])
    KE=1/(1-nu**2)*np.array([[k[0],k[1],k[2],k[3],k[4],k[5],k[6],k[7]],[k[1],k[0],k[7],k[6],k[5],k[4],k[3],k[2]],
    [k[2],k[7],k[0],k[5],k[6],k[3],k[4],k[1]],[k[3],k[6],k[5],k[0],k[7],k[2],k[1],k[4]],[k[4],k[5],k[6],k[7],k[0],k[1],k[2],k[3]],
    [k[5],k[4],k[3],k[2],k[1],k[0],k[7],k[6]],[k[6],k[3],k[4],k[1],k[2],k[7],k[0],k[5]],[k[7],k[2],k[1],k[4],k[3],k[6],k[5],k[0]]])
    return KE
class Grid:
    def __init__(s,x0,z0,h,nx,nz):
        s.x0,s.z0,s.h,s.nx,s.nz=x0,z0,h,nx,nz
        s.nn=(nx+1)*(nz+1); s.ne=nx*nz
        ex,ez=np.meshgrid(np.arange(nx),np.arange(nz),indexing='ij'); s.ex,s.ez=ex.ravel(),ez.ravel()
        n1=s.nid(s.ex,s.ez); n2=s.nid(s.ex+1,s.ez); n3=s.nid(s.ex+1,s.ez+1); n4=s.nid(s.ex,s.ez+1)
        nodes=np.c_[n1,n2,n3,n4]; s.edof=np.c_[2*nodes[:,0],2*nodes[:,0]+1,2*nodes[:,1],2*nodes[:,1]+1,2*nodes[:,2],2*nodes[:,2]+1,2*nodes[:,3],2*nodes[:,3]+1]
        s.cx=x0+(s.ex+.5)*h; s.cz=z0+(s.ez+.5)*h
        nxg,nzg=np.meshgrid(np.arange(nx+1),np.arange(nz+1),indexing='ij'); s.nxp=x0+nxg.ravel()*h; s.nzp=z0+nzg.ravel()*h
        s.KE=ke_q4(); s.iK=np.kron(s.edof,np.ones((8,1))).ravel(); s.jK=np.kron(s.edof,np.ones((1,8))).ravel()
    def nid(s,i,k): return i*(s.nz+1)+k
def solve(g,Eel,t,pins,loads,return_info=False):
    """Eel: per-element modulus (MPa). t: thickness mm. pins: list of dicts {c:(x,z), r:(r0,r1), fix:'xz'|'t'|None, tdir:(..)}
       loads: list of (pin_index, Fx, Fz). Spokes connect ring nodes to an extra center node."""
    nd=2*g.nn; extra=len(pins); N=nd+2*extra
    sK=(g.KE.ravel()[None,:]*(Eel*t)[:,None]).ravel()
    I=[g.iK]; J=[g.jK]; V=[sK]
    kb=2e6
    ring_nodes=[]
    for pi,p in enumerate(pins):
        cx,cz=p['c']; d=np.hypot(g.nxp-cx,g.nzp-cz); rn=np.where((d>=p['r'][0])&(d<=p['r'][1]))[0]
        # keep only nodes attached to solid elements
        ring_nodes.append(rn)
        cdof=nd+2*pi
        for n in rn:
            v=np.array([g.nxp[n]-cx,g.nzp[n]-cz]); L=np.linalg.norm(v); e=v/L
            kl=kb/ max(len(rn),1); ke=kl*np.outer(e,e)
            dofs=[2*n,2*n+1,cdof,cdof+1]; K4=np.block([[ke,-ke],[-ke,ke]])
            I.append(np.repeat(dofs,4)); J.append(np.tile(dofs,4)); V.append(K4.ravel())
    K=sp.coo_matrix((np.concatenate(V),(np.concatenate(I).astype(int),np.concatenate(J).astype(int))),shape=(N,N)).tocsc()
    F=np.zeros(N)
    for pi,fx,fz in loads: F[nd+2*pi]+=fx; F[nd+2*pi+1]+=fz
    fixed=[]
    # weak springs on void nodes to avoid singularity
    K=K+sp.diags(np.r_[np.full(nd,1e-6),np.zeros(2*extra)])
    pen=[]
    for pi,p in enumerate(pins):
        c=nd+2*pi
        if p['fix']=='xz': fixed+=[c,c+1]
        elif p['fix']=='t':
            tdir=np.array(p['tdir']); pen.append((c,tdir))
    for c,tdir in pen:
        K=K+sp.coo_matrix((1e9*np.outer(tdir,tdir).ravel(),([c,c,c+1,c+1],[c,c+1,c,c+1])),shape=(N,N)).tocsc()
    free=np.setdiff1d(np.arange(N),fixed)
    U=np.zeros(N); U[free]=spl.spsolve(K[free][:,free],F[free])
    if not return_info: return U
    R=K@U-F
    reac={pi:R[nd+2*pi:nd+2*pi+2] for pi in range(extra)}
    for c,tdir in pen:
        pi=(c-nd)//2; reac[pi]=-(1e9*np.outer(tdir,tdir))@U[c:c+2]
    return U,reac
def stresses(g,Eel,U):
    """von Mises at element centers (MPa)."""
    B=np.array([[-.5,0,.5,0,.5,0,-.5,0],[0,-.5,0,-.5,0,.5,0,.5],[-.5,-.5,-.5,.5,.5,.5,.5,-.5]])/g.h
    D=np.array([[1,NU,0],[NU,1,0],[0,0,(1-NU)/2]])/(1-NU**2)
    ue=U[g.edof]; eps=ue@B.T; sig=(eps@D.T)*Eel[:,None]
    sx,sz,txz=sig.T; return np.sqrt(sx**2-sx*sz+sz**2+3*txz**2)
