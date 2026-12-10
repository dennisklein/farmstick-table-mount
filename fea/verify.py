"""2D plane-stress check of the side plate (1 mm grid): all load cases, three ways to hold the plate.

  pins    pivot P + plunger pin at K            (path A: the first design assumption)
  cap     pivot P + the cap hook at the hinge H (path B: friction under the cap pad, see cap_path.py)
  both    P + K + H with the bushing and the cap as springs (how the two paths share the load)
  folded  pivot P + plunger pin in the folded hole Q

Stress is reported two ways: the 99.8th percentile (a robust member stress: it drops the about
25 elements at notches) and the element maximum with its place and sign (the true hot spot, but
it depends on the mesh). hot_spots() repeats the governing cases on a 0.5 mm mesh.
Writes verify.json and the stress pictures."""
import numpy as np, sys, json, os, tempfile
sys.path.insert(0,'.'); sys.path.insert(0,'..')
import foldmount as fm, cadquery as cq, trimesh, shapely.geometry as sg
from fe2d import *
from plate_cases import plate_loads, bolt_forces
from loads import CASES, CHECKS, FOLDED, GRIP_HAND, with_weight
import materials as mat, cap_path as cap
from scipy.ndimage import distance_transform_edt
from matplotlib.path import Path
X0,X1,Z0,Z1=-150,45,-290,-110
def grid(h=1.0): return Grid(X0,Z0,h,int((X1-X0)/h),int((Z1-Z0)/h))
g=grid()
def section(solid):
    """Outline of the plate (shapely), cut below the bearing pocket depth."""
    fn=os.path.join(tempfile.mkdtemp(),'p.stl'); cq.exporters.export(solid,fn,tolerance=0.05,angularTolerance=0.1); m=trimesh.load(fn)
    sec=m.section(plane_origin=[0,fm.Y_IN+3.0,0],plane_normal=[0,1,0])
    polys=[sg.Polygon(np.c_[e[:,0],e[:,2]]) for e in sec.discrete]
    shape=polys[0]
    for p in polys[1:]: shape=shape.symmetric_difference(p)
    return shape,m.volume
def shape_mask(shape,g=g):
    inside=np.zeros(g.ne,bool); pts=np.c_[g.cx,g.cz]
    geoms=[shape] if shape.geom_type=='Polygon' else list(shape.geoms)
    for gm in geoms:
        a=Path(np.array(gm.exterior.coords)).contains_points(pts)
        for i in gm.interiors: a&=~Path(np.array(i.coords)).contains_points(pts)
        inside|=a
    return inside
def section_mask(solid):
    shape,_=section(solid); return shape_mask(shape),shape.area
def emod(mask,g=g):
    d=distance_transform_edt(mask.reshape(g.nx,g.nz))*g.h
    E=np.where(d.ravel()<=mat.WALL_T,mat.E_WALL,mat.core_modulus(fm.PL_T))     # 5 perimeters solid; core = skins + 40% gyroid
    return np.where(mask,E,1e-3)
P=np.array(fm.P); Kc=np.array(fm.K); Hc=np.array(fm.H); Qc=np.array(fm.Q)
t=(Kc-P)/np.linalg.norm(Kc-P); tdir=(-t[1],t[0])
_,_,CAP_E=cap.link()                       # direction of the cap link at H (to the contact point on the table edge)
_piv=dict(c=tuple(P),r=(10.5,12.5),fix='xz')
_plu=dict(c=tuple(Kc),r=(fm.BUSH_OD/2+0.3,fm.BUSH_OD/2+1.8),fix='t',tdir=tdir)
_hin=dict(c=tuple(Hc),r=(10.5,12.5),fix='t',tdir=tuple(CAP_E))
_fol=dict(c=tuple(Qc),r=(fm.PIN_HOLE/2+0.2,fm.PIN_HOLE/2+2.0),fix='t',tdir=(0.0,1.0))
_bolts=[dict(c=tuple(b),r=(2.6,4.2),fix=None) for b in fm.PL_HOLES]
def supports(kind,k_pin=None,k_cap=None):
    """Pin list for one way to hold the plate. Pins 0 and 1 are supports, then the platform bolts; a third support comes last."""
    if kind=='pins': return [_piv,_plu]+_bolts
    if kind=='cap': return [_piv,_hin]+_bolts
    if kind=='folded': return [_piv,_fol]+_bolts
    if kind=='both': return [_piv,dict(_plu,k=k_pin)]+_bolts+[dict(_hin,k=k_cap)]
pins=supports('pins')
RUNS=[(n,with_weight(n),+1) for n in CASES]                      # design cases (used by hanger_opt.py too)
CHECK_RUNS=[(n,with_weight(n),+1) for n in CHECKS]
FOLD_RUNS=[(n,with_weight(n),+1) for n in FOLDED]
def grip_disp(U,g=g):
    """Grip movement: the platform follows its bolts as a rigid body (least-squares fit through all bolts)."""
    nd=2*g.nn; c=np.array(fm.PL_HOLES,float); n=len(c); u=U[nd+4:nd+4+2*n].reshape(n,2)
    Bc=c.mean(axis=0); ub=u.mean(axis=0); r=c-Bc; du=u-ub
    om=float((r[:,0]*du[:,1]-r[:,1]*du[:,0]).sum()/(r**2).sum())   # small rotation (ccw in x-z)
    rg=np.array([GRIP_HAND[0],GRIP_HAND[2]])-Bc
    return ub+om*np.array([-rg[1],rg[0]])
def bolt_loads(names,sd):
    fx,fz,my=plate_loads(names,sd); bf=bolt_forces(fx,fz,my)
    Bc=np.mean(np.array(fm.PL_HOLES),axis=0); r=Bc-P
    return [(2+i,*f) for i,f in enumerate(bf)], my+r[1]*fx-r[0]*fz     # loads, and their moment about P (+ = front down)
def stress_report(g,mask,E,U):
    vm=stresses(g,E,U); sp=principal_signed(g,E,U); idx=np.where(mask)[0]; i=idx[np.argmax(vm[idx])]
    return dict(vm_p998=float(np.percentile(vm[mask],99.8)),vm_max=float(vm[i]),max_at=[float(g.cx[i]),float(g.cz[i])],max_sign=float(np.sign(sp[i]))),vm,sp
def run(S,g,mask,E,runs,kind):
    """All load cases for one factorised support set."""
    out=[]; fields={}; np_=len(S.pins)
    for name,names,sd in runs:
        loads,MP=bolt_loads(names,sd); U,reac=S(loads); rep,vm,sp=stress_report(g,mask,E,U)
        o=dict(case=name,grip_mm=float(np.hypot(*grip_disp(U,g))),**rep,pivot_N=float(np.linalg.norm(reac[0])),pivot_xz=reac[0].tolist())
        if kind in ('pins','folded','both'): o['plunger_N']=float(np.linalg.norm(reac[1])); o['plunger_xz']=reac[1].tolist()
        if kind in ('cap','both'):
            fc=float(reac[1 if kind=='cap' else np_-1]@CAP_E)            # + = the cap leg pulls the hinge up (a hook cannot push)
            o['cap_N']=fc; o['cap_share']=fc*cap.arm(CAP_E)/MP if abs(MP)>1 else 0.0
        out.append(o); fields[name]=(vm,sp)
    return out,fields
def hot_spots(vm,sp,g,mask,n=5,sep=12.0):
    """The n separate places with the highest von Mises stress: position, value, signed principal stress."""
    v=np.where(mask,vm,0); spots=[]
    for i in np.argsort(-v)[:4000]:
        p=np.array([g.cx[i],g.cz[i]])
        if all(np.hypot(*(p-np.array(q['at'])))>sep for q in spots):
            spots.append(dict(at=[float(p[0]),float(p[1])],vm=float(v[i]),principal=float(sp[i])))
            if len(spots)==n: break
    return spots
GOVERN=['LC5 hand resting 60 N down','LC6 misuse 300 N on front edge']
def fine_check(shape,h=0.5,kinds=('pins','cap')):
    """Governing cases on a finer mesh: the hot spots, with the percentile for comparison."""
    gf=grid(h); mask=shape_mask(shape,gf); E=emod(mask,gf); out={}
    for kind in kinds:
        res,fields=run(Solver(gf,E,fm.PL_T,supports(kind)),gf,mask,E,[r for r in RUNS if r[0] in GOVERN],kind)
        out[kind]={r['case']:dict(vm_p998=r['vm_p998'],vm_max=r['vm_max'],spots=hot_spots(*fields[r['case']],gf,mask)) for r in res}
    return dict(h=h,**out)
def analyse(label,solid,full=True):
    shape,vol=section(solid); mask=shape_mask(shape); E=emod(mask)
    res,fields=run(Solver(g,E,fm.PL_T,supports('pins')),g,mask,E,RUNS+(CHECK_RUNS if full else []),'pins')
    out=dict(label=label,vol_cm3=vol/1000,area_cm2=shape.area/100,res=res); maps={'pins':fields}
    if full:
        out['res_cap'],maps['cap']=run(Solver(g,E,fm.PL_T,supports('cap')),g,mask,E,RUNS+CHECK_RUNS,'cap')
        out['res_folded'],_=run(Solver(g,E,fm.PL_T,supports('folded')),g,mask,E,FOLD_RUNS,'folded')
        out['springs']=cap.share_range(); out['res_both']={}
        for key,k in out['springs'].items():                              # one plate: one pin, one cap leg
            out['res_both'][key],_=run(Solver(g,E,fm.PL_T,supports('both',k['k_pin'],k['k_cap']/2)),g,mask,E,RUNS,'both')
        out['fine']=fine_check(shape)
    return out,mask,maps
def report(R):
    f='   %-38s grip %5.2f mm  vm p99.8 %5.1f  max %5.1f MPa (%s at %.0f, %.0f)  '
    def head(o): return (o['case'],o['grip_mm'],o['vm_p998'],o['vm_max'],'tension' if o['max_sign']>0 else 'compression',*o['max_at'])
    for r in R:
        print(r['label'],'volume %.1f cm3'%r['vol_cm3'])
        print('  pins carry (pivot + plunger):')
        for o in r['res']: print(f%head(o)+'plunger %.0f N  pivot %.0f N'%(o['plunger_N'],o['pivot_N']))
        if 'res_cap' not in r: continue
        print('  cap carries (pivot + cap hook; needs friction >= %.2f under the pad):'%cap.mu_required())
        for o in r['res_cap']:
            print(f%head(o)+('cap leg %.0f N  pivot %.0f N'%(o['cap_N'],o['pivot_N']) if o['cap_N']>0 else 'not possible: the hook cannot push (cap leg %.0f N)'%o['cap_N']))
        print('  both paths, share of the cap at a 60 N hand (no play at the pin):')
        for key,rr in r['res_both'].items():
            o=[q for q in rr if q['case'].startswith('LC5')][0]; k=r['springs'][key]
            print('   %-8s cap path %4.0f N/mm, bushing %4.0f N/mm per pin: cap %3.0f %%  (cap leg %.0f N, plunger %.0f N, grip %.2f mm)'%(key,k['k_cap'],k['k_pin'],100*o['cap_share'],o['cap_N'],o['plunger_N'],o['grip_mm']))
        print('  folded:')
        for o in r['res_folded']: print(f%head(o)+'plunger %.0f N  pivot %.0f N'%(o['plunger_N'],o['pivot_N']))
        print('  hot spots on a %.1f mm mesh (they rise with a finer mesh where the outline has a sharp notch):'%r['fine']['h'])
        for kind in ('pins','cap'):
            for case,v in r['fine'][kind].items():
                print('   %-5s %-32s p99.8 %5.1f  max %5.1f : '%(kind,case,v['vm_p998'],v['vm_max'])+'; '.join('%+.0f MPa at (%.0f, %.0f)'%(s['principal'],*s['at']) for s in v['spots'][:4]))
def picture(masks,maps,fn,case,titles,vmax):
    import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
    fig,axs=plt.subplots(1,len(titles),figsize=(6.5*len(titles),5.5))
    for ax,(mask,fields),title in zip(axs,zip(masks,maps),titles):
        v=np.where(mask,fields[case][0],np.nan).reshape(g.nx,g.nz).T
        im=ax.imshow(v,origin='lower',extent=[X0,X1,Z0,Z1],cmap='turbo',vmin=0,vmax=vmax); ax.set_aspect('equal'); ax.set_title(title)
    fig.colorbar(im,ax=axs,shrink=.8); plt.savefig(fn,dpi=85,bbox_inches='tight'); plt.close(fig)
def main():
    a,ma,fa=analyse('v2',fm.side_plate(+1,optimised=False),full=False); b,mb,fb=analyse('opt',fm.side_plate(+1,optimised=True))
    json.dump([a,b],open('verify.json','w'),indent=1); report([a,b])
    picture([ma,mb],[fa['pins'],fb['pins']],'vm_compare.png',GOVERN[0],['v2 plate - von Mises, LC5 (MPa)','optimised truss plate - von Mises, LC5 (MPa)'],4)
    picture([mb,mb],[fb['pins'],fb['cap']],'vm_paths.png',GOVERN[1],['pins carry - von Mises, 300 N misuse (MPa)','cap carries - von Mises, 300 N misuse (MPa)'],25)
    return [a,b]
if __name__=='__main__': main()
