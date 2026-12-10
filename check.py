import numpy as np, trimesh, cadquery as cq, os, sys
sys.path.insert(0,'.')
import foldmount as fm
os.makedirs('asm', exist_ok=True)
parts = fm.build_all()
t,p = fm.table_proxy()
parts['table']=t; parts['plank']=p; parts['stick']=fm.stick_proxy()
parts['tpu_pad']=fm.tpu_pad(True)   # tpu_pad_asm (viewer only, not in collision lists)
ph=fm.plunger_housing().val()
for side,sg in (('R',1),('L',-1)):
    v=ph.rotate(cq.Vector(0,0,0),cq.Vector(1,0,0),-90*sg)   # z -> +y (R) / -y (L)
    v=v.translate(cq.Vector(fm.K[0], sg*(fm.Y_KN0+fm.KN_T), fm.K[1]))
    parts['plunger_'+side]=cq.Workplane().add(v)
M={}
for k,v in parts.items():
    fn=f'asm/{k}.stl'; cq.exporters.export(v, fn, tolerance=0.1, angularTolerance=0.15)   # fine enough for smooth shading in the viewer
    M[k]=trimesh.load(fn)
fixed=['hanger_L','hanger_R','desk_bridge','pivot_tube','table','plank','plunger_L','plunger_R']
frame=['side_plate_L','side_plate_R','xbrace','platform','stick']
cap=['cap_leg_L','cap_leg_R','cap_bridge','hinge_tube']
def R(a,pt): return trimesh.transformations.rotation_matrix(np.radians(a),[0,1,0],[pt[0],0,pt[1]])
def vol(a,b):
    ba,bb=a.bounds,b.bounds
    if (ba[1]<bb[0]).any() or (bb[1]<ba[0]).any(): return 0.0
    i=trimesh.boolean.intersection([a,b],engine='manifold')
    return 0.0 if len(i.faces)==0 else i.volume
def tp(T,x,y,z): return (T@np.array([x,y,z,1]))[:3]
def springs(th,ph):
    out=[]
    for sg in (1,-1):
        c=tp(R(th,fm.P)@R(ph,fm.H),fm.SPR_C[0],sg*fm.SPR_Y,fm.SPR_C[1]); s=tp(R(th,fm.P),fm.SPR_S[0],sg*fm.SPR_Y,fm.SPR_S[1])
        cyl=trimesh.creation.cylinder(radius=5,segment=[c,s]); out.append(('spring',cyl, np.linalg.norm(c-s)))
    return out
def moving(th,ph):
    ms=[]
    for k in frame: m=M[k].copy(); m.apply_transform(R(th,fm.P)); ms.append((k,m))
    for k in cap:
        m=M[k].copy(); m.apply_transform(R(th,fm.P)@R(ph,fm.H)); ms.append((k,m))
    ms+= [(n,m) for n,m,_ in springs(th,ph)]
    return ms
def hits(th,ph,only=None):
    h=[]
    for k,m in moving(th,ph):
        if only and k not in only: continue
        for f in fixed:
            v=vol(m,M[f])
            if v>1: h.append(f"{k}x{f}:{v:.0f}")
    return h
if __name__=='__main__':
    print("watertight issues:",[k for k,m in M.items() if not m.is_watertight])
    print("deployed, cap 0..30:")
    for a in range(0,31,5): print(" cap",a,hits(0,a))
    print("fold with cap open:")
    for th in range(10,141,10): print(" fold",th,hits(th,fm.CAP_OPEN))
    print("cap closed while folding (spring shut):")
    for th in range(0,141,10): print(" fold",th,hits(th,0,only=cap+['spring']))
    print("stops: lug vs plate")
    for a in (-2,0,fm.CAP_OPEN,fm.CAP_OPEN+3):
        m=M['cap_leg_R'].copy(); m.apply_transform(R(a,fm.H)); print(" cap",a,"lug/plate overlap %.1f"%vol(m,M['side_plate_R']))
    print("cap vs stick at open:", vol(trimesh.util.concatenate([M[k].copy().apply_transform(R(fm.CAP_OPEN,fm.H)) or M[k] for k in []]) if False else M['stick'], trimesh.util.concatenate([ (lambda m:(m.apply_transform(R(fm.CAP_OPEN,fm.H)),m)[1])(M[k].copy()) for k in cap])))
    print("snap-over on deploy: min cap angle needed per fold angle")
    for th in range(40,-1,-4):
        need=None
        for a in range(0,int(fm.CAP_OPEN)+1,2):
            if not hits(th,a,only=cap): need=a; break
        print(" fold",th,"cap>=",need)
    for th,a in ((0,0),(0,fm.CAP_OPEN),(140,0)):
        print(" spring length at fold",th,"cap",a,": %.1f"%springs(th,a)[0][2])
