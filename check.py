import numpy as np, trimesh, cadquery as cq, os, sys
sys.path.insert(0,'.')
import foldmount as fm
os.makedirs('asm', exist_ok=True)
parts = fm.build_all()
t,p = fm.table_proxy()
parts['table']=t; parts['plank']=p; parts['stick']=fm.stick_proxy()
parts['tpu_pad']=fm.tpu_pad(True)   # tpu_pad_asm (viewer only, not in collision lists)
park={}
for side,sg in (('R',1),('L',-1)):
    parts['plunger_'+side],parts['knob_'+side],parts['pin_'+side]=fm.plunger_asm(sg,park=False)   # engaged (viewer, pin-in-hole check)
    park['knob_'+side],park['pin_'+side]=fm.plunger_asm(sg,park=True)[1:]                         # parked: the fold sweep
M={}
for k,v in parts.items():
    fn=f'asm/{k}.stl'; cq.exporters.export(v, fn, tolerance=0.1, angularTolerance=0.15)   # fine enough for smooth shading in the viewer
    M[k]=trimesh.load(fn)
MP={}
for k,v in park.items():
    fn=f'/tmp/park_{k}.stl'; cq.exporters.export(v, fn, tolerance=0.1, angularTolerance=0.15); MP[k]=trimesh.load(fn)
fixed=['hanger_L','hanger_R','desk_bridge','pivot_tube','cable_clip','upstop_L','upstop_R','table','plank','plunger_L','plunger_R','knob_L','knob_R','pin_L','pin_R']   # knobs and pins parked in hits()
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
            v=vol(m,MP.get(f,M[f]))
            if v>1: h.append(f"{k}x{f}:{v:.0f}")
    return h
FAILS=[]
def need(ok,msg):
    """Record a failed expectation (see CLAUDE.md, Verification); the script exits 1 at the end."""
    if not ok: FAILS.append(msg); print('  FAIL:',msg)
    return ok
FOLD_CLOSED_OK={10}   # cap shut at fold 10 hits the table: the user holds the cap open there (the table edge opens it on the way up)
STOP_FREE=(-5,-2,0,fm.CAP_OPEN); STOP_HIT=(-6.5,fm.CAP_OPEN+3)   # closed stop: the PLA lug meets the plate at about -5.8 deg (through the 1 mm TPU strip LUG_PAD on its bottom face at about -3.5); open stop past CAP_OPEN
if __name__=='__main__':
    bad=[k for k,m in M.items() if not m.is_watertight]
    print("watertight issues:",bad); need(not bad,f'not watertight: {bad}')
    print("fixed parts vs table and plank (must not overlap):")
    for k in fixed:
        if k in ('table','plank'): continue
        h=[f"{k}x{f}:{v:.0f}" for f in ('table','plank') for v in [vol(M[k],M[f])] if v>1]
        print(" ",k,h); need(not h,f'fixed part inside the table: {h}')
    print("deployed, cap 0..30:")
    for a in range(0,31,5):
        h=hits(0,a); print(" cap",a,h); need(not h,f'deployed, cap {a}: {h}')
    print("stick at full N tilt (grip + hand, fm.n_tilt_zone) vs every other part, deployed, cap 0:")
    zf='/tmp/n_tilt_zone.stl'; cq.exporters.export(fm.n_tilt_zone(), zf); Z=trimesh.load(zf)
    h=[f"{k}:{v:.0f}" for k,m in moving(0,0)+[(f,M[f]) for f in fixed] if k not in ('stick','platform') for v in [vol(Z,m)] if v>1]
    print(" ",h); need(not h,f'the stick at full N tilt hits {h}')
    xr=fm.STICK_XC-80-fm.FOOT_D/2-fm.STICK_N_REACH; eb=max(v['bot'][1] for v in fm.MOUNTS.values())
    print("  N reach at x %.1f, table bottom edge at most x %.1f (MOUNTS): clear %.1f mm"%(xr,eb,xr-eb)); need(xr-eb>=3,f'N reach {xr:.1f} is less than 3 mm in front of the table edge {eb:.1f}')
    print("fold with cap open:")
    for th in range(10,141,10):
        h=hits(th,fm.CAP_OPEN); print(" fold",th,h); need(not h,f'fold {th}, cap open: {h}')
    print("cap closed while folding (spring shut):")
    for th in range(0,141,10):
        h=hits(th,0,only=cap+['spring']); print(" fold",th,h); need(not h or th in FOLD_CLOSED_OK,f'fold {th}, cap shut: {h}')
    print("stops: lug vs plate")
    for a in sorted(STOP_FREE+STOP_HIT):
        m=M['cap_leg_R'].copy(); m.apply_transform(R(a,fm.H)); v=vol(m,M['side_plate_R']); print(" cap",a,"lug/plate overlap %.1f"%v)
        if a in STOP_FREE: need(v<=0.5,f'cap {a}: lug hits the plate ({v:.1f} mm3), the stop engages too early')
        else: need(v>1,f'cap {a}: lug does not reach the plate, no end stop')
    v=vol(M['stick'],trimesh.util.concatenate([M[k].copy().apply_transform(R(fm.CAP_OPEN,fm.H)) for k in cap]))
    print("cap vs stick at open: %.1f"%v); need(v<=1,f'open cap hits the stick ({v:.0f} mm3)')
    print("snap-over on deploy: min cap angle needed per fold angle")
    for th in range(40,-1,-4):
        need_a=None
        for a in range(0,int(fm.CAP_OPEN)+1,2):
            if not hits(th,a,only=cap): need_a=a; break
        print(" fold",th,"cap>=",need_a); need(need_a is not None,f'fold {th}: the cap cannot pass the table edge')
    print("plunger pins engaged (in the side plate holes): overlap with the plates")
    for th in (0,fm.FOLD):
        ov={s:vol(M['pin_'+s],M['side_plate_'+s].copy().apply_transform(R(th,fm.P))) for s in 'LR'}
        print(" fold",th,["%s %.2f"%kv for kv in ov.items()]); need(max(ov.values())<=0.5,f'fold {th}: engaged pin hits the plate {ov}')
    print("past the folded position, pins parked (what stops the frame):")
    for th in (fm.FOLD+2,fm.FOLD+5,fm.FOLD+10): print(" fold",th,hits(th,0))
    for th,a in ((0,0),(0,fm.CAP_OPEN),(140,0)):
        L=springs(th,a)[0][2]; print(" spring length at fold",th,"cap",a,": %.1f"%L)
        lo,hi=getattr(fm,'SPR_FREE',35.0),getattr(fm,'SPR_MAX',60.0)   # extension spring: free length .. max stretch
        need(lo<=L<=hi,f'spring length {L:.1f} mm at fold {th}, cap {a}: outside {lo:.0f}..{hi:.0f} mm')
    if FAILS: print(f'\nCHECK FAILED ({len(FAILS)}):'); [print('  '+f) for f in FAILS]; sys.exit(1)
    print('\nCHECK OK')
