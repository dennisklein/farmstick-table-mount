import sys, os, numpy as np, trimesh, cadquery as cq
sys.path.insert(0,'.'); import foldmount as fm
out='out/stl'; os.makedirs(out,exist_ok=True)
P=fm.build_all()
extra={'pin_knob':fm.pin_knob(),'tube':fm.tube(),'inner_spacer':fm.inner_spacer(),'plunger_housing':fm.plunger_housing(),'spool_plate':fm.spring_spool(fm.Y_OUT),'tpu_pad':fm.tpu_pad(),'tpu_bushing':fm.tpu_bushing(),'spool_cap':fm.spring_spool(fm.Y_KN0+fm.CAPLEG_T)}
# (part, source, print rotation(s): (axis, angle) or a list of them applied in order, qty per mount)
spec=[('hanger_L',P['hanger_L'],('x',90),1),('hanger_R',P['hanger_R'],('x',-90),1),('desk_bridge',P['desk_bridge'],('x',180),1),
      ('side_plate_L',P['side_plate_L'],('x',-90),1),('side_plate_R',P['side_plate_R'],('x',90),1),
      ('tube',extra['tube'],('x',90),2),
      ('cap_leg_L',P['cap_leg_L'],('x',90),1),('cap_leg_R',P['cap_leg_R'],('x',-90),1),('cap_bridge',P['cap_bridge'],('x',180),1),
      ('xbrace',P['xbrace'],[('y',fm.xbrace_frame()[2]),('x',180)],1),('platform',P['platform'],('x',180),1),
      ('cable_clip',fm.cable_clip(),('x',90),1),
      ('pin_knob',extra['pin_knob'],None,2),('inner_spacer',extra['inner_spacer'],None,4),('plunger_housing',extra['plunger_housing'],None,2),('spool_plate',extra['spool_plate'],None,2),('spool_cap',extra['spool_cap'],None,2),('tpu_pad_R (TPU)',fm.tpu_pad(False,'R'),None,1),('tpu_pad_L (TPU)',fm.tpu_pad(False,'L'),None,1),('tpu_bushing (TPU)',extra['tpu_bushing'],None,2),('fit_coupon',fm.fit_coupon(),None,1),('upstop (TPU)',fm.upstop_bumper(+1),None,2),('lug_pad (TPU)',fm.lug_pad(),None,2)]
rows=[]
for name,s,rot,q in spec:
    v=s.val()
    for ax,ang in ([rot] if rot and isinstance(rot[0],str) else rot or []):
        v=v.rotate(cq.Vector(0,0,0),cq.Vector(*{'x':(1,0,0),'y':(0,1,0),'z':(0,0,1)}[ax]),ang)
    bb=v.BoundingBox(); v=v.translate(cq.Vector(-(bb.xmin+bb.xmax)/2,-(bb.ymin+bb.ymax)/2,-bb.zmin))
    fn=f'{out}/{name.split(" ")[0]}.stl'; cq.exporters.export(cq.Workplane().add(v),fn,tolerance=0.05,angularTolerance=0.1)
    m=trimesh.load(fn); ext=m.extents
    rows.append((name,q,ext,m.volume/1000,m.is_watertight))
for r in rows: print(f"{r[0]:14s} x{r[1]}  {r[2][0]:6.1f} x {r[2][1]:6.1f} x {r[2][2]:6.1f}  {r[3]:6.1f} cm3 wt={r[4]}  fits={max(r[2])<=255}")
import json; json.dump({n.split(' ')[0]:q for n,_,_,q in spec},open(f'{out}/parts.json','w'),indent=1)   # qty per mount, checked by print_plates.py
bad=[r[0] for r in rows if not r[4] or max(r[2])>255]
# assembly STEP
asm=cq.Assembly()
for k,v in P.items(): asm.add(v,name=k)
asm.add(fm.table_proxy()[0],name='table_proxy'); asm.add(fm.table_proxy()[1],name='plank_proxy'); asm.add(fm.stick_proxy(),name='farmstick_proxy')
asm.export('out/foldmount_assembly.step')
if bad: sys.exit(f'EXPORT FAILED: not watertight or too big for the A1: {bad}')
