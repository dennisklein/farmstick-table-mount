import numpy as np, sys, json, math
sys.path.insert(0,'.'); sys.path.insert(0,'..')
import foldmount as fm, scipy.sparse as sp, scipy.sparse.linalg as spl
from fe2d import *
from plate_cases import plate_loads, bolt_forces
from loads import CASES, combine, resultant
from matplotlib.path import Path
import shapely.geometry as sg
from scipy.ndimage import distance_transform_edt
out={}
HL=json.load(open('hanger_loads.json'))
# ---------- hanger FE ----------
prof=json.load(open('../hanger_profile.json')); shp=sg.Polygon(prof['exterior'],prof['holes'])
h=1.0; X0,X1,Z0,Z1=-172,-73,-190,-40
g=Grid(X0,Z0,h,int(round((X1-X0)/h)),int(round((Z1-Z0)/h)))
pts=np.c_[g.cx,g.cz]; m=Path(np.array(shp.exterior.coords)).contains_points(pts)
for i in shp.interiors: m&=~Path(np.array(i.coords)).contains_points(pts)
for c in [fm.P,fm.K]+fm.BRIDGE_BOLTS: m&=np.hypot(g.cx-c[0],g.cz-c[1])>3.3
d=distance_transform_edt(m.reshape(g.nx,g.nz)).ravel()*h; E=np.where(m,np.where(d<=2.2,2200.,700.),1e-3)
P=np.array(fm.P); K=np.array(fm.K)
pins=[dict(c=tuple(P),r=(2.9,4.3),fix=None),dict(c=tuple(K),r=(2.9,4.3),fix=None)]+[dict(c=tuple(b),r=(2.9,4.3),fix='xz') for b in fm.BRIDGE_BOLTS]
res=[]
for name,(fp,fk) in HL.items():
    U,reac=solve(g,E,fm.KN_T,pins,[(0,*fp),(1,*fk)],return_info=True)
    vm=stresses(g,E,U)[m]; bolts=[np.linalg.norm(reac[i]) for i in (2,3)]
    res.append((name,float(np.percentile(vm,99.8)),bolts))
out['hanger']=res
print('HANGER (bolted to bridge at 2 M6, conservative: no table/plank contact)')
for n,v,b in res: print('  %-32s vm %.1f MPa   bridge bolts %.0f / %.0f N'%(n,v,*b))
# ---------- per-joint hand checks ----------
def lc(n): return [n] if n.startswith('LC1') else ['LC1 weight only',n]
ver=json.load(open('verify.json'))[1]['res']
piv=max(o['pivot_N'] for o in ver if not o['case'].startswith('LC6')); piv6=[o['pivot_N'] for o in ver if o['case'].startswith('LC6')][0]
plu=max(o['plunger_N'] for o in ver if not o['case'].startswith('LC6')); plu6=[o['plunger_N'] for o in ver if o['case'].startswith('LC6')][0]
C0=1370.0   # 608 static load rating (N)
rows=[]
rows.append(('608ZZ bearing, radial', piv, piv6, 'C0 = 1370 N static', f'{C0/piv6:.1f}x at misuse'))
# plunger pin M6 (minor dia 4.77), single shear across the 1 mm gap + bending over ~2 mm lever
A=math.pi*4.77**2/4; Wb=math.pi*4.77**3/32
tau=plu6/A; sb=plu6*2.0/Wb
rows.append(('Plunger pin M6 (steel 8.8)', plu, plu6, f'shear {tau:.0f} MPa, bending {sb:.0f} MPa', f'{min(380/tau,640/sb):.1f}x vs 8.8 steel'))
# plunger pin bearing in PLA plate (12 mm) and hanger (12 mm)
bp=plu6/(6*12); rows.append(('Plunger hole bearing in PLA', plu/(6*12), bp, 'per 12 mm plate', f'{40/bp:.1f}x vs ~40 MPa'))
# pivot M6 bolt bending between bearing and hanger (gap 1 mm, lever ~4.5 mm)
Wb8=math.pi*6.47**3/32   # M8 axle, minor dia 6.47
sbp=piv6*4.5/Wb8; rows.append(('Pivot M8 axle bending', piv*4.5/Wb8, sbp, 'MPa, lever 4.5 mm', f'{640/sbp:.1f}x vs 8.8'))
# platform bolts (3 per side, single shear, bearing in the PLA rib)
bf6=max(np.linalg.norm(f) for f in bolt_forces(*plate_loads(lc('LC6 misuse 300 N on front edge'),+1)))
bf5=max(max(np.linalg.norm(f) for f in bolt_forces(*plate_loads(lc(n),s))) for n in CASES if not n.startswith('LC6') for s in (1,-1))
rt=fm.RIB_T; rows.append((f'Platform M6 bolt, bearing in {rt:g} mm rib', bf5/(6*rt), bf6/(6*rt), f'bolt force {bf5:.0f} / {bf6:.0f} N', f'{40/(bf6/(6*rt)):.1f}x'))
# bridge screws: hanger bolt reactions go into the bridge, bridge into the table via 6 screws + plate contact
hb6=max(max(b) for n,v,b in res if n.startswith('LC6')); hb=max(max(b) for n,v,b in res if not n.startswith('LC6'))
rows.append(('Hanger->bridge M6 bolts (shear)', hb, hb6, 'N per bolt', f'{7000/hb6:.0f}x vs 8.8 M6 shear'))
# platform beam: 300 N at x=230, root at x~45 (outside the notch)
M=300*(230-45)   # Nmm, both sides together
# section at root: 6 mm plate 200 wide + 2 inner ribs 8x(~30) + 2 edge ribs 8x12  (z measured down from platform top)
parts=[(200*6,3.0),(2*8*30,6+15),(2*8*12,6+6)]
A_=sum(a for a,_ in parts); zc=sum(a*z for a,z in parts)/A_
I=200*6**3/12+200*6*(3-zc)**2+2*(8*30**3/12+8*30*(21-zc)**2)+2*(8*12**3/12+8*12*(12-zc)**2)
sig=M*(36-zc)/I
rows.append(('Platform ribs, bending at root', sig*W/300 if (W:=0) else sig*60/300, sig, 'MPa (60 N hand / 300 N misuse at front edge)', f'{40/sig:.1f}x'))
out['rows']=rows
print('\nJOINTS AND PARTS (operation max / 300 N misuse)')
for r in rows: print('  %-38s %8.1f %8.1f   %s   %s'%r)
json.dump(out,open('hand_calcs.json','w'),indent=1,default=float)
