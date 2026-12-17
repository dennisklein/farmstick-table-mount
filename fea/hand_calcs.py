"""Hanger FE and the hand checks of every joint, for both load paths:
  pins   the plunger pins carry the moment about the pivot (path A)
  cap    the cap hook carries it (path B, needs friction under the pad, see cap_path.py)
Each row gives the largest value in normal use (LC1 to LC5), the value at the 300 N misuse case
(LC6) and the margin at misuse. The steel is the bought A2 stainless rod: margins are given
against the yield of A2-50 and A2-70, because the rod has no class mark.
Reads verify.json (run final_fe.py first). Writes hand_calcs.json."""
import numpy as np, sys, json, math
sys.path.insert(0,'.'); sys.path.insert(0,'..')
import foldmount as fm
from plate_cases import plate_loads, bolt_forces
from loads import CASES, combine, resultant, with_weight, is_misuse, pivot_moment
import materials as mat, cap_path as cap, hanger_fe as HF

ver=json.load(open('verify.json'))[1]
A={o['case']:o for o in ver['res']}; B={o['case']:o for o in ver['res_cap']}; F_={o['case']:o for o in ver['res_folded']}
OPER=[n for n in CASES if not is_misuse(n)]; MIS='LC6 misuse 300 N on front edge'
def oper(res,key): return max(res[n][key] for n in OPER)

# ---------- hanger FE: the plate's support reactions, reversed, load the hanger ----------
def hanger(o,path):
    fk=-np.array(o['plunger_xz']) if path=='pins' else np.zeros(2)
    return dict(case=o['case'],path=path,**HF.response(-np.array(o['pivot_xz']),fk))
hang=[hanger(o,'pins') for o in ver['res']]+[hanger(o,'cap') for o in ver['res_cap'] if o['cap_N']>0]
HA={r['case']:r for r in hang if r['path']=='pins'}; HB={r['case']:r for r in hang if r['path']=='cap'}
print('HANGER (bolted to the bridge at 2 M6, conservative: no table/plank contact)')
for r in hang:
    if r['case'] in CASES: print('  %-5s %-34s vm p99.8 %5.1f  max %5.1f MPa   bridge bolts %4.0f / %4.0f N'%(r['path'],r['case'],r['vm_p998'],r['vm_max'],*r['bolts']))

# ---------- rows ----------
# Texts are templates with numbered slots, so that the 3D page can translate them: T('lever {0} mm', 4.75)
def T(t,*a): return dict(t=t,a=[x if isinstance(x,str) or x is None else round(float(x),2) for x in a])    # None: no value (shown as 'no contact')
def txt(T_): return T_['t'].format(*['no contact' if x is None else x if isinstance(x,str) else '%g'%x for x in T_['a']])
rows=[]
def r1(x): return round(float(x),1)
def steel(s):
    """Margin against the yield of the two A2 classes."""
    lo,hi=mat.STEEL_YIELD['A2-50']/s,mat.STEEL_YIELD['A2-70']/s
    return T('A2-50 {0}x, A2-70 {1}x',r1(lo),r1(hi)),lo
def pla(s): return T('{0}x vs {1} MPa',r1(mat.PLA_ALLOW/s),mat.PLA_ALLOW),mat.PLA_ALLOW/s
def row(path,name,o,mi,unit,basis,margin,m_low=None):
    """m_low: the smallest margin at misuse as a number (None = not a strength check)."""
    rows.append(dict(path=path,name=name,oper=None if o is None else float(o),misuse=float(mi),unit=unit,basis=basis,margin=margin,margin_min=None if m_low is None else float(m_low)))

# --- pins carry ---
piv,piv6=oper(A,'pivot_N'),A[MIS]['pivot_N']; plu,plu6=oper(A,'plunger_N'),A[MIS]['plunger_N']
C0=T('C0 = {0} N static',mat.C0_608)
row('pins','608ZZ at the pivot, radial',piv,piv6,'N',C0,T('{0}x',r1(mat.C0_608/piv6)),mat.C0_608/piv6)
# plunger pin: M6 A2 rod, clamped in the hanger guide. Lever from the hanger's inner face to the middle of
# the bearing length in the plate: gap + entry cone + half of the rest of the engagement.
ENG=getattr(fm,'PIN_ENG',6.0); CONE=getattr(fm,'PIN_CONE',1.5); LB=ENG-CONE; LEV=fm.RING_T+CONE+LB/2
Ap=math.pi*mat.D3_M6**2/4; Wp=math.pi*mat.D3_M6**3/32
def pin_bend(F): return F*LEV/Wp
t,ml=steel(pin_bend(plu6))
row('pins','Plunger pin M6 (A2 rod), bending',pin_bend(plu),pin_bend(plu6),'MPa',T('lever {0} mm, {1} mm in the plate; shear {2} MPa',LEV,ENG,round(plu6/Ap)),t,ml)
pb=lambda F:F/(mat.D_M6*LB); s100=17.0
row('pins','Pin on the TPU bushing, pressure',pb(plu),pb(plu6),'MPa',T('{0} mm bearing length; FLEX medium has 17 MPa at 100 % strain',LB),
    T('{0}x: the bushing is squeezed flat, then PLA carries',r1(s100/pb(plu6))) if pb(plu6)>s100 else T('{0}x vs 17 MPa',r1(s100/pb(plu6))),s100/pb(plu6))
# pin in the hanger guide: a short pin in a socket, loaded outside the socket: edge pressure F/(dL) (4 + 6a/L)
pg=lambda F:F/(mat.D_M6*fm.KN_T)*(4+6*LEV/fm.KN_T)
x_=1+2*LEV/fm.KN_T; Fpl=1.5*mat.PLA_ALLOW*mat.D_M6*fm.KN_T*(math.sqrt(x_*x_+1)-x_)      # plastic limit of the socket
row('pins','Pin in the hanger guide, edge pressure',pg(plu),pg(plu6),'MPa',T('elastic peak at the hole edge; plastic limit of the guide {0} N; the housing guides the pin too',round(Fpl)),T('{0}x vs the plastic limit',r1(Fpl/plu6)),Fpl/plu6)
# pivot axle: M8 A2 rod, bending between the bearing centre and the hanger face
W8=math.pi*mat.D3_M8**3/32; LA=fm.Y_KN0-(fm.Y_POCKET+fm.BRG_W/2)
t,ml=steel(piv6*LA/W8)
row('pins','Pivot M8 axle (A2 rod), bending',piv*LA/W8,piv6*LA/W8,'MPa',T('lever {0} mm',LA),t,ml)
hb=max(max(HA[n]['bolts']) for n in OPER); hb6=max(HA[MIS]['bolts']); cap_bolt=0.58*mat.STEEL_YIELD['A2-70']*20.1
row('pins','Hanger to bridge M6 bolts, shear',hb,hb6,'N',T('per bolt; M6 A2-70 yields in shear at {0} N',round(cap_bolt)),T('{0}x',r1(cap_bolt/hb6)),cap_bolt/hb6)
hs,hs6=max(HA[n]['vm_p998'] for n in OPER),HA[MIS]['vm_p998']
t,ml=pla(HA[MIS]['vm_max'])
row('pins','Hanger, stress (FE)',hs,hs6,'MPa',T('99.8th percentile; element maximum {0} MPa at misuse',r1(HA[MIS]['vm_max'])),t,ml)
# front table screws (W7): the bridge turns about its rear end and pulls on the screws.
# Rigid bridge: it turns about its rear edge. Flexible bridge: about the rear screw row.
xs=sorted({x for x,_ in fm.BRIDGE_SCREWS}); x_edge=-170.0
def screw_tension(n):
    out=[]
    for x0 in (x_edge,xs[0]):
        Mt=resultant(combine(with_weight(n)),(x0,0,fm.UNDER))[1][1]             # + = front down
        lev=[x-x0 for x in xs]; out.append(max(Mt,0)*max(lev)/(2*sum(l*l for l in lev)))
    return out
st=[max(screw_tension(n)[i] for n in OPER) for i in (0,1)]; st6=screw_tension(MIS)
lo,hi=mat.INSERT_PULLOUT
row('pins','Front table screw (M6x15 wood insert), tension',st[1],st6[1],'N',T('flexible bridge; rigid bridge: {0} / {1} N. Chipboard pull-out {2} to {3} N (mean), work limit one third',round(st[0]),round(st6[0]),lo,hi),
    T('{0}x to {1}x vs pull-out; {2}x vs the work limit',r1(lo/st6[1]),r1(hi/st6[1]),r1(lo*mat.INSERT_WORK/st6[1])),lo/st6[1])

# --- cap carries ---
def cap_parts(n):
    """Cap parts for the leg force of the FE (the worse side counts for both legs)."""
    Fc=2*max(B[n]['cap_N'],0.0); r,C,e=cap.link(0.0,Fc); return Fc,cap.parts(Fc,e,C,r)
cp={n:cap_parts(n) for n in OPER+[MIS]}
def cv(key,n): return cp[n][1][key]
def co(key): return max(cv(key,n) for n in OPER)
def mu_at(dt,F=0.0):
    """Friction the hook needs with a tabletop dt mm thicker; None if the pad does not reach the table."""
    m=cap.mu_required(dt,F); return None if m!=m else m
mu=mu_at(0.0); mu6=mu_at(0.0,cp[MIS][0])
row('cap','Friction needed under the cap pad',mu,mu6,'',T('TPU on the tabletop has about {0} to {1}; tabletop 1 mm thicker: {2}, 1 mm thinner: {3}',*mat.MU_PAD,mu_at(1.0),mu_at(-1.0)),
    T('{0}x to {1}x',r1(mat.MU_PAD[0]/mu6),r1(mat.MU_PAD[1]/mu6)),mat.MU_PAD[0]/mu6)
c5,c6=oper(B,'cap_N'),B[MIS]['cap_N']; pv6=B[MIS]['pivot_N']
row('cap','608ZZ at the cap hinge, radial (= force in one cap leg)',c5,c6,'N',T('C0 = {0} N static; pivot bearing: {1} / {2} N',mat.C0_608,round(oper(B,'pivot_N')),round(pv6)),T('{0}x',r1(mat.C0_608/c6)),mat.C0_608/c6)
LH=LA+fm.CAPLEG_T/2; t,ml=steel(c6*LH/W8)
row('cap','Hinge M8 axle (A2 rod), bending',c5*LH/W8,c6*LH/W8,'MPa',T('lever {0} mm to the middle of the cap leg',LH),t,ml)
t,ml=pla(cv('leg_stress',MIS))
row('cap','Cap leg, tension + bending',co('leg_stress'),cv('leg_stress',MIS),'MPa',T('in the walls of the {0} x {1} mm leg',fm.UP_X[1]-fm.UP_X[0],fm.CAPLEG_T),t,ml)
t,ml=pla(cv('arm_stress',MIS))
if cv('key',MIS):
    row('cap','Cap leg top arm, bending',co('arm_stress'),cv('arm_stress',MIS),'MPa',T('the key puts the force on the arm {0} mm behind the leg',r1(cv('arm_lever',MIS))),t,ml)
    t,ml=pla(cv('key_pressure',MIS))
    row('cap','Key between cap leg and bridge, pressure',co('key_pressure'),cv('key_pressure',MIS),'MPa',T('V key {0} x {1} mm; the M3 screws only clamp: the wedge pulls on each with {2} / {3} N (no friction on the key faces)',fm.KEY['x1']-fm.KEY['x0'],fm.KEY['h'],round(co('screw_tension_N')),round(cv('screw_tension_N',MIS))),t,ml)
else:
    row('cap','Cap leg top arm, bending',co('arm_stress'),cv('arm_stress',MIS),'MPa',T('the rear M3 screw hangs {0} mm behind the leg',fm.UP_X[0]-fm.BR_X[0]),t,ml)
    t,ml=pla(cv('insert_peak',MIS))
    if ml<1: t=T('{0}x vs {1} MPa: the insert seat yields locally',*t['a'])
    row('cap','M3 insert at the cap bridge end, edge pressure',co('insert_peak'),cv('insert_peak',MIS),'MPa',T('front screw: {0} / {1} N; mean pressure {2} MPa at misuse; the clamp friction of the screws is not counted',round(co('screw_front_N')),round(cv('screw_front_N',MIS)),r1(cv('insert_mean',MIS))),t,ml)
row('cap','TPU pad on the table edge, pressure',co('pad_pressure'),cv('pad_pressure',MIS),'MPa',T('peak near the legs; line load: {0} / {1} N/mm',round(co('edge_line_load')),round(cv('edge_line_load',MIS))),T('{0}x vs 17 MPa',r1(s100/cv('pad_pressure',MIS))),s100/cv('pad_pressure',MIS))
neck=[q for q in ver['fine']['cap'][MIS]['spots'] if q['principal']>0][0]; neck5=[q for q in ver['fine']['cap']['LC5 hand resting 60 N down']['spots'] if q['principal']>0][0]
t,ml=pla(neck['principal'])
row('cap','Side plate, largest tension (FE, 0.5 mm mesh)',neck5['principal'],neck['principal'],'MPa',T('at ({0}, {1}): the neck of the front upright below the hinge',round(neck['at'][0]),round(neck['at'][1])),t,ml)
hsb,hsb6=max(HB[n]['vm_p998'] for n in OPER if n in HB),HB[MIS]['vm_p998']
t,ml=pla(HB[MIS]['vm_max'])
row('cap','Hanger, stress (FE)',hsb,hsb6,'MPa',T('the pivot pushes the hanger up against the bridge: no tension in the table screws'),t,ml)

# --- both paths ---
RIB=fm.RIB_T
def bolt_max(n,s=+1): return max(np.linalg.norm(f) for f in bolt_forces(*plate_loads(with_weight(n),s)))
bf5=max(bolt_max(n,s) for n in OPER for s in (1,-1)); bf6=bolt_max(MIS)
t,ml=pla(bf6/(6*RIB))
row('both','Platform M6 bolt, bearing in the rib',bf5/(6*RIB),bf6/(6*RIB),'MPa',T('{0} bolts per side, {1} mm rib; bolt force: {2} / {3} N',len(fm.PL_HOLES),RIB,round(bf5),round(bf6)),t,ml)
# platform truss: 3D frame FE (platform_verify.py), the stick on its feet and bolts; infill low (worst)
pv=json.load(open('platform_verify.json')); pk=min((k for k in pv if k.startswith('infill') and k.endswith('MPa')),key=lambda k:float(k.split()[1]))
pvo=max(pv[pk][n]['vmax_platform'] for n in OPER+['LC4 side 40 N, to W']); pvm=max(pv[pk][n]['vmax_platform'] for n in pv[pk] if n.startswith(('LC6','LC10'))); t,ml=pla(pvm)   # misuse: front edge and both corners
row('both','Platform truss, stress (3D FE)',pvo,pvm,'MPa',T('cell maximum, misuse on the front edge or a front corner (E or W); the stick bears on its 8 feet and 2 bolts'),t,ml)
# stick bolts: M6 into the stick's threaded inserts, tension from the tipping moment about the feet
sb=pv['stick_bolt_N']; sbo=max(sb[n] for n in OPER); sbm=max(sb[n] for n in sb if n.startswith(('LC6','LC9','LC10')))
row('both','Stick bolt M6, tension',sbo,sbm,'N',T('worst of side 100 N at the grip top and the misuse cases; M6x{0} into the {1} mm inserts',fm.STICK_SCREW,fm.STICK_M6_DEPTH),T('M6 8.8 holds about 10 kN; the stick insert is the limit (not known)'),None)
# counterbore floors under M6 heads: the DIN 125 washer bears on the ring between the hole and the washer OD;
# the shank bears on the floor's depth only (the head's counterbore is clear). Preload is not counted: it is set
# by the tightening torque (README: 2 to 3 N m, about 1.7 to 2.5 kN, 21 to 31 MPa on the ring).
A_W=math.pi/4*(fm.WASHER6[0]**2-fm.BOLT6**2)
t,ml=pla(sbm/A_W)
row('both','Stick bolt, counterbore floor under the washer',sbo/A_W,sbm/A_W,'MPa',T('{0} mm floor, washer ring {1} mm2; punching shear {2} MPa at misuse',fm.STICK_CB[1],round(A_W),r1(sbm/(math.pi*fm.WASHER6[0]*fm.STICK_CB[1]))),t,ml)
xbk=[k for k in pv if k.endswith('x-brace bolts N')]
xbt=lambda ns,q: max(pv[k][n][q] for k in xbk for n in ns)
xo_t,xm_t=xbt(OPER+['LC4 side 40 N, to W'],'tension'),xbt([n for n in pv[pk] if n.startswith(('LC6','LC9','LC10'))],'tension')
xo_s,xm_s=xbt(OPER+['LC4 side 40 N, to W'],'shear'),xbt([n for n in pv[pk] if n.startswith(('LC6','LC9','LC10'))],'shear')
XF=fm.PL_T-fm.XB_CB[1]                                                     # counterbore floor in the side plate
xo,xm=max(xo_t/A_W,xo_s/(6*XF)),max(xm_t/A_W,xm_s/(6*XF)); t,ml=pla(xm)
row('both','X-brace M6 bolt, counterbore floor in the side plate',xo,xm,'MPa',T('{0} mm floor; bolt tension {1} / {2} N on the washer ring, shear {3} / {4} N on the shank (3D FE, worst bolt, side 100 N at the grip top and misuse)',r1(XF),round(xo_t),round(xm_t),round(xo_s),round(xm_s)),t,ml)
t,ml=pla(max(ver['fine'][k][MIS]['vm_max'] for k in ('pins','cap')))
hot=max((ver['fine'][k][MIS]['spots'][0] for k in ('pins','cap')),key=lambda q:q['vm'])
row('both','Side plate, hot spot (FE, 0.5 mm mesh)',max(ver['fine'][k]['LC5 hand resting 60 N down']['vm_max'] for k in ('pins','cap')),hot['vm'],'MPa',
    T('compression at the inner corner ({0}, {1}); member stress (99.8th percentile): {2} MPa',round(hot['at'][0]),round(hot['at'][1]),r1(max(A[MIS]['vm_p998'],B[MIS]['vm_p998']))),t,ml)

# --- events outside the design cases (pins carry unless noted) ---
def check(name,val,unit,basis,margin,m=None): row('check',name,None,val,unit,basis,margin,m)
t,ml=steel(pin_bend(2*plu6)); check('One pin engaged, 300 N misuse: pin bending',pin_bend(2*plu6),'MPa',T('one plunger carries both sides: {0} N',round(2*plu6)),t,ml)
n9='LC9 side 100 N at the grip top'; t,ml=steel(pin_bend(A[n9]['plunger_N']))
check('Side push 100 N at the grip top: pin bending',pin_bend(A[n9]['plunger_N']),'MPa',T('pin {0} N, pivot {1} N (upper limit: rigid platform)',round(A[n9]['plunger_N']),round(A[n9]['pivot_N'])),t,ml)
n10='LC10 misuse 300 N on a front corner'
check('300 N on a front corner: pivot bearing',A[n10]['pivot_N'],'N',T('one 608 takes most of it; with the cap as load path: {0} N',round(B[n10]['pivot_N'])),T('{0}x vs C0',r1(mat.C0_608/A[n10]['pivot_N'])),mat.C0_608/A[n10]['pivot_N'])
t,ml=steel(pin_bend(A[n10]['plunger_N'])); check('300 N on a front corner: pin bending',pin_bend(A[n10]['plunger_N']),'MPa',T('pin {0} N; with the cap as load path the cap leg has {1} N',round(A[n10]['plunger_N']),round(B[n10]['cap_N'])),t,ml)
n8='LC8 lift 60 N up at the grip'; t,ml=steel(pin_bend(A[n8]['plunger_N']))
check('Lift 60 N at the grip: pin bending',pin_bend(A[n8]['plunger_N']),'MPa',T('the cap cannot help: the pins hold alone, {0} N each',round(A[n8]['plunger_N'])),t,ml)
n12='LC12 folded, knee 100 N from the side'; t,ml=steel(pin_bend(F_[n12]['plunger_N']))
check('Folded, knee 100 N from the side: pin bending',pin_bend(F_[n12]['plunger_N']),'MPa',T('pin {0} N in the plain folded hole ({1} MPa on PLA); weight alone: {2} N',round(F_[n12]['plunger_N']),round(pb(F_[n12]['plunger_N'])),round(F_['LC11 folded, weight only']['plunger_N'])),t,ml)
Mw=pivot_moment(['LC1 weight only']); rel=[cap.release_push(Mw,u) for u in mat.MU_PAD]
check('Pins out, cap shut: push on the cap that lets the frame fall',rel[0],'N',T('the hook can hold the frame without the pins; {0} N at the higher friction. Lift the cap before you pull the knobs',round(rel[1])),T('-'))

# pin play: M6 rod (5.79 to 5.97 mm) in the hanger guide; a guide printed 6.1 is drilled to 6.0
GUIDE=getattr(fm,'PIN_GUIDE',6.7); GUIDE=6.0 if GUIDE<=6.15 else GUIDE
from loads import GRIP_HAND
GL=math.hypot(GRIP_HAND[0]-fm.P[0],GRIP_HAND[2]-fm.P[1])/fm.Q_R              # grip movement per mm at the pin
play=dict(clearance=[round(GUIDE-5.97,2),round(GUIDE-5.79,2)],grip=[round((GUIDE-5.97)*GL,2),round((GUIDE-5.79)*GL,2)])
out=dict(rows=rows,hanger=hang,
         cap=dict(rest_deg=cap.rest()['angle'],mu_required=mu,mu_required_misuse=mu6,mu_thicker_1mm=mu_at(1.0),mu_thinner_1mm=mu_at(-1.0),rest_kind=cap.rest()['kind'],mu_available=list(mat.MU_PAD),
                  springs=ver['springs'],share_60N={k:[o['cap_share'] for o in v if o['case'].startswith('LC5')][0] for k,v in ver['res_both'].items()},release_push_N=rel),
         screws=dict(oper=st,misuse=st6,pullout=list(mat.INSERT_PULLOUT)),pin=dict(lever=LEV,engagement=ENG,play=play))
json.dump(out,open('hand_calcs.json','w'),indent=1,default=float)
print('\nJOINTS AND PARTS (normal use max / 300 N misuse)')
for p,title in (('pins','pins carry'),('cap','cap carries'),('both','both paths'),('check','other events (value at the event)')):
    print(' '+title)
    for r in rows:
        f='%.2f' if r['unit']=='' else '%.1f'
        if r['path']==p: print('  %-58s %8s %8s %-4s %s | %s'%(r['name'],'' if r['oper'] is None else f%r['oper'],f%r['misuse'],r['unit'],txt(r['margin']),txt(r['basis'])))
print(' pin play: %.2f to %.2f mm in the guide, %.1f to %.1f mm at the grip'%(*play['clearance'],*play['grip']))
