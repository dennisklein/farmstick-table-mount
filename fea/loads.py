"""Load cases. World: X forward, Y side, Z up (mm, N). Origin: top front edge of tabletop.
CASES are the design cases (also used by the optimisations). CHECKS are events that the design
cases do not cover; the verification reports them, the optimisations do not use them."""
import numpy as np, sys, os, json
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..')); import foldmount as fm
_XS=fm.STICK_XC                                     # stick centre (measured base, foldmount.py)
GRIP_HAND=(_XS,0,-55); GRIP_TOP=(_XS,0,-12); STICK_CG=(_XS,0,-195)
# moving unit (plates, platform, brace, cap, bearings, bolts): mass and centre of gravity from the CAD
_MP=json.load(open(os.path.join(HERE,'mass_props.json')))['moving']
FRAME_CG=(_MP['cg'][0],0,_MP['cg'][1])
W_STICK=0.85*9.81; W_FRAME=_MP['mass_kg']*9.81      # FarmStick: 850 g (weighed by the user)
FRONT=(fm.PLAT_X[1],0,-240)                         # front edge of the platform
CASES={
 'LC1 weight only':            [((0,0,-W_STICK),STICK_CG),((0,0,-W_FRAME),FRAME_CG)],
 'LC2 push forward 40 N':      [((40,0,0),GRIP_HAND)],
 'LC3 pull back 40 N':         [((-40,0,0),GRIP_HAND)],
 'LC4 side 40 N':              [((0,40,0),GRIP_HAND)],
 'LC5 hand resting 60 N down': [((0,0,-60),GRIP_TOP)],
 'LC6 misuse 300 N on front edge':[((0,0,-300),FRONT)],
}
OPER=['LC1 weight only','LC2 push forward 40 N','LC3 pull back 40 N','LC4 side 40 N','LC5 hand resting 60 N down']
CHECKS={
 'LC7 hand 60 N down, 80 mm off centre': [((0,0,-60),(_XS,80,-12))],
 'LC8 lift 60 N up at the grip':         [((0,0,60),GRIP_HAND)],
 'LC9 side 100 N at the grip top':       [((0,100,0),GRIP_TOP)],
 'LC10 misuse 300 N on a front corner':  [((0,0,-300),(fm.PLAT_X[1],fm.PLAT_YW,-240))],
}
# folded 140 deg under the desk: the loads are given in the plate's own (deployed) frame, so the
# same plate model serves; the pin then sits in the folded hole Q. Weight is included.
def _fold_force(f):
    a=np.radians(-fm.FOLD); c,s=np.cos(a),np.sin(a)
    return (f[0]*c+f[2]*s, f[1], -f[0]*s+f[2]*c)
_W=[((0,0,-W_STICK),STICK_CG),((0,0,-W_FRAME),FRAME_CG)]
_WF=[(_fold_force(f),p) for f,p in _W]              # gravity, seen from the folded plate
FOLDED={
 'LC11 folded, weight only':              _WF,
 'LC12 folded, knee 100 N from the side': _WF+[((0,100,0),GRIP_HAND)],
}
ALL={**CASES,**CHECKS,**FOLDED}
MISUSE=('LC6','LC10')
def is_misuse(name): return name.startswith(MISUSE)
def with_weight(name): return [name] if name.startswith('LC1 ') or name in FOLDED else ['LC1 weight only',name]
def combine(names):
    out=[]
    for n in names: out+=ALL[n]
    return out
def resultant(loads, about):
    F=np.zeros(3); M=np.zeros(3)
    for f,p in loads:
        f=np.array(f,float); r=np.array(p,float)-np.array(about,float); F+=f; M+=np.cross(r,f)
    return F,M
def pivot_moment(names):
    """Moment about the pivot axis that turns the front of the frame down (N mm, + = down)."""
    return float(resultant(combine(names),(fm.P[0],0,fm.P[1]))[1][1])
