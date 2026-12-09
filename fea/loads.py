"""Load cases. World: X forward, Y side, Z up (mm, N). Origin: top front edge of tabletop."""
import numpy as np, sys
sys.path.insert(0,'..'); import foldmount as fm
GRIP_HAND=(137.5,0,-55); GRIP_TOP=(137.5,0,-12); STICK_CG=(137.5,0,-195); PLAT_CG=(115,0,-250)
W_STICK=0.86*9.81; W_FRAME=0.45*9.81      # FarmStick 841-858 g; printed frame ~450 g
CASES={
 'LC1 weight only':            [((0,0,-W_STICK),STICK_CG),((0,0,-W_FRAME),PLAT_CG)],
 'LC2 push forward 40 N':      [((40,0,0),GRIP_HAND)],
 'LC3 pull back 40 N':         [((-40,0,0),GRIP_HAND)],
 'LC4 side 40 N':              [((0,40,0),GRIP_HAND)],
 'LC5 hand resting 60 N down': [((0,0,-60),GRIP_TOP)],
 'LC6 misuse 300 N on front edge':[((0,0,-300),(230,0,-240))],
}
OPER=['LC1 weight only','LC2 push forward 40 N','LC3 pull back 40 N','LC4 side 40 N','LC5 hand resting 60 N down']
def combine(names):
    out=[]
    for n in names: out+=CASES[n]
    return out
def resultant(loads, about):
    F=np.zeros(3); M=np.zeros(3)
    for f,p in loads:
        f=np.array(f,float); r=np.array(p,float)-np.array(about,float); F+=f; M+=np.cross(r,f)
    return F,M
