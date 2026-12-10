import numpy as np, sys
sys.path.insert(0,'.'); sys.path.insert(0,'..')
import foldmount as fm
from loads import *
YP=fm.Y_IN+fm.PL_T/2      # plate mid-plane 51
B=np.mean(np.array(fm.PL_HOLES),axis=0)
def plate_loads(names, side=+1):
    """In-plane (Fx, Fz, My about B) the platform puts into the plate at Y=side*YP."""
    F,M=resultant(combine(names),(B[0],0,B[1]))
    # split: equal share of Fx,Fz,My plus differential from Mz and Mx
    fx=F[0]/2 + side*(-M[2])/(2*YP)*0.5*2/2   # Mz = sum(y_i*(-Fx_i)) -> Fx_R-Fx_L = -Mz/YP
    fx=F[0]/2 - side*M[2]/(2*YP)
    fz=F[2]/2 + side*M[0]/(2*YP)
    my=M[1]/2
    return fx,fz,my
def bolt_forces(fx,fz,my):
    """Bolt group (fm.PL_HOLES): equal share of (fx, fz) plus the moment my about B, split in
    proportion to each bolt's distance from B (rigid platform, elastic bolts)."""
    h=np.array(fm.PL_HOLES); r=h-B; J=(r**2).sum()
    # force (r_z, -r_x)*k at r gives moment r_z*F_x - r_x*F_z = k*|r|^2 about Y
    return [(fx/len(h)+my*ri[1]/J, fz/len(h)-my*ri[0]/J) for ri in r]
if __name__=='__main__':
    for n in CASES:
        names=[n] if n.startswith('LC1') else ['LC1 weight only',n]
        for sd in (+1,-1):
            fx,fz,my=plate_loads(names,sd)
            print(f"{n:32s} side {sd:+d}: Fx {fx:7.1f} Fz {fz:7.1f} My {my/1000:6.2f} Nm  bolts {np.round(bolt_forces(fx,fz,my),1).tolist()}")
