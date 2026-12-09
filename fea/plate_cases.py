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
    h=np.array(fm.PL_HOLES); d=h[1]-h[0]; L=np.linalg.norm(d); n=np.array([-d[1],d[0]])/L
    # couple: forces +-c*n at the two bolts with moment my (about Y, sign: M_y = z*Fx - x*Fz)
    # moment of pair about B: sum (r x F)_y = r_z F_x - r_x F_z
    r0=h[0]-B; r1=h[1]-B
    def my_of(c): f0=-c*n; f1=c*n; return (r0[1]*f0[0]-r0[0]*f0[1])+(r1[1]*f1[0]-r1[0]*f1[1])
    c=my/my_of(1.0)
    return [(fx/2-c*n[0], fz/2-c*n[1]), (fx/2+c*n[0], fz/2+c*n[1])]
if __name__=='__main__':
    for n in CASES:
        names=[n] if n.startswith('LC1') else ['LC1 weight only',n]
        for sd in (+1,-1):
            fx,fz,my=plate_loads(names,sd)
            print(f"{n:32s} side {sd:+d}: Fx {fx:7.1f} Fz {fz:7.1f} My {my/1000:6.2f} Nm  bolts {np.round(bolt_forces(fx,fz,my),1).tolist()}")
