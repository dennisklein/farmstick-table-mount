"""2D plane-stress FE of the hanger (1 mm grid): loaded at the pivot P and the plunger K by the
side plate. Two support models bound the real one:
  bolts only   held at the two M6 bolts to the bridge cheek, no contact (soft, conservative:
               hand_calcs.py takes the stress and the bolt forces from it)
  contact      also held where the top face presses against the bridge (z) and where the front
               face rests against the plank (x), as if bonded there (stiff)
budget.py gives the hanger's part of the grip movement as the range between the two."""
import numpy as np, sys, json, os
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE); sys.path.insert(0, os.path.join(HERE, '..'))
import foldmount as fm, materials as mat
from fe2d import Grid, Solver, stresses
from matplotlib.path import Path
import shapely.geometry as sg
from scipy.ndimage import distance_transform_edt

prof = json.load(open(fm.HANGER_FILE)); shp = sg.Polygon(prof['exterior'], prof['holes'])
h = 1.0; X0, X1, Z0, Z1 = -172, -73, -190, -40
g = Grid(X0, Z0, h, int(round((X1 - X0)/h)), int(round((Z1 - Z0)/h)))
pts = np.c_[g.cx, g.cz]; m = Path(np.array(shp.exterior.coords)).contains_points(pts)
for i in shp.interiors: m &= ~Path(np.array(i.coords)).contains_points(pts)
for c in [fm.P, fm.K] + fm.BRIDGE_BOLTS: m &= np.hypot(g.cx - c[0], g.cz - c[1]) > 3.3
d = distance_transform_edt(m.reshape(g.nx, g.nz)).ravel()*h
CORE = mat.E_WALL if getattr(fm, 'HANGER_INFILL', 0.4) >= 0.99 else mat.core_modulus(fm.KN_T)   # a hanger printed solid has no soft core
E = np.where(m, np.where(d <= mat.WALL_T, mat.E_WALL, CORE), 1e-3)
pins = [dict(c=tuple(fm.P), r=(2.9, 4.3), fix=None), dict(c=tuple(fm.K), r=(2.9, 4.3), fix=None)] + [dict(c=tuple(b), r=(2.9, 4.3), fix='xz') for b in fm.BRIDGE_BOLTS]
top, front = np.array(shp.exterior.coords)[:, 1].max(), np.array(shp.exterior.coords)[:, 0].max()
_n = np.arange(g.nn)
HOLD = np.r_[2*_n[(abs(g.nzp - round(top)) < 0.01)] + 1,                                   # top face against the bridge: z
             2*_n[(abs(g.nxp - np.floor(front)) < 0.01) & (g.nzp >= fm.PLANK_BOTTOM) & (g.nzp <= top)]]  # front face against the plank: x
S = Solver(g, E, fm.KN_T, pins); S_CONTACT = Solver(g, E, fm.KN_T, pins, hold=HOLD); nd = 2*g.nn
P = np.array(fm.P, float); K = np.array(fm.K, float)
TK = (K - P)/np.linalg.norm(K - P); TK = np.array([-TK[1], TK[0]])       # the direction the plunger holds


def response(fp, fk=(0.0, 0.0), contact=False):
    """Forces on the hanger at P and K (N). Returns the stress (99.8th percentile and element
    maximum), the two bolt forces and the movement of the pin centres at P and K."""
    U, reac = (S_CONTACT if contact else S)([(0, *fp), (1, *fk)]); vm = stresses(g, E, U)[m]
    return dict(vm_p998=float(np.percentile(vm, 99.8)), vm_max=float(vm.max()), bolts=[float(np.linalg.norm(reac[i])) for i in (2, 3)],
                uP=U[nd:nd + 2].tolist(), uK=U[nd + 2:nd + 4].tolist())


def plate_motion(r):
    """Rigid motion of the side plate that the hanger's give causes: movement at P and the
    rotation about P (+ = front down). The plate follows P, and K along TK."""
    uP = np.array(r['uP']); return uP, float(-(np.array(r['uK']) - uP) @ TK/fm.Q_R)
