"""The cap as a load path ("path B").

A downward load turns the frame about the pivot P, so the cap hinge H goes down. The cap hangs
on H and its TPU pad sits on the tabletop. With no friction the table reaction opens the cap
(the first design note). With friction under the pad the cap is a hook that locks itself:
it is a two-force link between H and the contact point C, and it stays shut as long as the
contact force stays inside the friction cone. The plungers then get little or no load.

This module gives: the rest position of the cap on the table, the friction coefficient the
hook needs, the link direction for the FE, the forces in the cap parts, and the stiffness of
the cap path (for the load share with the plunger pins). Units N, mm, MPa. 2D, in the X-Z plane."""
import numpy as np, sys, os, math, trimesh
import shapely.geometry as sg, shapely.affinity as sa
from shapely.ops import nearest_points
from functools import lru_cache
from scipy.linalg import solveh_banded
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE); sys.path.insert(0, os.path.join(HERE, '..'))
import foldmount as fm
import materials as mat

P, H = np.array(fm.P, float), np.array(fm.H, float)
CAP_CLOSED = -3.5                       # deg: the closed stop (lug on the plate), see check.py


@lru_cache(maxsize=None)
def pad():
    """The TPU pad in the cap's frame (cap angle 0): x range of its body, width in Y, thickness.
    From the CAD. Under load the pad is pushed against the roof of its chamber."""
    p = fm.PAD
    return dict(x0=p['x0'] + p['lip'] + p['gap'], x1=p['x1'] - p['lip'] - p['gap'], w=2*(p['w'] - p['lip'] - p['gap']),
                t=fm.tpu_pad(True).val().BoundingBox().zlen)


def _xz_section(solid, y=0.0):
    """Section of a CadQuery solid with the plane y = const: a shapely polygon in (x, z)."""
    v, f = solid.val().tessellate(0.02)
    m = trimesh.Trimesh([(q.x, q.y, q.z) for q in v], f)
    out = sg.Polygon()
    for loop in m.section(plane_origin=[0, y, 0], plane_normal=[0, 1, 0]).discrete:
        out = out.symmetric_difference(sg.Polygon(np.asarray(loop)[:, [0, 2]]).buffer(0))     # loops inside loops are holes
    return out.simplify(1e-6)                               # drop the collinear points of the mesh


@lru_cache(maxsize=None)
def sections():
    """X-Z sections of the cap at cap angle 0, from the CAD: the TPU pad (pushed against the roof
    of its chamber) and the printed cap (bridge at y = 0 and the leg profile)."""
    p = fm.PAD; tpu = _xz_section(fm.tpu_pad(True))
    roof = getattr(fm, 'CAP_Z0', 0.0) + p['lip_t'] + p['chamber']        # CAP_Z0: underside of the cap bridge above the tabletop
    return sa.translate(tpu, 0, roof - tpu.bounds[3]), _xz_section(fm.cap_bridge()).union(fm.cap_leg_profile())


def table(dt=0.0):
    """Tabletop section, dt mm thicker than nominal (the mount hangs from the underside, so the
    top face moves up). fm.table_section() if the CAD has one (live edge), else a square edge at x = 0."""
    t = fm.table_section() if hasattr(fm, 'table_section') else sg.box(-420, fm.UNDER, 0, 0)
    xb = max(x for x, z in t.exterior.coords if abs(z - fm.UNDER) < 1e-6)
    t = sa.translate(t, 0, dt)
    return t.union(sg.box(-420, fm.UNDER, xb, fm.UNDER + dt + 0.01)) if dt > 0 else t


def _turn(g, deg):
    """The cap section g after the cap opens by deg about H (top moves forward)."""
    return sa.rotate(g, -deg, origin=tuple(H))


def _faces(poly, pt, tol=2e-3):
    """Boundary segments of poly that pass through pt, as (unit direction away from pt, length left in that direction)."""
    out = []; q = np.array([pt.x, pt.y])
    for g in getattr(poly, 'geoms', [poly]):
        for ring in (g.exterior, *g.interiors):
            c = np.asarray(ring.coords)
            for p0, p1 in zip(c[:-1], c[1:]):
                L = np.linalg.norm(p1 - p0)
                if L > 1e-6 and sg.LineString([p0, p1]).distance(pt) < tol:
                    for end in (p0, p1):
                        left = np.linalg.norm(end - q)
                        if left > tol: out.append(((end - q)/left, left))
    return out


def rest(dt=0.0):
    """Where the cap rests on the table (the spring closes it until something touches).
    dt = height of the tabletop's top face above nominal. Returns
      angle  cap angle (deg, + = open)
      kind   'edge'   a corner of the table presses into a face of the pad
             'corner' a corner of the pad sits on a face of the table
             'pla'    the printed cap (legs or bridge) touches the table before the pad does
             'none'   nothing touches at the closed stop
      C, n   contact point and unit normal (from the table into the cap); None for 'pla' and 'none',
             where the hook carries nothing until the frame has come down by gap
      tilt   wedge angle between the pad face and the table face at the contact (deg)
      t      thickness of the TPU at the contact
      spread, room   unit vector along which the contact grows under load, and the length it has."""
    tpu, pla = sections(); tb = table(dt)
    hit = lambda a: any(_turn(g, a).intersection(tb).area > 1e-4 for g in (tpu, pla))
    if not hit(CAP_CLOSED):
        return dict(angle=CAP_CLOSED, C=None, n=None, kind='none', gap=float(_turn(tpu, CAP_CLOSED).distance(tb)))
    lo, hi = CAP_CLOSED, 30.0
    for _ in range(50):
        mid = (lo + hi)/2
        lo, hi = (mid, hi) if hit(mid) else (lo, mid)
    ang = hi; tr = _turn(tpu, ang + 0.02)                   # just clear of the table, so that the nearest points are the contact
    if _turn(pla, ang + 0.02).distance(tb) < tr.distance(tb) - 1e-6:
        return dict(angle=ang, C=None, n=None, kind='pla', gap=float(tr.distance(tb)))
    cp, ct = nearest_points(tr, tb); fp, ft = _faces(tr, cp), _faces(tb, ct)
    acute = lambda u, v: math.degrees(math.asin(min(1.0, abs(u[0]*v[1] - u[1]*v[0]))))
    tilt, up, ut = min(((acute(u[0], v[0]), u, v) for u in fp for v in ft), key=lambda q: q[0])   # the two faces that nearly lie on each other
    on_pad_face = len(fp) == 2 and abs(fp[0][0] @ fp[1][0] + 1) < 1e-6          # the contact is inside a straight pad face
    kind, face, (spread, room) = ('edge', up, ut) if on_pad_face else ('corner', ut, up)
    if kind == 'edge': room = min(room, max(l for d, l in fp if d @ spread > 0))
    n = np.array([-face[0][1], face[0][0]]); n = n if n @ (np.array(tr.centroid.coords[0]) - np.array([ct.x, ct.y])) > 0 else -n
    x = cp.x + 0.05*spread[0]; t = tr.intersection(sg.LineString([(x, -60), (x, 60)])).length
    return dict(angle=ang, C=np.array([ct.x, ct.y]), n=n, kind=kind, tilt=tilt, t=float(t) or pad()['t'], spread=spread, room=float(room))


def pad_contact(F, r, e_tpu=None):
    """Wedge contact under the cap force F: the two faces at the contact close like a wedge as
    the pad is squeezed. Returns indentation, contact width, peak pressure and the secant
    stiffness F / indentation."""
    E = e_tpu or float(np.mean(mat.E_TPU)); tan = max(math.tan(math.radians(r['tilt'])), 1e-3)
    d = math.sqrt(2*F*r['t']*tan/(E*pad()['w']))            # F = E w d^2 / (2 t tan)
    width = min(d/tan, r['room'])
    return dict(d=d, width=width, p_max=E*d/r['t'], k=F/d if d > 0 else float('inf'))


def link(dt=0.0, F=0.0):
    """Contact point C and unit direction e (H -> C) of the cap link. Under a force F the
    centre of the pad pressure moves from the first contact by a third of the contact width."""
    r = rest(dt)
    if r['C'] is None:
        return r, None, None
    C = r['C'].copy()
    if F > 0:
        C = C + r['spread']*pad_contact(F, r)['width']/3
    e = (C - H)/np.linalg.norm(C - H)
    return r, C, e


def mu_required(dt=0.0, F=0.0):
    """Friction coefficient under the pad that keeps the hook shut (two-force link through H)."""
    r, C, e = link(dt, F)
    if e is None:
        return float('nan')
    n = r['n']; return float(abs(e[0]*n[1] - e[1]*n[0])/(e @ n))


def arm(e):
    """Lever of the cap force about the pivot P (the force acts at H along e)."""
    d = H - P; return float(d[0]*e[1] - d[1]*e[0])


def cap_force(M, dt=0.0):
    """Total cap force (both legs) that carries the pivot moment M (N mm, front-down)."""
    r, C, e = link(dt)
    F = M/arm(e)
    r, C, e = link(dt, max(F, 0.0))                         # with the pressure centre moved back
    return M/arm(e), e, C, r


def printed_bar(b, t, e_infill=None):
    """EA and EI (bending in the print plane) of a bar printed flat: width b in the plane,
    thickness t along the print axis. Walls at both edges, skins top and bottom, infill inside."""
    Ei = e_infill or mat.E_INFILL[1]; w, s = mat.WALL_T, mat.SKIN_T
    bi = max(b - 2*w, 0.0); core = (2*s*mat.E_WALL + (t - 2*s)*Ei)/t if t > 2*s else mat.E_WALL
    EA = mat.E_WALL*(b - bi)*t + core*bi*t
    EI = mat.E_WALL*t*(b**3 - bi**3)/12 + core*t*bi**3/12
    return EA, EI


def _key(V, xc):
    """V key between leg and bridge end (if the CAD has one): linear pressure for a vertical force V at x = xc.
    Returns the peak pressure on the 45 deg faces, the bending moment in the leg's top arm at the rear edge of the
    leg, and the tension that the wedge puts into each of the two M3 screws (no friction on the faces)."""
    k = fm.KEY; L = k['x1'] - k['x0']; xm = (k['x0'] + k['x1'])/2
    ecc = min(max(xc - xm, -L/2 + 0.5), L/2 - 0.5)
    x = np.linspace(k['x0'], k['x1'], 601)
    if abs(ecc) <= L/6:                                     # whole length in contact
        q = V/L*(1 + 12*ecc*(x - xm)/L**2)
    else:                                                   # one end lifts: triangle, 3 x the distance to the near end
        a = 3*(L/2 - abs(ecc)); d = (x - k['x0']) if ecc < 0 else (k['x1'] - x)
        q = np.clip(2*V/a*(1 - d/a), 0, None)
    lever = np.clip(fm.UP_X[0] - x, 0, None)
    return q.max()/k['h'], float(np.sum(q*lever)*(x[1] - x[0])), V/2


def parts(F, e, C, r, e_tpu=None):
    """Forces and stresses in the cap parts for a total cap force F (both legs) along e."""
    Fs = F/2                                                # per leg
    xr, xf = fm.BR_X                                        # M3 screws leg -> bridge end (rear, front)
    key = hasattr(fm, 'KEY')
    if key:                                                 # the key carries the vertical part, the screws clamp
        p_key, M_arm, T = _key(Fs*abs(e[1]), C[0])
        Vf = Vr = 0.0
    else:
        Vf = Fs*e[1]*(C[0] - xr)/(xf - xr); Vr = Fs*e[1] - Vf   # vertical share of the two screws
        p_key, M_arm, T = 0.0, Vr*(fm.UP_X[0] - xr), 0.0    # the rear screw hangs on a cantilever behind the leg
    Sf = math.hypot(Vf, Fs*e[0]/2); Sr = math.hypot(Vr, Fs*e[0]/2)
    S = max(Sf, Sr)
    gap_end = 0.3                                           # bridge end to leg face
    p_mean = S/(fm.INS3_D*fm.INS3_L)                        # insert on its seat in the bridge end
    p_peak = p_mean*(4 + 6*gap_end/fm.INS3_L)               # short pin loaded at its end: triangular pressure
    # leg: tension plus bending, because the force line runs from H to C and the leg is straight
    b = fm.UP_X[1] - fm.UP_X[0]; t = fm.CAPLEG_T; xc = (fm.UP_X[0] + fm.UP_X[1])/2
    EA, EI = printed_bar(b, t)
    off = abs(xc - C[0])*abs(e[1])                          # offset of the force line at the top of the leg
    s_leg = Fs*mat.E_WALL/EA + Fs*off*(b/2)*mat.E_WALL/EI
    EAa, EIa = printed_bar(fm.CAP_TOP, t)                   # top arm of the leg
    s_arm = M_arm*(fm.CAP_TOP/2)*mat.E_WALL/EIa
    bp = bridge_on_pad(F, r, e_tpu)
    return dict(leg_N=Fs, key=key, key_pressure=p_key, screw_tension_N=T, arm_lever=M_arm/max(Fs*abs(e[1]), 1e-9),
                screw_front_N=Sf, screw_rear_N=Sr, screw_shear=S/mat.M3_AS, insert_mean=p_mean, insert_peak=p_peak,
                leg_stress=s_leg, arm_stress=s_arm, pad_pressure=bp['p_max'], edge_line_load=bp['line_max'])


def bridge_on_pad(F, r, e_tpu=None, e_infill=None):
    """The cap bridge is a beam across Y, held at its ends by the legs. The pad between the
    bridge and the table edge is a row of springs (wedge contact: line force = c * squeeze^2).
    A stiff pad under a bending bridge moves the load toward the legs. Returns the travel of the
    bridge ends toward the table for a total force F, and the largest pad pressure."""
    pd = pad(); E = e_tpu or float(np.mean(mat.E_TPU)); Ei = e_infill or mat.E_INFILL[1]
    tan = max(math.tan(math.radians(r['tilt'])), 1e-3); c = E/(2*r['t']*tan)
    p = fm.PAD; tb = fm.CAP_TOP - p['lip_t'] - p['chamber']             # section above the pad chamber
    bx = fm.UP_X[1] + 45.0; bi, ti = bx - 2*mat.WALL_T, tb - 2*mat.SKIN_T
    EI = mat.E_WALL*(bx*tb**3 - bi*ti**3)/12 + Ei*bi*ti**3/12
    span = 2*(fm.Y_KN0 - 0.3); n = 121; y = np.linspace(-span/2, span/2, n)[1:-1]; h = span/(n - 1)
    on = np.abs(y) <= pd['w']/2
    D2 = (np.diag(np.full(n - 2, -2.0)) + np.diag(np.ones(n - 3), 1) + np.diag(np.ones(n - 3), -1))/h**2
    A = EI*D2@D2                                                         # simply supported ends
    ab = np.array([np.r_[0, 0, np.diag(A, 2)], np.r_[0, np.diag(A, 1)], np.diag(A)])      # upper band form

    def force(delta):
        w = np.zeros(n - 2)
        for _ in range(80):
            d = np.clip(delta - w, 0, None)*on; k = c*d                  # secant spring per length
            b = ab.copy(); b[2] += k
            wn = solveh_banded(b, k*delta)
            if np.abs(wn - w).max() < 1e-7: break
            w = 0.5*(w + wn)
        d = np.clip(delta - w, 0, None)*on
        return (c*d*d).sum()*h, E*d.max()/r['t'], c*d.max()**2
    lo, hi = 0.0, 5.0
    for _ in range(40):
        mid = (lo + hi)/2
        lo, hi = (mid, hi) if force(mid)[0] < F else (lo, mid)
    f, pmax, line = force(hi)
    return dict(travel=hi, p_max=pmax, line_max=line)


def stiffness(F, e, C, r, e_tpu=None, e_infill=None):
    """Stiffness of the cap path along e at H (both legs, N/mm): pad with bridge bending, leg
    stretch and bending, the rear arm. Secant value at the force F."""
    comp = {'pad + bridge': bridge_on_pad(F, r, e_tpu, e_infill)['travel']/F}
    # legs: energy of bending (offset grows linearly from H to the top) plus stretch; two legs in parallel
    b = fm.UP_X[1] - fm.UP_X[0]; EA, EI = printed_bar(b, fm.CAPLEG_T, e_infill)
    Ll = abs(C[1] - H[1]); off = abs((fm.UP_X[0] + fm.UP_X[1])/2 - C[0])
    comp['legs'] = (off**2*Ll/3/EI + Ll/EA)/2
    xr, xf = fm.BR_X; _, EIa = printed_bar(fm.CAP_TOP, fm.CAPLEG_T, e_infill)
    if hasattr(fm, 'KEY'):                                  # the key puts the force on the arm at C
        fr, la = 1.0, max(fm.UP_X[0] - C[0], 0.0)
    else:                                                   # share of the rear screw, and its lever to C
        fr, la = (xf - C[0])/(xf - xr), fm.UP_X[0] - xr
    comp['arm'] = fr*fr*la**3/(3*EIa)/2
    return 1/sum(comp.values()), {k: 1/v for k, v in comp.items() if v > 0}


def bushing_stiffness(e_tpu=None, confine=1.5):
    """Radial stiffness of one plunger pin in its TPU bushing (N/mm): a layer of TPU, as thick
    as the bushing wall, under the pin's projected area. confine = 1.2 to 1.8 for the part that
    cannot bulge (shape factor about 0.6)."""
    E = e_tpu or float(np.mean(mat.E_TPU))
    Lc = getattr(fm, 'PIN_ENG', 6.0) - getattr(fm, 'PIN_CONE', 1.5); tb = (fm.BUSH_OD - fm.BUSH_ID)/2
    return confine*E*fm.BUSH_ID*Lc/tb


def share_range():
    """(low, nominal, high) sets of spring stiffness for the FE with both paths active:
    low = the cap gets least (stiff bushing, soft cap), high = the cap gets most."""
    F0 = 150.0; r, C, e = link(0.0, F0)
    kc = {'low': stiffness(F0, e, C, r, mat.E_TPU[0], mat.E_INFILL[0])[0],
          'nominal': stiffness(F0, e, C, r)[0],
          'high': stiffness(F0, e, C, r, mat.E_TPU[1], mat.E_INFILL[1])[0]}
    kp = {'low': bushing_stiffness(mat.E_TPU[1], 1.8), 'nominal': bushing_stiffness(), 'high': bushing_stiffness(mat.E_TPU[0], 1.2)}
    return {k: dict(k_cap=kc[k], k_pin=kp[k]) for k in kc}


def release_push(M_weight, mu):
    """With the pins out the frame can hang on the hook. Forward push on the cap bridge that
    makes the pad slide and lets the frame go (N), for a friction coefficient mu."""
    F, e, C, r = cap_force(M_weight)
    n = r['n']; t = np.array([n[1], -n[0]])                 # along the pad face, forward
    N = F*(e @ n); T = abs(F*(e @ t))
    return max(mu*N - T, 0.0)/abs(t[0])


if __name__ == '__main__':
    for dt in (-2.0, -1.5, -1.0, -0.5, 0.0, 0.5, 1.0):
        r = rest(dt)
        if r['C'] is None:
            print('tabletop %4.1f mm: the pad does not touch (%.2f mm above the table); the cap is at %.2f deg on %s'
                  % (fm.TOP_T + dt, r['gap'], r['angle'], 'its printed legs or bridge' if r['kind'] == 'pla' else 'its closed stop')); continue
        print('tabletop %4.1f mm: cap at %5.2f deg, %-6s contact at x %6.1f, wedge %.2f deg, friction needed %.2f (%.2f at misuse)'
              % (fm.TOP_T + dt, r['angle'], r['kind'], r['C'][0], r['tilt'], mu_required(dt), mu_required(dt, 920.0)))
    for k, v in share_range().items():
        print('  %-8s cap path %.0f N/mm (both legs)   bushing %.0f N/mm per pin' % (k, v['k_cap'], v['k_pin']))
    F, e, C, r = cap_force(17250.0); print('60 N hand: cap force %.0f N, parts' % F, {k: round(float(v), 1) for k, v in parts(F, e, C, r).items()})
    k, comp = stiffness(F, e, C, r); print('   stiffness %.0f N/mm:' % k, {q: round(float(v)) for q, v in comp.items()})
