"""3D voxel FE of the moving frame: both side plates, the platform (plate + ribs) and a brace.
Parts touch only where they are bolted: their nodes are shared in a disc around each bolt on
the contact face; elsewhere they are free to separate (conservative).
Supports, per plate: the 608 at P is a pin (radial springs on one ring of the pocket wall,
mean axial position held, tilt free); the plunger pin holds K in the tangential direction;
the hinge tube ties the two plates axially at H. Loads come from the stick footprint on the
platform (RBE3 spread of force and moment), LC6 from the platform's front edge.
Grid h = 3 mm (4 cells through a 12 mm plate). Units N, mm, MPa."""
import numpy as np, scipy.sparse as sp, scipy.sparse.linalg as spl, sys, json, math, os
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__))); sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
import foldmount as fm
from loads import CASES, combine, resultant, GRIP_HAND
from matplotlib.path import Path
import shapely.geometry as sg

NU = 0.35
E_SKIN, E_CORE = 2200.0, 700.0          # printed PLA: perimeters / 40 % gyroid core (as in verify.py)
GP = np.array([-1, 1])/math.sqrt(3)
NODE_XI = np.array([[-1, -1, -1], [1, -1, -1], [1, 1, -1], [-1, 1, -1], [-1, -1, 1], [1, -1, 1], [1, 1, 1], [-1, 1, 1]], float)


def _dN(xi, eta, zeta):
    return np.array([[NODE_XI[a, 0]*(1 + eta*NODE_XI[a, 1])*(1 + zeta*NODE_XI[a, 2]),
                      NODE_XI[a, 1]*(1 + xi*NODE_XI[a, 0])*(1 + zeta*NODE_XI[a, 2]),
                      NODE_XI[a, 2]*(1 + xi*NODE_XI[a, 0])*(1 + eta*NODE_XI[a, 1])] for a in range(8)])/8


def _B(xi, eta, zeta, h):
    d = _dN(xi, eta, zeta)*2/h                       # d/dx = d/dxi * 2/h
    B = np.zeros((6, 24))
    for a in range(8):
        dx, dy, dz = d[a]
        B[:, 3*a:3*a + 3] = [[dx, 0, 0], [0, dy, 0], [0, 0, dz], [dy, dx, 0], [0, dz, dy], [dz, 0, dx]]
    return B


def _D(nu=NU):
    c = 1/((1 + nu)*(1 - 2*nu))
    D = c*np.array([[1 - nu, nu, nu, 0, 0, 0], [nu, 1 - nu, nu, 0, 0, 0], [nu, nu, 1 - nu, 0, 0, 0],
                    [0, 0, 0, (1 - 2*nu)/2, 0, 0], [0, 0, 0, 0, (1 - 2*nu)/2, 0], [0, 0, 0, 0, 0, (1 - 2*nu)/2]])
    return D


def ke_h8(h):
    """Stiffness of an h-cube for E = 1 (2x2x2 Gauss)."""
    D = _D(); K = np.zeros((24, 24)); w = (h/2)**3
    for a in GP:
        for b in GP:
            for c in GP:
                B = _B(a, b, c, h); K += B.T @ D @ B*w
    return K


class Grid:
    def __init__(s, h=3.0, x0=-150.0, x1=231.0, y0=-102.0, y1=102.0, z0=-291.0, z1=-111.0):
        s.h = h; s.o = np.array([x0, y0, z0])
        s.n = np.array([int(round((x1 - x0)/h)), int(round((y1 - y0)/h)), int(round((z1 - z0)/h))])
        ii, jj, kk = np.meshgrid(*[np.arange(m) for m in s.n], indexing='ij')
        s.ijk = np.c_[ii.ravel(), jj.ravel(), kk.ravel()]
        s.c = s.o + (s.ijk + 0.5)*h                          # cell centres

    def lat(s, i, j, k):                                     # lattice node index
        return (i*(s.n[1] + 1) + j)*(s.n[2] + 1) + k

    def node_xyz(s, L):
        k = L % (s.n[2] + 1); j = (L//(s.n[2] + 1)) % (s.n[1] + 1); i = L//((s.n[1] + 1)*(s.n[2] + 1))
        return s.o + np.c_[i, j, k]*s.h

    def corners(s, cells):
        i, j, k = cells.T
        off = [(0, 0, 0), (1, 0, 0), (1, 1, 0), (0, 1, 0), (0, 0, 1), (1, 0, 1), (1, 1, 1), (0, 1, 1)]
        return np.stack([s.lat(i + a, j + b, k + c) for a, b, c in off], 1)


def in_poly(poly, xz):
    m = Path(np.array(poly.exterior.coords)).contains_points(xz)
    for r in poly.interiors:
        m &= ~Path(np.array(r.coords)).contains_points(xz)
    return m


def plate_profile():
    d = json.load(open(fm.PROFILE_FILE))
    return sg.Polygon(d['exterior'], [h for h in d['holes'] if sg.Polygon(h).area > 120])


def frame_cells(g, plate=None):
    """Boolean masks (over g.c) of the side plates and the platform."""
    plate = plate or plate_profile()
    x, y, z = g.c.T; xz = np.c_[x, z]; ay = np.abs(y)
    inp = in_poly(plate, xz)
    dP = np.hypot(x - fm.P[0], z - fm.P[1]); dH = np.hypot(x - fm.H[0], z - fm.H[1]); dK = np.hypot(x - fm.K[0], z - fm.K[1])
    bore = (dP < 8) | (dH < 8) | (dK < fm.BUSH_OD/2) | (((dP < 11.1) | (dH < 11.1)) & (ay > fm.Y_POCKET))
    plates = inp & (ay > fm.Y_IN) & (ay < fm.Y_OUT) & ~bore
    zb, zt = fm.PLAT_TOP - 6, fm.PLAT_TOP
    rib_in = fm.Y_JOINT - fm.RIB_T
    top = (x > -10) & (x < 230) & (ay < 100) & (z > zb) & (z < zt) & ~((x < 41) & (ay > fm.Y_IN - 0.4) & (ay < fm.Y_OUT + 0.6))
    ribp = sg.Polygon([(-10, zb), (230, zb), (230, zb - 10), (55, -284), (-10, -284)])
    ribs = in_poly(ribp, xz) & (ay > rib_in) & (ay < fm.Y_JOINT)
    edge = (x > fm.SKIRT_X0) & (x < 230) & (ay > 92) & (ay < 100) & (z > zb - 12) & (z < zb)
    cross = ((np.abs(x - 95) < 4) | (np.abs(x - 175) < 4) | ((x > 222) & (x < 230))) & (ay < 100) & (z > zb - 10) & (z < zb)
    platform = top | ribs | edge | cross
    return plates, platform


class Model:
    """parts: dict name -> boolean cell mask. bonds: list of (part_a, part_b, [(x, z)...], r): nodes on the
    contact planes |y| = Y_IN within r of a bolt are shared. Plates must be the first part."""
    def __init__(s, g, parts, bonds, E_scale=None):
        s.g = g; s.parts = parts; h = g.h
        names = list(parts)
        cells, pid = [], []
        for i, n in enumerate(names):
            idx = np.where(parts[n])[0]; cells.append(idx); pid.append(np.full(len(idx), i))
        s.cell = np.concatenate(cells); s.pid = np.concatenate(pid); s.names = names
        cor = g.corners(g.ijk[s.cell])                     # lattice ids per element
        # shared lattice nodes (bonded discs)
        shared = {}
        for a, b, pts, r in bonds:
            if pts is None:                                 # fully bonded: share every coincident node
                la = set(np.unique(cor[s.pid == names.index(a)]).tolist())
                for L in np.unique(cor[s.pid == names.index(b)]):
                    if L in la:
                        shared[(names.index(b), L)] = (names.index(a), L)
                continue
            for (bx, bz) in pts:
                for sgn in (1, -1):
                    yplane = sgn*fm.Y_IN
                    j = int(round((yplane - g.o[1])/h))
                    ii = np.arange(g.n[0] + 1); kk = np.arange(g.n[2] + 1)
                    I, Kk = np.meshgrid(ii, kk, indexing='ij'); I = I.ravel(); Kk = Kk.ravel()
                    xs = g.o[0] + I*h; zs = g.o[2] + Kk*h
                    sel = np.hypot(xs - bx, zs - bz) <= r
                    for L in g.lat(I[sel], j, Kk[sel]):
                        shared[(names.index(b), L)] = (names.index(a), L)
        key = cor.astype(np.int64)*len(names) + s.pid[:, None]          # (lattice, part) -> unique key
        if shared:
            old = np.array([L*len(names) + pb for (pb, L) in shared], np.int64)
            new = np.array([La*len(names) + pa for (pa, La) in shared.values()], np.int64)
            o = np.argsort(old); old, new = old[o], new[o]
            pos = np.clip(np.searchsorted(old, key), 0, len(old) - 1); hit = old[pos] == key
            key[hit] = new[pos[hit]]
        uk, inv = np.unique(key.ravel(), return_inverse=True)
        s.enod = inv.reshape(-1, 8); s.nn = len(uk)
        s.nlat = uk//len(names); s.npart = uk % len(names)
        s.xyz = g.node_xyz(s.nlat)
        # element modulus: skin where a face is free
        occ = np.zeros(np.prod(g.n), bool); occ[s.cell] = True
        occ3 = occ.reshape(g.n)
        ijk = g.ijk[s.cell]; free = np.zeros(len(s.cell), bool)
        for ax in range(3):
            for d in (-1, 1):
                q = ijk.copy(); q[:, ax] += d
                out = (q[:, ax] < 0) | (q[:, ax] >= g.n[ax])
                q = np.clip(q, 0, g.n - 1)
                nb = occ3[q[:, 0], q[:, 1], q[:, 2]] & ~out
                free |= ~nb | out
        s.E = np.where(free, E_SKIN, E_CORE)
        if E_scale:
            for n, f in E_scale.items():
                s.E[s.pid == names.index(n)] *= f
        s.KE = ke_h8(h)
        s.edof = (3*s.enod[:, :, None] + np.arange(3)).reshape(-1, 24)
        s.ndof = 3*s.nn
        s.pen = []                                          # (dofs, weights, k)
        s.springs = []                                      # (node, dir, k)

    def nodes_where(s, part, cond):
        sel = (s.npart == s.names.index(part)) & cond(s.xyz)
        return np.where(sel)[0]

    def assemble(s, Ecell=None):
        E = s.E if Ecell is None else Ecell
        iK = np.repeat(s.edof, 24, axis=1).ravel(); jK = np.tile(s.edof, 24).ravel()
        vK = (E[:, None]*s.KE.ravel()[None, :]).ravel()
        I, J, V = [iK], [jK], [vK]
        for n, e, k in s.springs:
            d = 3*n + np.arange(3); I.append(np.repeat(d, 3)); J.append(np.tile(d, 3)); V.append(k*np.outer(e, e).ravel())
        for dofs, w, k in s.pen:
            I.append(np.repeat(dofs, len(dofs))); J.append(np.tile(dofs, len(dofs))); V.append(k*np.outer(w, w).ravel())
        K = sp.coo_matrix((np.concatenate(V), (np.concatenate(I), np.concatenate(J))), shape=(s.ndof, s.ndof)).tocsc()
        return K + sp.diags(np.full(s.ndof, 1e-6))


def rbe3(m, nodes, F, M, ref):
    """Nodal forces on `nodes` that sum to force F and moment M (about ref)."""
    r = m.xyz[nodes]; c = r.mean(0); d = r - c
    Mc = np.asarray(M, float) + np.cross(np.asarray(ref, float) - c, F)
    J = sum(np.dot(v, v)*np.eye(3) - np.outer(v, v) for v in d)
    w = np.linalg.solve(J, Mc)
    return np.asarray(F, float)/len(nodes) + np.cross(w, d)


def rigid_fit(m, nodes, u):
    """Least-squares rigid motion (t, w) of a node set; returns centre, t, w."""
    r = m.xyz[nodes]; c = r.mean(0); d = r - c; U = u[3*nodes[:, None] + np.arange(3)]
    A = np.zeros((3*len(nodes), 6)); A[:, :3] = np.tile(np.eye(3), (len(nodes), 1))
    for i, v in enumerate(d):
        A[3*i:3*i + 3, 3:] = -np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])
    sol = np.linalg.lstsq(A, U.ravel(), rcond=None)[0]
    return c, sol[:3], sol[3:]


def von_mises(m, u, Ecell=None):
    E = m.E if Ecell is None else Ecell
    B = _B(0, 0, 0, m.g.h); D = _D()
    sig = (u[m.edof] @ B.T @ D.T)*E[:, None]
    sx, sy, sz, txy, tyz, tzx = sig.T
    return np.sqrt(0.5*((sx - sy)**2 + (sy - sz)**2 + (sz - sx)**2) + 3*(txy**2 + tyz**2 + tzx**2))


RUNS = [('LC1 weight only', ['LC1 weight only'])] + [(n, ['LC1 weight only', n]) for n in CASES if not n.startswith('LC1')]


def setup(m, kpen=1e8):
    """Supports and the load node sets."""
    P, H, K = np.array(fm.P), np.array(fm.H), np.array(fm.K)
    h = m.g.h; ylev = m.g.o[1] + np.arange(m.g.n[1] + 1)*h
    for sgn in (1, -1):
        # 608 at P: radial springs on one ring of the pocket wall (pin: tilt free unless tilt=True)
        pocket = sorted((y for y in ylev if fm.Y_POCKET < sgn*y < fm.Y_OUT), key=lambda y: abs(abs(y) - (fm.Y_POCKET + fm.Y_OUT)/2))
        yl = pocket[0]
        rings_y = [yl] if not m.tilt else [y for y in ylev if fm.Y_POCKET <= sgn*y <= fm.Y_OUT]
        for c, ax in ((P, 'P'), (H, 'H')):
            ring = m.nodes_where('plates', lambda q: (np.abs(q[:, 1] - yl) < 1e-6) & (np.abs(np.hypot(q[:, 0] - c[0], q[:, 2] - c[1]) - 12.2) < 1.8))
            if ax == 'P' and m.tilt:
                ring = m.nodes_where('plates', lambda q: np.isin(np.round(q[:, 1], 6), np.round(rings_y, 6)) & (np.abs(np.hypot(q[:, 0] - c[0], q[:, 2] - c[1]) - 12.2) < 1.8))
            if ax == 'P':
                for n in ring:
                    e = np.array([m.xyz[n, 0] - c[0], 0, m.xyz[n, 2] - c[1]]); e /= np.linalg.norm(e)
                    m.springs.append((n, e, kpen/len(ring)))
                m.pen.append((3*ring + 1, np.full(len(ring), 1/len(ring)), kpen))
            else:
                m.__dict__.setdefault('Hring', {})[sgn] = ring
        # plunger pin at K (bushing hole wall, mid thickness): tangential direction about P held
        yk = min((y for y in ylev if fm.Y_IN < sgn*y < fm.Y_OUT), key=lambda y: abs(abs(y) - (fm.Y_IN + fm.Y_OUT)/2))
        ring = m.nodes_where('plates', lambda q: (np.abs(q[:, 1] - yk) < 1e-6) & (np.hypot(q[:, 0] - K[0], q[:, 2] - K[1]) < fm.BUSH_OD/2 + 2.2))
        t = (K - P)/np.linalg.norm(K - P); td = np.array([-t[1], 0, t[0]])
        dofs = (3*ring[:, None] + np.arange(3)).ravel(); w = np.tile(td, len(ring))/len(ring)
        m.pen.append((dofs, w, kpen))
    # hinge tube: the plates' H rings keep their axial distance
    rl, rr = m.Hring[1], m.Hring[-1]
    m.pen.append((np.r_[3*rl + 1, 3*rr + 1], np.r_[np.full(len(rl), 1/len(rl)), np.full(len(rr), -1/len(rr))], kpen))
    zt = fm.PLAT_TOP
    m.foot = m.nodes_where('platform', lambda q: (np.abs(q[:, 2] - zt) < 1e-6) & (q[:, 0] >= fm.STICK_X0) & (q[:, 0] <= fm.STICK_X0 + 185) & (np.abs(q[:, 1]) <= 95))
    m.front = m.nodes_where('platform', lambda q: (np.abs(q[:, 2] - zt) < 1e-6) & (q[:, 0] >= 224))


def load_vector(m, names):
    F = np.zeros(m.ndof)
    for f, p in combine(names):
        nodes = m.front if p[0] >= 229 else m.foot
        fn = rbe3(m, nodes, np.array(f, float), np.zeros(3), p)
        np.add.at(F, 3*nodes[:, None] + np.arange(3), fn)
    return F


def grip_disp(m, u):
    c, t, w = rigid_fit(m, m.foot, u)
    return t + np.cross(w, np.array(GRIP_HAND, float) - c)


V5_X = (-63.0, -12.0)                  # x extent of the v5 brace flanges


def old_brace_mask(g):
    """The v5 x-brace (flanges along the plate outline + strip with an N truss), as cells."""
    prof = json.load(open(fm.PROFILE_FILE)); plate = sg.Polygon(prof['exterior'], prof['holes'])
    z_top = -129.2
    R = plate.intersection(sg.box(V5_X[0], -152, V5_X[1], -118)).buffer(-1.2, join_style=1)
    R = (R if R.geom_type == 'Polygon' else max(R.geoms, key=lambda q: q.area)).buffer(-1.5, join_style=1).buffer(1.5, join_style=1)
    R = sg.Polygon(R.exterior).intersection(sg.box(V5_X[0], -200, V5_X[1], z_top))
    x, y, z = g.c.T; ay = np.abs(y); yi = fm.Y_IN - 0.2
    fl = in_poly(R, np.c_[x, z]) & (ay > yi - 8) & (ay < yi)
    sx0, sx1 = -47.0, -29.0; w = 2*(yi - 4)
    strip = (x > sx0) & (x < sx1) & (ay < yi - 4) & (z > z_top - 5) & (z < z_top)
    for k in (-1, 1):
        tri = Path(np.array([(sx0 + 4, k*4), (sx1 - 4, k*4), (sx0 + 4 if k > 0 else sx1 - 4, k*(w/2 - 5))]))
        strip &= ~tri.contains_points(np.c_[x, y])
    return fl | strip


def build(brace_mask=None, brace_bolts=(), r_bond=7.5, h=3.0, plate=None, tilt=False):
    g = Grid(h)
    plates, platform = frame_cells(g, plate)
    parts = {'plates': plates, 'platform': platform & ~plates}
    bonds = [('plates', 'platform', fm.PL_HOLES, r_bond)]
    if brace_mask is not None:
        parts['brace'] = brace_mask & ~plates & ~platform
        bonds.append(('plates', 'brace', list(brace_bolts), r_bond))
    m = Model(g, parts, bonds, E_scale=None)
    m.tilt = tilt
    setup(m)
    return m


def solve_all(m, runs=RUNS):
    K = m.assemble()
    lu = spl.splu(K, permc_spec='MMD_AT_PLUS_A')
    out = []
    for name, names in runs:
        u = lu.solve(load_vector(m, names))
        gd = grip_disp(m, u)
        vm = von_mises(m, u)
        r = dict(case=name, grip=gd.tolist(), grip_mm=float(np.linalg.norm(gd)))
        for pn in m.names:
            sel = m.pid == m.names.index(pn)
            r['vm_' + pn] = float(np.percentile(vm[sel], 99.5))
        out.append((r, u))
    return out


if __name__ == '__main__':
    import time
    for tilt in (False, True):
        for label, mk in (('no brace', None), ('v5 brace', old_brace_mask)):
            t = time.time()
            g = Grid(3.0)
            m = build(None if mk is None else mk(g), fm.XB_HOLES, tilt=tilt)
            res = solve_all(m)
            print('%s, bearing tilt %s: %d dofs, %.0fs' % (label, 'held' if tilt else 'free', m.ndof, time.time() - t))
            for r, u in res:
                print('  %-32s grip %5.2f mm  (%s)  vm %s' % (r['case'], r['grip_mm'], ', '.join('%.2f' % v for v in r['grip']),
                      ' '.join('%s %.1f' % (k[3:], v) for k, v in r.items() if k.startswith('vm_'))))
