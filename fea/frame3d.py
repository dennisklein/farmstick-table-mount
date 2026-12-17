"""3D voxel FE of the moving frame: both side plates, the platform (truss + ribs) and a brace.
Parts touch only where they are bolted: their nodes are shared in a disc around each bolt on
the contact face; elsewhere they are free to separate (conservative).
Supports, per plate: the 608 at P is a pin (radial springs on one ring of the pocket wall,
mean axial position held, tilt free); the plunger pin holds K in the tangential direction;
the hinge tube ties the two plates axially at H. Loads come from the stick footprint on the
stick's 8 feet and 2 bolts on the platform (RBE3 spread of force and moment).
Grid h = 3 mm (4 cells through a 12 mm plate). Units N, mm, MPa.
Material: each cell gets the modulus of its mix of solid print and infill. The solid share comes
from the real print: 2.2 mm of perimeters around the outline of every layer and 1 mm of top and
bottom layers, by the print direction of the part (solid_fraction()). The infill modulus is an
estimate, so results are given for its range (materials.E_INFILL)."""
import numpy as np, scipy.sparse as sp, scipy.sparse.linalg as spl, scipy.ndimage as ndi, sys, json, math, os
from types import SimpleNamespace
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__))); sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
import foldmount as fm, materials as mat
from loads import CASES, combine, resultant, with_weight, GRIP_HAND
from matplotlib.path import Path
import shapely.geometry as sg

NU = mat.NU
PRINT_AXIS = {'plates': 1, 'platform': 2, 'brace': 2}       # world axis normal to the layers (plates print flat: Y)
SOLID = {'platform': fm.PLAT_INFILL}                          # parts printed at 100 % infill: no soft core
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
    def __init__(s, h=3.0, x0=-150.0, x1=249.0, y0=-102.0, y1=102.0, z0=-291.0, z1=-111.0):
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


def platform_profile():
    """Top-view outline of the platform truss; the whole design box while there is none yet."""
    if not os.path.exists(fm.PLAT_PROFILE_FILE):
        return sg.box(fm.PLAT_X[0], -fm.PLAT_YW, fm.PLAT_X[1], fm.PLAT_YW)
    d = json.load(open(fm.PLAT_PROFILE_FILE))
    return sg.Polygon(d['exterior'], d['holes'])


def platform_ribs(x, y, z):
    """The two ribs under the platform that bolt to the plates (fixed, not from the optimisation)."""
    ay = np.abs(y)
    return in_poly(sg.Polygon(fm.plat_rib_profile()), np.c_[x, z]) & (ay > fm.Y_JOINT - fm.RIB_T) & (ay < fm.Y_JOINT)


def platform_cells(x, y, z, poly=None):
    """Platform: the truss outline (top view) over the depth PLAT_D, plus the ribs."""
    poly = poly or platform_profile()
    zt = fm.PLAT_TOP; zb = zt - fm.PLAT_D
    return (in_poly(poly, np.c_[x, y]) & (z > zb) & (z < zt)) | platform_ribs(x, y, z)


def stick_contact(q, r_foot=None, r_bolt=6.5):
    """Nodes (top face of the platform) where the stick's base bears: its 8 feet and its 2 bolts."""
    r_foot = r_foot or fm.FOOT_D/2 + 0.6
    s = np.zeros(len(q), bool)
    for (fx, fy) in fm.STICK_FEET:
        s |= np.hypot(q[:, 0] - fx, q[:, 1] - fy) <= r_foot
    for (bx, by) in fm.STICK_BOLTS:
        s |= np.hypot(q[:, 0] - bx, q[:, 1] - by) <= r_bolt
    return s


def frame_cells(g, plate=None):
    """Boolean masks (over g.c) of the side plates and the platform."""
    plate = plate or plate_profile()
    x, y, z = g.c.T; xz = np.c_[x, z]; ay = np.abs(y)
    inp = in_poly(plate, xz)
    dP = np.hypot(x - fm.P[0], z - fm.P[1]); dH = np.hypot(x - fm.H[0], z - fm.H[1]); dK = np.hypot(x - fm.K[0], z - fm.K[1])
    bore = (dP < 8) | (dH < 8) | (dK < fm.BUSH_OD/2) | (((dP < 11.1) | (dH < 11.1)) & (ay > fm.Y_POCKET))
    plates = inp & (ay > fm.Y_IN) & (ay < fm.Y_OUT) & ~bore
    platform = platform_cells(x, y, z) & ~((x < 41) & (ay > fm.Y_IN - 0.4) & (ay < fm.Y_OUT + 0.6))
    return plates, platform


_FS = {}


def solid_fraction(g, mask, axis, fine_fn=None, sub=3, key=None):
    """Cached by key (the part's name) and the mask, so that a second model of the same frame is quick."""
    import hashlib
    ck = (key, g.h, axis, sub, hashlib.md5(np.packbits(mask).tobytes()).hexdigest())
    if key is None or ck not in _FS:
        _FS[ck] = _solid_fraction(g, mask, axis, fine_fn, sub)
    return _FS[ck]


def _solid_fraction(g, mask, axis, fine_fn=None, sub=3):
    """Share of solid print (perimeters, top and bottom layers) in each cell of a part; the rest
    is infill. The part is sampled on a grid `sub` times finer: fine_fn(points) -> inside, or the
    cell mask itself when no finer shape is known. Walls: mat.WALL_T from the outline of each
    layer. Skins: mat.SKIN_T where a layer has no print above or below. axis = print direction."""
    n = g.n; occ = mask.reshape(n); hf = g.h/sub
    sub3 = np.indices((sub, sub, sub)).reshape(3, -1).T
    if fine_fn is None:
        fine = occ.repeat(sub, 0).repeat(sub, 1).repeat(sub, 2)
    else:
        idx = np.argwhere(ndi.binary_dilation(occ, np.ones((3, 3, 3), bool)))        # the part's cells and their neighbours
        inside = fine_fn(g.o + (idx[:, None, :] + (sub3[None] + 0.5)/sub).reshape(-1, 3)*g.h)
        fine = np.zeros(n*sub, bool); fi = (idx[:, None, :]*sub + sub3[None]).reshape(-1, 3)
        fine[fi[:, 0], fi[:, 1], fi[:, 2]] = inside
    k = max(1, int(round(mat.SKIN_T/hf))); f = np.pad(fine, k)
    samp = [hf]*3; samp[axis] = 1e6                                                  # distance inside the layer only
    dist = ndi.distance_transform_edt(f, sampling=samp)                              # to the nearest empty cell centre
    wall = np.clip((mat.WALL_T + hf - dist)/hf, 0, 1)                                # share of the cell inside the wall band
    cov = f.copy()
    for d in range(1, k + 1):
        cov &= np.roll(f, d, axis) & np.roll(f, -d, axis)                            # print above and below
    solid = (np.where(cov, wall, 1.0)*f)[k:-k, k:-k, k:-k]
    blocks = lambda a: a.reshape(n[0], sub, n[1], sub, n[2], sub).sum((1, 3, 5))
    cnt = blocks(fine.astype(float)); fs = np.where(cnt > 0, blocks(solid)/np.maximum(cnt, 1), 1.0)
    return fs.ravel()[mask]


class Model:
    """parts: dict name -> boolean cell mask. bonds: list of (part_a, part_b, [(x, z)...], r): nodes on the
    contact planes |y| = Y_IN within r of a bolt are shared. Plates must be the first part."""
    def __init__(s, g, parts, bonds, E_scale=None, fine=None, e_infill=None):
        """fine: dict name -> function(points) -> inside, the part's true shape for the skin model."""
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
        # element modulus: solid print and infill in parallel, by the solid share of the cell
        s.fs = np.concatenate([np.ones(parts[n].sum()) if SOLID.get(n, 0) >= 0.99 else
                               solid_fraction(g, parts[n], PRINT_AXIS.get(n, 2), (fine or {}).get(n), key=n) for n in names])
        s.e_infill = mat.E_INFILL[1] if e_infill is None else e_infill
        s.E = s.fs*mat.E_WALL + (1 - s.fs)*s.e_infill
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


def bond_forces(m, u, part, pts, r):
    """Force (N) the plates put on `part` through each bonded disc (bolt), from the part's own element
    forces at the shared nodes (no other load acts there). Returns [((x, z), side, (fx, fy, fz))];
    side = +1 / -1 for the plate at +Y / -Y. The disc is bonded, so it also carries a moment that a
    real bolted joint takes by prying; that moment is not in these forces."""
    pi, pp = m.names.index(part), m.names.index('plates')
    sel = m.pid == pi
    fe = (u[m.edof[sel]] @ m.KE.T)*m.E[sel, None]
    f = np.zeros(m.ndof); np.add.at(f, m.edof[sel].ravel(), fe.ravel())
    own = np.zeros(m.nn, bool); own[m.enod[sel].ravel()] = True
    out = []
    for (bx, bz) in pts:
        for sgn in (1, -1):
            x, y, z = m.xyz.T
            nd = np.where(own & (m.npart == pp) & (np.abs(y - sgn*fm.Y_IN) < 1e-6) & (np.hypot(x - bx, z - bz) <= r + 1e-6))[0]
            out.append(((bx, bz), sgn, f[3*nd[:, None] + np.arange(3)].sum(0)))
    return out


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


RUNS = [(n, with_weight(n)) for n in CASES]


def setup(m, kpen=1e8, k_plunger=None, plunger=(1, -1), pin_at='K', cap=None, k_cap=None):
    """Supports and the load node sets. k_plunger: stiffness of each plunger support (N/mm; the
    TPU bushing and what holds the pin), None = rigid. plunger: the sides with a pin engaged.
    pin_at: 'K' deployed, 'Q' folded (the loads must then be the folded cases of loads.py).
    cap: unit vector (x, z) of the cap link at the hinge H; it then holds H on both sides along
    this line (the cap hook, see cap_path.py), rigid or with k_cap N/mm per side."""
    P, H, K = np.array(fm.P), np.array(fm.H), np.array(fm.K if pin_at == 'K' else fm.Q)
    rK = fm.BUSH_OD/2 + 2.2 if pin_at == 'K' else fm.PIN_HOLE/2 + 2.6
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
        ring = m.nodes_where('plates', lambda q: (np.abs(q[:, 1] - yk) < 1e-6) & (np.hypot(q[:, 0] - K[0], q[:, 2] - K[1]) < rK))
        t = (K - P)/np.linalg.norm(K - P); td = np.array([-t[1], 0, t[0]])
        dofs = (3*ring[:, None] + np.arange(3)).ravel(); w = np.tile(td, len(ring))/len(ring)
        if sgn in plunger:
            m.pen.append((dofs, w, kpen if k_plunger is None else k_plunger))
    if cap is not None:
        for sgn in (1, -1):
            ring = m.Hring[sgn]; dofs = (3*ring[:, None] + np.arange(3)).ravel()
            m.pen.append((dofs, np.tile([cap[0], 0, cap[1]], len(ring))/len(ring), kpen if k_cap is None else k_cap))
    # hinge tube: the plates' H rings keep their axial distance
    rl, rr = m.Hring[1], m.Hring[-1]
    m.pen.append((np.r_[3*rl + 1, 3*rr + 1], np.r_[np.full(len(rl), 1/len(rl)), np.full(len(rr), -1/len(rr))], kpen))
    zt = fm.PLAT_TOP
    # the stick bears on its 8 feet and its 2 bolts (rigid base: RBE3 over these nodes); a load on the
    # platform's front edge (misuse) reaches the platform the same way, the stick sits on it
    m.foot = m.nodes_where('platform', lambda q: (np.abs(q[:, 2] - zt) < 1e-6) & stick_contact(q))
    m.front = m.foot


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


def fine_shapes(plate=None):
    """The true shape of the plates and the platform for the skin model (points -> inside)."""
    cells = lambda q: frame_cells(SimpleNamespace(c=q), plate)
    return {'plates': lambda q: cells(q)[0], 'platform': lambda q: (lambda a: a[1] & ~a[0])(cells(q))}


def build(brace_mask=None, brace_bolts=(), r_bond=7.5, h=3.0, plate=None, tilt=False, e_infill=None, E_scale=None, **support):
    """support: k_plunger, plunger, pin_at, cap, k_cap (see setup)."""
    g = Grid(h)
    plates, platform = frame_cells(g, plate)
    parts = {'plates': plates, 'platform': platform & ~plates}
    bonds = [('plates', 'platform', fm.PL_HOLES, r_bond)]
    if brace_mask is not None:
        parts['brace'] = brace_mask & ~plates & ~platform
        bonds.append(('plates', 'brace', list(brace_bolts), r_bond))
    m = Model(g, parts, bonds, E_scale=E_scale, fine=fine_shapes(plate), e_infill=e_infill)
    m.tilt = tilt
    setup(m, **support)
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
        for pn in m.names:                                  # 99.5th percentile (member stress) and the cell maximum
            sel = m.pid == m.names.index(pn)
            r['vm_' + pn] = float(np.percentile(vm[sel], 99.5)); r['vmax_' + pn] = float(vm[sel].max())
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
            print('%s, bearing tilt %s: %d dofs, solid share %.0f %%, %.0fs' % (label, 'held' if tilt else 'free', m.ndof, 100*m.fs.mean(), time.time() - t))
            for r, u in res:
                print('  %-32s grip %5.2f mm  (%s)  vm %s' % (r['case'], r['grip_mm'], ', '.join('%.2f' % v for v in r['grip']),
                      ' '.join('%s %.1f' % (k[3:], v) for k, v in r.items() if k.startswith('vm_'))))
