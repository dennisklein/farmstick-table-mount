"""Where should brace material go? 3D SIMP between the side plates for the side load LC4, with
the plates, the platform and the supports of frame3d.py.

Design domain: the space between the plates inside the plate outline, clear of the pivot and
hinge tubes, the platform, the stick and the lock-pin nut. Joint to the plates:
  full  - 6 mm voxels, bonded over the whole contact face (concept: where does material help at all?)
  bolts - 3 mm voxels, bonded only at the bolt discs of XB_HOLES; the insert bosses there stay solid;
          domain cut to the top zone the concept run found (about 1 min per iteration).
Usage: python3 brace_topo3d.py [vol_cm3] [full|bolts]. Writes brace_topo3d_<mode>[_h3].npz/.png;
brace_outline.py reads brace_topo3d_bolts_h3.npz. A partial result is saved every 5 iterations;
RESUME=1 continues from it."""
import numpy as np, sys, os, time, scipy.sparse as sp, scipy.sparse.linalg as spl
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import frame3d as F
fm = F.fm
from scipy.spatial import cKDTree

H_ = 6.0
GRID = dict(x0=-150, x1=234, y0=-99, y1=99, z0=-294, z1=-114)     # node planes at |y| = 45 and 57
GRID3 = dict(x0=-150, x1=231, y0=-102, y1=102, z0=-291, z1=-111)  # fine grid (frame3d default)


def use_fine():
    global H_, GRID
    H_, GRID = 3.0, GRID3
CASE = 'LC4 side 40 N'


def domain(g, plate):
    x, y, z = g.c.T; ay = np.abs(y)
    inside = F.in_poly(F.sg.Polygon(plate.exterior), np.c_[x, z]) & (ay < fm.Y_IN)
    keep = (np.hypot(x - fm.P[0], z - fm.P[1]) < 16) | (np.hypot(x - fm.H[0], z - fm.H[1]) < 16)
    keep |= (z < fm.PLAT_TOP + 4) & (x > -13)                        # platform + ribs
    keep |= x > 41                                                  # stick
    keep |= (np.hypot(x - fm.L[0], z - fm.L[1]) < 10) & (ay > 33)     # optional lock-pin nut
    if H_ < 4:
        keep |= (z < -170) | (x < -84) | (x > 2)
    return inside & ~keep


def bosses(g):
    x, y, z = g.c.T
    b = np.zeros(len(x), bool)
    for bx, bz in fm.XB_HOLES:
        b |= (np.hypot(x - bx, z - bz) < 9) & (np.abs(y) > fm.Y_IN - 6.2) & (np.abs(y) < fm.Y_IN)
    return b


def model(g, brace, bond):
    plate = F.plate_profile()
    plates, platform = F.frame_cells(g, plate)
    parts = {'plates': plates, 'platform': platform & ~plates}
    bonds = [('plates', 'platform', fm.PL_HOLES, 9.0)]
    if brace is not None:
        parts['brace'] = brace & ~plates & ~platform
        bonds.append(('plates', 'brace', None, 0) if bond == 'full' else ('plates', 'brace', fm.XB_HOLES, 7.5))
    m = F.Model(g, parts, bonds)
    m.tilt = False; F.setup(m)
    return m


def load(m):
    return F.load_vector(m, ['LC1 weight only', CASE]) - F.load_vector(m, ['LC1 weight only'])


def run(vol_cm3=17.0, bond='bolts', iters=40, pen=3.0, rmin=None):
    rmin = rmin or (1.6 if H_ > 4 else 2.0)
    g = F.Grid(H_, **GRID)
    plate = F.plate_profile()
    plates, platform = F.frame_cells(g, plate)
    dom = domain(g, plate) & ~plates & ~platform
    fixed = bosses(g) & dom if bond == 'bolts' else np.zeros_like(dom)
    m = model(g, dom, bond)
    sel = m.pid == 2; nd = sel.sum()
    fx = fixed[m.cell[sel]]
    vf = vol_cm3*1000/(nd*H_**3)
    print('dofs', m.ndof, 'design cells', nd, 'fixed', fx.sum(), 'vf %.4f' % vf, flush=True)
    fl = load(m)
    cc = m.xyz[m.enod].mean(1)[sel]
    tree = cKDTree(cc); pr = tree.sparse_distance_matrix(tree, rmin*H_, output_type='coo_matrix')
    Hf = (sp.coo_matrix((rmin*H_ - pr.data, (pr.row, pr.col)), shape=(nd, nd)) + sp.eye(nd)*rmin*H_).tocsr(); Hs = np.asarray(Hf.sum(1)).ravel()
    x = np.full(nd, vf); x[fx] = 1.0
    if os.environ.get('RESUME'):
        x = np.load('brace_topo3d_partial.npz')['x']
    E0 = m.E[sel].copy(); Emin = 1e-4*E0
    hist = []
    for it in range(iters):
        t = time.time()
        Ec = m.E.copy(); Ec[sel] = Emin + x**pen*(E0 - Emin)
        u = spl.splu(m.assemble(Ec), permc_spec='MMD_AT_PLUS_A', diag_pivot_thresh=0, options=dict(SymmetricMode=True)).solve(fl)   # SPD: no pivoting, steady fill-in
        ue = u[m.edof[sel]]; ce = np.einsum('ij,jk,ik->i', ue, m.KE, ue)
        c = float(fl @ u); dc = -pen*x**(pen - 1)*(E0 - Emin)*ce
        dc = np.asarray(Hf @ (x*dc))/Hs/np.maximum(1e-3, x)
        l1, l2, move = 1e-12, 1e12, 0.15
        while (l2 - l1)/(l1 + l2) > 1e-5:
            lm = 0.5*(l1 + l2)
            xn = np.clip(x*np.sqrt(np.maximum(-dc, 0)/lm), np.maximum(0, x - move), np.minimum(1, x + move))
            xn[fx] = 1.0
            if xn.sum() > vf*nd: l1 = lm
            else: l2 = lm
        ch = np.abs(xn - x).max(); x = xn; hist.append(c)
        print(it, 'compliance %.1f' % c, 'grip y %.2f mm' % F.grip_disp(m, u)[1], 'change %.3f' % ch, '%.1fs' % (time.time() - t), flush=True)
        if it > 25 and ch < 0.01: break
        if H_ < 4 and it % 5 == 4: np.savez('brace_topo3d_partial.npz', x=x, cc=cc)
    np.savez_compressed('brace_topo3d_%s%s.npz' % (bond, '_h3' if H_ < 4 else ''), x=x.astype(np.float32), cc=cc.astype(np.float32), h=H_, hist=np.array(hist))
    return x, cc


def plot(x, cc, fn):
    import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
    fig = plt.figure(figsize=(15, 5))
    for i, (a, b, lab) in enumerate([(0, 2, 'side (X-Z)'), (0, 1, 'top (X-Y)'), (1, 2, 'front (Y-Z)')]):
        ax = fig.add_subplot(1, 3, i + 1)
        w = x > 0.3
        o = np.argsort(x[w])
        ax.scatter(cc[w, a][o], cc[w, b][o], c=x[w][o], s=18, cmap='Greens', vmin=0, vmax=1, marker='s')
        ax.set_aspect('equal'); ax.set_title(lab); ax.grid(alpha=.3)
    plt.tight_layout(); plt.savefig(fn, dpi=80)


if __name__ == '__main__':
    vol = float(sys.argv[1]) if len(sys.argv) > 1 else 17.0
    mode = sys.argv[2] if len(sys.argv) > 2 else 'bolts'
    if mode == 'bolts':
        use_fine()
    x, cc = run(vol, mode)
    plot(x, cc, 'brace_topo3d_%s%s.png' % (mode, '_h3' if H_ < 4 else ''))
