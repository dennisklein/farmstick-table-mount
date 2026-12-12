"""Where should platform material go? Topology optimisation of the platform for the measured
FarmStick base (8 rubber feet, 2 M6 inserts; foldmount.py, STICK_*).

The platform prints top face down, so it is a top-view truss of one depth (PLAT_D): the design
variable is one density per column (x, y) of 3 mm cells, the same through the depth. 3D voxel FE
of the whole frame (frame3d.py): both side plates, the x-brace (CAD), the platform, the fixed ribs
to the plates' feet, the supports at P and K. The stick is a rigid body on its feet and bolts (RBE3).

Fixed solid: a disc PLAT_PAD_R around each foot and each stick bolt. Void: the plates' notches.
Objective: the sum of compliances of the operating cases (each with the weight), the side load
to E and to W, and the misuse cases (front edge, both front corners) scaled to 60 N. The stick's
two bolts sit point-symmetric (N insert W, S insert E), so the result need not be mirror-symmetric.
Usage: python3 platform_topo.py [vol_cm3] [iters]. Writes platform_topo.npz and .png (about 2 min per
iteration). The field is saved after every iteration; RESUME=1 continues from it."""
import numpy as np, sys, os, time, scipy.sparse as sp, scipy.sparse.linalg as spl
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import frame3d as F
from loads import with_weight, combine
fm = F.fm
from scipy.spatial import cKDTree

H_ = 3.0
PEN = 3.0
MIS = 60/300                                   # misuse cases scaled to the hand load
# (weight, load cases, mirrored in Y): the side load and the corner load act to both sides (E and W)
RUNS = [(1.0, with_weight('LC2 push forward 40 N'), False), (1.0, with_weight('LC3 pull back 40 N'), False),
        (1.0, with_weight('LC4 side 40 N'), False), (1.0, with_weight('LC4 side 40 N'), True),
        (1.0, with_weight('LC5 hand resting 60 N down'), False),
        (MIS, ['LC6 misuse 300 N on front edge'], False),
        (MIS, ['LC10 misuse 300 N on a front corner'], False), (MIS, ['LC10 misuse 300 N on a front corner'], True)]


def load_vector(m, names, mirror=False):
    """frame3d.load_vector, optionally with every load mirrored in Y (force and point)."""
    F_ = np.zeros(m.ndof)
    for f, p in combine(names):
        f, p = np.array(f, float), np.array(p, float)
        if mirror:
            f[1], p[1] = -f[1], -p[1]
        fn = F.rbe3(m, m.foot, f, np.zeros(3), p)
        np.add.at(F_, 3*m.foot[:, None] + np.arange(3), fn)
    return F_


def columns(g):
    """Design columns: cell mask of the slab domain, keep mask, column id of every cell."""
    x, y, z = g.c.T; ay = np.abs(y)
    zt = fm.PLAT_TOP; zb = zt - fm.PLAT_D
    slab = (z > zb) & (z < zt) & (x > fm.PLAT_X[0]) & (x < fm.PLAT_X[1]) & (ay < fm.PLAT_YW)
    slab &= ~((x < 41) & (ay > fm.Y_IN - 0.4) & (ay < fm.Y_OUT + 0.6))          # plate notches
    keep = np.zeros(len(x), bool)
    for (px, py) in fm.STICK_FEET + fm.STICK_BOLTS:
        keep |= np.hypot(x - px, y - py) < fm.PLAT_PAD_R
    col = g.ijk[:, 0]*g.n[1] + g.ijk[:, 1]
    return slab, keep & slab, col


def run(vol_cm3=150.0, iters=45, rmin=2.2):
    t0 = time.time()
    g = F.Grid(H_)
    plates = F.frame_cells(g)[0]
    slab, keep, col = columns(g)
    ribs = F.platform_ribs(*g.c.T) & ~slab
    from brace_verify import cad_mask
    brace = cad_mask(g)[0]
    parts = {'plates': plates, 'platform': (slab | ribs) & ~plates, 'brace': brace & ~plates & ~slab & ~ribs}
    m = F.Model(g, parts, [('plates', 'platform', fm.PL_HOLES, 7.5), ('plates', 'brace', fm.XB_HOLES, 7.5)])
    m.tilt = False; F.setup(m)
    sel = (m.pid == 1) & slab[m.cell]                    # design cells (in the model's order)
    ucol, cinv = np.unique(col[m.cell[sel]], return_inverse=True)
    nc = len(ucol)
    ckeep = np.zeros(nc, bool); np.logical_or.at(ckeep, cinv, keep[m.cell[sel]])
    ncell = np.bincount(cinv, minlength=nc)
    cxy = np.c_[g.o[0] + (ucol//g.n[1] + 0.5)*H_, g.o[1] + (ucol % g.n[1] + 0.5)*H_]
    cvol = ncell*H_**3
    vmax = vol_cm3*1000 - (ribs & ~plates).sum()*H_**3       # the ribs count toward the volume
    print('dofs %d, columns %d (keep %d), domain %.0f cm3, target %.0f cm3 (ribs %.0f)' %
          (m.ndof, nc, ckeep.sum(), cvol.sum()/1000, vol_cm3, (ribs & ~plates).sum()*H_**3/1000), flush=True)
    loads = [(w, load_vector(m, names, mir)) for w, names, mir in RUNS]
    tree = cKDTree(cxy); pr = tree.sparse_distance_matrix(tree, rmin*H_, output_type='coo_matrix')
    Hf = (sp.coo_matrix((rmin*H_ - pr.data, (pr.row, pr.col)), shape=(nc, nc)) + sp.eye(nc)*rmin*H_).tocsr(); Hs = np.asarray(Hf.sum(1)).ravel()
    E0 = mat_E = F.mat.E_WALL; Emin = 1e-4*E0
    x = np.full(nc, min(1.0, vmax/cvol.sum())); x[ckeep] = 1.0
    if os.environ.get('RESUME'):
        x = np.load('platform_topo_partial.npz')['x']
    hist = []
    for it in range(iters):
        t = time.time()
        xc = x[cinv]
        Ec = m.E.copy(); Ec[sel] = Emin + xc**PEN*(E0 - Emin)
        lu = spl.splu(m.assemble(Ec), permc_spec='MMD_AT_PLUS_A', diag_pivot_thresh=0, options=dict(SymmetricMode=True))
        c = 0.0; dce = np.zeros(sel.sum()); grips = []
        for w, fl in loads:
            u = lu.solve(fl)
            ue = u[m.edof[sel]]; ce = np.einsum('ij,jk,ik->i', ue, m.KE, ue)
            c += w*float(fl @ u); dce += -w*PEN*xc**(PEN - 1)*(E0 - Emin)*ce
            grips.append(np.linalg.norm(F.grip_disp(m, u)))
        dc = np.bincount(cinv, dce, minlength=nc)
        dc = np.asarray(Hf @ (x*dc))/Hs/np.maximum(1e-3, x)
        l1, l2, move = 1e-12, 1e12, 0.15
        while (l2 - l1)/(l1 + l2) > 1e-5:
            lm = 0.5*(l1 + l2)
            xn = np.clip(x*np.sqrt(np.maximum(-dc, 0)/lm/cvol), np.maximum(0, x - move), np.minimum(1, x + move))
            xn[ckeep] = 1.0
            if (xn*cvol).sum() > vmax: l1 = lm
            else: l2 = lm
        ch = np.abs(xn - x).max(); x = xn; hist.append(c)
        print(it, 'compliance %.1f' % c, 'grip', ' '.join('%.2f' % v for v in grips), 'change %.3f' % ch, '%.0fs' % (time.time() - t), flush=True)
        np.savez('platform_topo_partial.npz', x=x)
        if it > 25 and ch < 0.01: break
    np.savez_compressed('platform_topo.npz', x=x.astype(np.float32), cxy=cxy.astype(np.float32), keep=ckeep, h=H_,
                        hist=np.array(hist), vol=vol_cm3)
    print('done in %.0f s' % (time.time() - t0))
    return x, cxy


def plot(x, cxy, fn):
    import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
    fig, ax = plt.subplots(figsize=(9, 7))
    ax.scatter(cxy[:, 0], cxy[:, 1], c=x, s=9, cmap='Greens', vmin=0, vmax=1, marker='s')
    for (px, py) in fm.STICK_FEET:
        ax.add_patch(plt.Circle((px, py), fm.FOOT_D/2, fill=False, color='C0'))
    for (px, py) in fm.STICK_BOLTS:
        ax.add_patch(plt.Circle((px, py), 3, fill=False, color='C3'))
    ax.set_aspect('equal'); ax.grid(alpha=.3); ax.set_title('platform density (top view, X toward the user)')
    plt.tight_layout(); plt.savefig(fn, dpi=90)


if __name__ == '__main__':
    vol = float(sys.argv[1]) if len(sys.argv) > 1 else 150.0
    iters = int(sys.argv[2]) if len(sys.argv) > 2 else 45
    x, cxy = run(vol, iters)
    plot(x, cxy, 'platform_topo.png')
