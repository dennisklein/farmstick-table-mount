"""X-brace outlines from the 3D topology optimisation (brace_topo3d.py, bolted joints).

The brace is a horizontal shear web (top view, X-Y) plus two flanges on the plates' inner
faces (side view, X-Z). Both outlines come from the optimised density field: symmetrise in Y,
project the top slab (web) and the flange layer (flanges), smooth, threshold, then fair them
like the plate (fairing.fair) inside the space the brace may use.

The top face is one plane, tilted with the arm's top edge, so the brace prints on it. The
plane is the highest one that keeps 1.2 mm inside the plate outline and leaves the insert wall
(INS6_D/2 + INS6_W) above XB0. Output: ../xbrace_profile.json in the brace's local frame
(x' along the top plane, z' = 0 on it, z' < 0 into the part)."""
import json, sys, math, os, numpy as np
sys.path.insert(0, '..'); sys.path.insert(0, '.')
import foldmount as fm
import shapely.geometry as sg, shapely.ops as so, shapely.affinity as sa
from scipy.ndimage import gaussian_filter, zoom
from skimage import measure
from fairing import fair, largest

SRC = sys.argv[1] if len(sys.argv) > 1 else 'brace_topo3d_bolts_h3.npz'
WEB_T = fm.XB_WEB_T            # web thickness
FL_T = fm.XB_FL_T              # flange thickness
YI = fm.Y_IN - 0.2             # flange face on the plate side (0.2 mm gap)
INSET = 1.2                    # stay inside the plate outline (side view)
R_TUBE = 14.5                  # clear the pivot and hinge tubes (r 13)
BOSS = fm.INS6_D/2 + fm.INS6_W + 0.1     # solid disc around each insert hole (wall 3.4)
THR = 0.45                     # density threshold of the smoothed field (flanges)
THR_WEB = 0.6                  # web: projected over several layers, so a higher threshold
SPINE = 6.0                    # depth of the flange's top band between the bosses


def pieces(g):
    return [p for p in getattr(g, 'geoms', [g]) if p.geom_type == 'Polygon' and p.area > 20]

prof = json.load(open(fm.PROFILE_FILE))
plate_out = sg.Polygon(prof['exterior'])
inner = plate_out.buffer(-INSET, 64, join_style=1)


def top_plane(x0, x1):
    """Top line z = a + b x: the highest slope b (and intercept) with the line >= the XB0 boss
    and <= the plate top - INSET over x0..x1."""
    xs = np.linspace(x0, x1, 400)
    ztop = np.array([sg.LineString([(x, -200), (x, -100)]).intersection(inner).bounds[3] for x in xs])
    bx, bz = fm.XB_HOLES[0]
    best = None
    for b in np.linspace(0, -0.15, 601):
        need = bz + BOSS/math.cos(math.atan(-b))          # line must pass this high above XB0
        a_min = need - b*bx
        a_max = np.min(ztop - b*xs)
        if a_max >= a_min:
            m = a_max - a_min
            if best is None or m > best[2]:
                best = (0.5*(a_min + a_max), b, m)
    a, b, m = best
    return a, b, m


def field(src):
    d = np.load(src); x, cc = d['x'], d['cc']
    h = float(d['h']) if 'h' in d else float(np.min(np.diff(np.unique(cc[:, 0]))))
    o = cc.min(0); idx = np.round((cc - o)/h).astype(int); n = idx.max(0) + 1
    F = np.zeros(n); F[tuple(idx.T)] = x
    F = np.maximum(F, F[:, ::-1, :])        # symmetric in Y: the side load acts both ways
    return F, o, h


def contour(img, o, h, Z=4, sigma=1.5, thr=None):
    fine = gaussian_filter(zoom(img, Z, order=1), sigma/h*Z)
    pad = np.pad(fine, 2)
    hz = h/Z
    polys = []
    for c in measure.find_contours(pad, thr or THR):
        if len(c) < 8: continue
        pts = [(o[0] + (p[0] - 2)*hz - h/2 + hz/2, o[1] + (p[1] - 2)*hz - h/2 + hz/2) for p in c]
        polys.append(sg.Polygon(pts).buffer(0))
    polys.sort(key=lambda p: -p.area)
    shape = polys[0]
    for p in polys[1:]:
        shape = shape.difference(p) if shape.contains(p.representative_point()) else shape.union(p)
    return shape


def to_local(g, a, b):
    """World (x, z) -> local (x', z'): origin on the top line at x = 0, x' along it."""
    th = math.degrees(math.atan(b))
    return sa.rotate(sa.translate(g, 0, -a), -th, origin=(0, 0))


def run():
    F, o, h = field(SRC)
    nx, ny, nz = F.shape
    xs = o[0] + np.arange(nx)*h; ys = o[1] + np.arange(ny)*h; zs = o[2] + np.arange(nz)*h
    solid = F > 0.5
    xa, xb = xs[solid.any((1, 2))].min() - h, xs[solid.any((1, 2))].max() + h
    a, b, margin = top_plane(max(xa, fm.P[0] + R_TUBE - 2), min(xb, fm.H[0] - R_TUBE + 2))
    th = math.atan(b)
    print('top plane: z = %.2f %+.4f x  (%.2f deg), margin %.2f mm' % (a, b, math.degrees(th), margin))
    # ---- web: the slab under the top plane, projected to X-Y
    X, Z = np.meshgrid(xs, zs, indexing='ij')
    depth = (a + b*X) - Z                                # distance below the top line
    slab = (depth > -2*h) & (depth < WEB_T + 2*h)       # the optimiser's domain reached the plate outline: include that top layer
    web_img = np.where(slab[:, None, :], F, 0).max(2)
    web = contour(web_img, (o[0], o[1]), h, thr=THR_WEB)
    # ---- flanges: the layer next to the plate, projected to X-Z
    lay = np.abs(ys) > YI - FL_T
    fl_img = F[:, lay, :].max(1)
    fl = contour(fl_img, (o[0], o[2]), h)
    # ---- space the brace may use
    above = sg.Polygon([(-300, a - 300*b), (300, a + 300*b), (300, 0), (-300, 0)])
    tubes = so.unary_union([sg.Point(fm.P).buffer(R_TUBE, 128), sg.Point(fm.H).buffer(R_TUBE, 128)])
    pin = sg.Point(fm.Q).buffer(fm.PIN_HOLE/2 + 0.6, 64)          # folded plunger pin: its tip reaches the plate's inner face
    keep_xz = so.unary_union([sg.box(-400, -400, 400, 100).difference(inner), above, tubes, pin])
    bosses = so.unary_union([sg.Point(c).buffer(BOSS, 128) for c in fm.XB_HOLES])
    (x0, _), (x1, _) = fm.XB_HOLES
    spine = sg.Polygon([(x0, a + b*x0 + 1), (x1, a + b*x1 + 1), (x1, a + b*x1 - SPINE), (x0, a + b*x0 - SPINE)])   # top band joins the bosses
    fl = largest(so.unary_union(pieces(fl) + [bosses, spine]).difference(keep_xz).buffer(0))
    fl = fair(fl, keep_xz, min_hole=60)
    fl = fair(largest(fl.union(bosses.difference(keep_xz))), keep_xz, min_hole=60)
    # ---- web: x-limits from the tubes at the slab's height, ends buried in the flanges
    zmid = a + b*np.array([fm.P[0], fm.H[0]]) - WEB_T/2
    xlo = fm.P[0] + math.sqrt(max(R_TUBE**2 - (zmid[0] - fm.P[1])**2, 0))
    xhi = fm.H[0] - math.sqrt(max(R_TUBE**2 - (zmid[1] - fm.P[1])**2, 0))
    lim = sg.box(xlo, -(YI - 3), xhi, YI - 3)
    fx0, _, fx1, _ = fl.bounds
    strips = [sg.box(bx - 9, s*(YI - FL_T), bx + 9, s*(YI - 3)) for s in (1, -1) for bx, _ in fm.XB_HOLES]   # diagonal ends: pads over the bosses
    web = so.unary_union(pieces(web.intersection(lim)) + [s_.intersection(lim) for s_ in strips])
    half = web.intersection(sg.box(-400, 0, 400, 400))
    web = largest(so.unary_union([half, sa.scale(half, 1, -1, origin=(0, 0))]).buffer(0.01).buffer(-0.01))
    keep_xy = sg.box(-400, -400, 400, 400).difference(lim)
    web = fair(web, keep_xy, min_hole=40)
    # ---- local frame, save
    d = dict(origin=[0.0, a], tilt=math.degrees(th), slope=b,
             flange=dict(exterior=list(to_local(fl, a, b).exterior.coords), holes=[list(i.coords) for i in to_local(fl, a, b).interiors]),
             web=dict(exterior=list(web.exterior.coords), holes=[list(i.coords) for i in web.interiors]),
             web_world_x=[xlo, xhi], src=os.path.basename(SRC))
    json.dump(d, open('../xbrace_profile.json', 'w'))
    print('flange %.1f cm2 (%d windows), web %.1f cm2 (%d windows)' % (fl.area/100, len(fl.interiors), web.area/100, len(web.interiors)))
    print('volume estimate %.1f cm3' % ((2*fl.area*FL_T + web.area*WEB_T)/1000))
    # ---- picture
    import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
    fig, ax = plt.subplots(1, 2, figsize=(15, 6))
    ax[0].fill(*plate_out.exterior.xy, color='#cfe0ef')
    for i in prof['holes']: ax[0].fill(*np.array(i).T, color='white')
    ax[0].imshow(fl_img.T, origin='lower', extent=(o[0] - h/2, o[0] + (nx - .5)*h, o[2] - h/2, o[2] + (nz - .5)*h), cmap='Greens', alpha=.5, vmin=0, vmax=1)
    ax[0].plot(*fl.exterior.xy, color='#D85A30')
    for i in fl.interiors: ax[0].plot(*i.xy, color='#D85A30')
    for c in fm.XB_HOLES + [fm.Q]: ax[0].add_patch(plt.Circle(c, fm.INS6_D/2, fill=False))
    for c in (fm.P, fm.H): ax[0].add_patch(plt.Circle(c, 13, fill=False, ls='--'))
    xx = np.array([-100, 20]); ax[0].plot(xx, a + b*xx, 'k:', lw=.8)
    ax[0].set_xlim(-120, 40); ax[0].set_ylim(-190, -100); ax[0].set_aspect('equal'); ax[0].set_title('side (X-Z): flange')
    ax[1].imshow(web_img.T, origin='lower', extent=(o[0] - h/2, o[0] + (nx - .5)*h, o[1] - h/2, o[1] + (ny - .5)*h), cmap='Greens', alpha=.5, vmin=0, vmax=1)
    ax[1].plot(*web.exterior.xy, color='#D85A30')
    for i in web.interiors: ax[1].plot(*i.xy, color='#D85A30')
    ax[1].axhline(fm.Y_IN, color='b'); ax[1].axhline(-fm.Y_IN, color='b')
    ax[1].set_xlim(-120, 40); ax[1].set_ylim(-50, 50); ax[1].set_aspect('equal'); ax[1].set_title('top (X-Y): web')
    plt.tight_layout(); plt.savefig('brace_outline.png', dpi=80)


if __name__ == '__main__':
    run()
