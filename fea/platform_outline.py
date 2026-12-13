"""Platform outline (top view) from the topology optimisation (platform_topo.py).

Smooth and threshold the column density, add the solid pads (feet, stick bolts) with room for
the foot pockets and the bolt counterbores, keep it inside the design space (plate notches,
PLAT_X, PLAT_YW), then fair it like the plate (fairing.fair) so the CAD can loft it with
chamfers. Output: ../platform_profile.json (world x, y)."""
import json, sys, os, numpy as np
sys.path.insert(0, '..'); sys.path.insert(0, '.')
import foldmount as fm
import shapely.geometry as sg, shapely.ops as so
from scipy.ndimage import gaussian_filter, zoom
from skimage import measure
from fairing import fair, largest

SRC = sys.argv[1] if len(sys.argv) > 1 else 'platform_topo.npz'
THR = 0.25                     # density threshold of the smoothed field (the optimum keeps grey members toward the outer feet)
MIN_W = 6.0                    # thinnest member
PAD = max(fm.PLAT_PAD_R, fm.STICK_CB[0]/2 + 2.5, fm.FOOT_POCKET[0]/2 + 3.0)   # pad radius: >= 2.5 mm wall round the counterbore


def contour(img, o, h, Z=4, sigma=1.5, thr=THR):
    fine = gaussian_filter(zoom(img, Z, order=1), sigma/h*Z)
    pad = np.pad(fine, 2); hz = h/Z
    polys = []
    for c in measure.find_contours(pad, thr):
        if len(c) < 8: continue
        pts = [(o[0] + (p[0] - 2)*hz - h/2 + hz/2, o[1] + (p[1] - 2)*hz - h/2 + hz/2) for p in c]
        polys.append(sg.Polygon(pts).buffer(0))
    polys.sort(key=lambda p: -p.area)
    shape = polys[0]
    for p in polys[1:]:
        shape = shape.difference(p) if shape.contains(p.representative_point()) else shape.union(p)
    return shape


def space():
    """Where the platform may be (top view)."""
    s = sg.box(fm.PLAT_X[0] + 1, -fm.PLAT_YW, fm.PLAT_X[1], fm.PLAT_YW)      # the ribs alone reach PLAT_X[0] (no coplanar end faces)
    for sgn in (1, -1):
        y0, y1 = sorted((sgn*(fm.Y_IN - 0.7), sgn*(fm.Y_OUT + 0.6)))     # 0.3 inside the CAD notch (no coincident faces)
        s = s.difference(sg.box(fm.PLAT_X[0] - 1, y0, 41.0, y1))
    return s


def run():
    d = np.load(SRC); x, cxy, h = d['x'], d['cxy'], float(d['h'])
    o = cxy.min(0); idx = np.round((cxy - o)/h).astype(int); n = idx.max(0) + 1
    img = np.zeros(n); img[tuple(idx.T)] = x
    shape = contour(img, o, h)
    pads = so.unary_union([sg.Point(c).buffer(PAD, 64) for c in fm.STICK_FEET + fm.STICK_BOLTS])
    ribs = so.unary_union([sg.box(fm.PLAT_X[0], s*(fm.Y_JOINT - fm.RIB_T - 2), fm.PLAT_RIB_X[1] + 3, s*(fm.Y_JOINT + 2)) for s in (1, -1)])   # slab over the ribs, 2 mm wider
    sp = space()
    keep = sg.box(-500, -500, 500, 500).difference(sp)
    shape = largest(so.unary_union([shape, pads, ribs]).intersection(sp).buffer(0))
    shape = fair(shape, keep, min_hole=60)
    shape = fair(largest(shape.union(pads.intersection(sp))), keep, min_hole=60)
    # every pad must hang on the truss through members at least MIN_W wide (thinner ones vanish in the check)
    core = shape.buffer(-MIN_W/2, 64)
    core = largest(core) if not core.is_empty else core
    lost = [c for c in fm.STICK_FEET + fm.STICK_BOLTS if not core.buffer(MIN_W/2 + 0.01).contains(sg.Point(c))]
    assert not lost, 'pads not joined by members of %g mm or more: %s' % (MIN_W, lost)
    json.dump(dict(exterior=list(shape.exterior.coords), holes=[list(i.coords) for i in shape.interiors], src=os.path.basename(SRC),
                   thr=THR), open(fm.PLAT_PROFILE_FILE, 'w'))
    print('platform outline %.0f cm2, %d windows, volume %.0f cm3 (slab, without ribs)' % (shape.area/100, len(shape.interiors), shape.area*fm.PLAT_D/1000))
    import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
    fig, ax = plt.subplots(figsize=(9, 7))
    ax.imshow(img.T, origin='lower', extent=(o[0] - h/2, o[0] + (n[0] - .5)*h, o[1] - h/2, o[1] + (n[1] - .5)*h), cmap='Greens', alpha=.6, vmin=0, vmax=1)
    ax.plot(*shape.exterior.xy, color='#D85A30')
    for i in shape.interiors: ax.plot(*i.xy, color='#D85A30')
    for c in fm.STICK_FEET: ax.add_patch(plt.Circle(c, fm.FOOT_D/2, fill=False, color='C0'))
    for c in fm.STICK_BOLTS: ax.add_patch(plt.Circle(c, 3.25, fill=False, color='C3'))
    ax.set_aspect('equal'); ax.grid(alpha=.3); ax.set_title('platform outline (top view, X toward the user)')
    plt.tight_layout(); plt.savefig('platform_outline.png', dpi=90)


if __name__ == '__main__':
    run()
