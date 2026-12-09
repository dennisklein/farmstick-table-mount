"""3D frame check of the x-brace (frame3d.py, 3 mm voxels): no brace, the v5 brace and the
current CAD brace (voxelised from foldmount.xbrace()), all load cases, bearing tilt free
(608 as a pin) and held. Writes brace_verify.json."""
import sys, os, json, time, numpy as np, trimesh, cadquery as cq, shapely, shapely.ops
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import frame3d as F
fm = F.fm


def cad_mask(g, fn='/tmp/xbrace_cad.stl'):
    cq.exporters.export(fm.xbrace(), fn, tolerance=0.05, angularTolerance=0.1)
    m = trimesh.load(fn)
    lo, hi = m.bounds
    mask = np.zeros(len(g.c), bool)
    for z in np.unique(g.c[:, 2]):                     # slice at each cell-centre height, test the centres in 2D
        if not lo[2] < z < hi[2]: continue
        sec = m.section(plane_origin=[0, 0, z], plane_normal=[0, 0, 1])
        if sec is None: continue
        area = shapely.Polygon()
        for p in sec.to_planar(to_2D=np.eye(4))[0].polygons_closed:     # even-odd: loops inside loops are holes
            if p is not None: area = area.symmetric_difference(p)
        idx = np.where(np.abs(g.c[:, 2] - z) < 1e-6)[0]
        idx = idx[(g.c[idx, 0] > lo[0]) & (g.c[idx, 0] < hi[0]) & (g.c[idx, 1] > lo[1]) & (g.c[idx, 1] < hi[1])]
        mask[idx] = shapely.contains_xy(area, g.c[idx, 0], g.c[idx, 1])
    return mask, m.volume/1000


def run():
    out = {}
    g = F.Grid(3.0)
    new, vol_new = cad_mask(g)
    braces = [('no brace', None, 0.0), ('v5 brace', F.old_brace_mask(g), 16.8), ('new brace', new, vol_new)]
    for tilt in (False, True):
        for label, mask, vol in braces:
            t = time.time()
            m = F.build(mask, fm.XB_HOLES, tilt=tilt)
            res = solve_all_quiet(m)
            key = '%s, tilt %s' % (label, 'held' if tilt else 'free')
            out[key] = dict(cad_volume_cm3=round(vol, 1), voxels_cm3=round(0 if mask is None else float((m.pid == 2).sum())*27/1000, 1),
                            cases={r['case']: dict(grip_mm=round(r['grip_mm'], 2), **{k: round(v, 1) for k, v in r.items() if k.startswith('vm_')}) for r in res})
            print('%-26s %5.1f cm3  %4.0fs' % (key, vol, time.time() - t))
            for r in res:
                print('   %-30s grip %5.2f mm   %s' % (r['case'], r['grip_mm'], '  '.join('%s %.1f' % (k[3:], v) for k, v in r.items() if k.startswith('vm_'))))
    json.dump(out, open('brace_verify.json', 'w'), indent=1)
    return out


def solve_all_quiet(m):
    return [r for r, u in F.solve_all(m)]


if __name__ == '__main__':
    run()
