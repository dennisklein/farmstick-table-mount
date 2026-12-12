"""3D frame check of the platform truss (frame3d.py, 3 mm voxels) with the CAD x-brace: every
load case of loads.py (deployed), bearing tilt free, infill modulus low and high. The stick
bears on its 8 feet and 2 bolts. Also the stick bolts: tension from the tipping moment about
the feet (hand calculation). Writes platform_verify.json (read by hand_calcs.py)."""
import sys, os, json, time, math, numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import frame3d as F
from brace_verify import cad_mask
from loads import CASES, CHECKS, with_weight, combine, resultant, FRAME_CG
fm = F.fm


def bolt_tension(names):
    """Largest stick-bolt tension (N): the base tips about the line through the two outermost feet
    on the side away from the load; the bolt furthest from that line holds the moment the weight
    and the feet cannot (rigid base, rubber feet carry only compression)."""
    loads = [l for l in combine(names) if tuple(l[1]) != tuple(FRAME_CG)]     # loads on the stick only
    worst = 0.0
    feet = np.array(fm.STICK_FEET); bolts = np.array(fm.STICK_BOLTS)
    c = np.array([fm.STICK_XC, 0.0])
    for a in np.radians(np.arange(0, 360, 15)):       # tipping edge: the support line of the feet in direction a
        d = np.array([math.cos(a), math.sin(a)])
        s = (feet - c) @ d; e = s.max()                  # distance of the edge from the centre
        Fv, M = resultant(loads, (fm.STICK_XC + e*d[0], e*d[1], fm.PLAT_TOP))
        # moment about the edge (axis along the edge, horizontal): positive = tips the base over it
        axis = np.array([-d[1], d[0], 0.0])
        m = float(M @ axis)
        if m <= 0: continue
        lever = e - (bolts - c) @ d
        worst = max(worst, m/lever.max())
    return worst


def run():
    out = {}
    runs = [(n, with_weight(n)) for n in list(CASES) + list(CHECKS)]
    g = F.Grid(3.0)
    brace = cad_mask(g)[0]
    for ei in F.mat.E_INFILL:
        t = time.time()
        m = F.build(brace, fm.XB_HOLES, tilt=False, e_infill=ei)
        res = F.solve_all(m, runs)
        key = 'infill %g MPa' % ei
        out[key] = {r['case']: dict(grip_mm=round(r['grip_mm'], 2), vm_platform=round(r['vm_platform'], 1), vmax_platform=round(r['vmax_platform'], 1),
                                    vm_plates=round(r['vm_plates'], 1)) for r, u in res}
        print('%s: %d dofs, %.0f s' % (key, m.ndof, time.time() - t))
        for r, u in res:
            print('   %-40s grip %5.2f mm   platform %4.1f (max %4.1f) MPa   plates %4.1f' % (r['case'], r['grip_mm'], r['vm_platform'], r['vmax_platform'], r['vm_plates']))
    out['stick_bolt_N'] = {n: round(bolt_tension(names), 1) for n, names in runs}
    print('stick bolt tension (N):', out['stick_bolt_N'])
    json.dump(out, open('platform_verify.json', 'w'), indent=1)
    return out


if __name__ == '__main__':
    run()
