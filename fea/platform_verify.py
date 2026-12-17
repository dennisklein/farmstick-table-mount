"""3D frame check of the platform truss (frame3d.py, 3 mm voxels) with the CAD x-brace: every
load case of loads.py (deployed), bearing tilt free, infill modulus low and high. The stick
bears on its 8 feet and 2 bolts. Also the stick bolts: tension from the tipping moment about
the feet (hand calculation); and the force in each x-brace bolt (frame3d.bond_forces).
Writes platform_verify.json (read by hand_calcs.py)."""
import sys, os, json, time, math, numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import frame3d as F
from brace_verify import cad_mask
from loads import CASES, CHECKS, with_weight, combine, resultant, FRAME_CG
fm = F.fm


def bolt_tension(names, mirror=False):
    """Largest stick-bolt tension (N): the base tips about the line through the two outermost feet
    on the side away from the load; the bolt furthest from that line holds the moment the weight
    and the feet cannot (rigid base, rubber feet carry only compression)."""
    loads = [l for l in combine(names) if tuple(l[1]) != tuple(FRAME_CG)]     # loads on the stick only
    if mirror:
        loads = [((f[0], -f[1], f[2]), (p[0], -p[1], p[2])) for f, p in loads]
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


MIRRORED = ('LC4 side 40 N', 'LC9 side 100 N at the grip top', 'LC10 misuse 300 N on a front corner')


def solve(m, runs):
    """frame3d.solve_all plus the side and corner cases mirrored to the W (-Y)."""
    import scipy.sparse.linalg as spl
    from platform_topo import load_vector
    lu = spl.splu(m.assemble(), permc_spec='MMD_AT_PLUS_A')
    out = []
    for name, names in runs + [(n + ', to W', with_weight(n)) for n in MIRRORED]:
        u = lu.solve(load_vector(m, names, name.endswith(', to W')))
        gd = F.grip_disp(m, u); vm = F.von_mises(m, u)
        r = dict(case=name, grip=gd.tolist(), grip_mm=float(np.linalg.norm(gd)))
        for pn in m.names:
            sel = m.pid == m.names.index(pn)
            r['vm_' + pn] = float(np.percentile(vm[sel], 99.5)); r['vmax_' + pn] = float(vm[sel].max())
        out.append((r, u))
    return out


def run():
    out = {}
    runs = [(n, with_weight(n)) for n in list(CASES) + list(CHECKS)]
    g = F.Grid(3.0)
    brace = cad_mask(g)[0]
    for ei in F.mat.E_INFILL:
        t = time.time()
        m = F.build(brace, fm.XB_HOLES, tilt=False, e_infill=ei)
        res = solve(m, runs)
        key = 'infill %g MPa' % ei
        out[key] = {r['case']: dict(grip_mm=round(r['grip_mm'], 2), vm_platform=round(r['vm_platform'], 1), vmax_platform=round(r['vmax_platform'], 1),
                                    vm_plates=round(r['vm_plates'], 1)) for r, u in res}
        # x-brace bolts: tension (the plate pulls the flange outward, along the bolt) and shear, worst bolt
        xb = {}
        for r, u in res:
            fs = F.bond_forces(m, u, 'brace', fm.XB_HOLES, 7.5)
            xb[r['case']] = dict(tension=round(max(max(sg*f[1], 0.0) for _, sg, f in fs), 1),
                                 shear=round(max(math.hypot(f[0], f[2]) for _, _, f in fs), 1))
        out[key + ' x-brace bolts N'] = xb
        print('%s: %d dofs, %.0f s' % (key, m.ndof, time.time() - t))
        for r, u in res:
            print('   %-40s grip %5.2f mm   platform %4.1f (max %4.1f) MPa   plates %4.1f   x-brace bolt %5.0f / %5.0f N (tension / shear)' %
                  (r['case'], r['grip_mm'], r['vm_platform'], r['vmax_platform'], r['vm_plates'], xb[r['case']]['tension'], xb[r['case']]['shear']))
    out['stick_bolt_N'] = {n: round(float(bolt_tension(names)), 1) for n, names in runs}
    out['stick_bolt_N'].update({n + ', to W': round(float(bolt_tension(with_weight(n), True)), 1) for n in MIRRORED})
    print('stick bolt tension (N):', out['stick_bolt_N'])
    json.dump(out, open('platform_verify.json', 'w'), indent=1)
    return out


if __name__ == '__main__':
    run()
