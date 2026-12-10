"""Deflection budget at the grip: what each part of the load path adds, as ranges.

The 2D plate value (verify.py) is one plate on rigid pins. The grip moves more than that:
  frame     side plates, platform, brace and their bolted joints (3D model, frame3d.py)
  hanger    the hanger gives at the pivot and at the plunger (2D FE, hanger_fe.py)
  bushing   the TPU bushing under the plunger pin (spring in the 3D model)
  cap       pad, bridge and legs of the cap, when the cap hook carries the load
Ranges come from the infill modulus (materials.E_INFILL), the TPU modulus and the bearing tilt
(free or held). Not in the budget: desk bridge, tabletop, the stick's own base, and the free
play of the pin in its guide (hand_calcs.py gives that). Writes budget.json.
About 10 minutes on 3 cores; `python3 budget.py --reuse` keeps the 3D runs of budget.json and
only redoes the 2D parts and the sums."""
import sys, os, json, time, multiprocessing, numpy as np
from concurrent.futures import ProcessPoolExecutor
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import materials as mat, cap_path as cap
from loads import CASES, FOLDED, GRIP_HAND, with_weight
LC4, LC5, LC6 = 'LC4 side 40 N', 'LC5 hand resting 60 N down', 'LC6 misuse 300 N on front edge'
LO, HI = mat.E_INFILL
SP = cap.share_range()                                  # spring sets: low = stiff bushing, high = soft bushing
_, _, CAP_E = cap.link()

# 3D runs: name -> build options (frame3d.build) and the load cases to report
RUNS = {
 'pins, infill low, tilt free':   dict(e_infill=LO, tilt=False),
 'pins, infill low, tilt held':   dict(e_infill=LO, tilt=True),
 'pins, infill high, tilt free':  dict(e_infill=HI, tilt=False),
 'pins, infill high, tilt held':  dict(e_infill=HI, tilt=True),
 'pins + bushing, soft':          dict(e_infill=LO, tilt=False, k_plunger=SP['high']['k_pin']),
 'pins + bushing, stiff':         dict(e_infill=HI, tilt=True, k_plunger=SP['low']['k_pin']),
 'cap, infill low':               dict(e_infill=LO, tilt=False, plunger=(), cap=tuple(CAP_E)),
 'cap, infill high':              dict(e_infill=HI, tilt=True, plunger=(), cap=tuple(CAP_E)),
 'rigid platform':                dict(e_infill=HI, tilt=False, E_scale={'platform': 1e3}),
 'rigid plates':                  dict(e_infill=HI, tilt=False, E_scale={'plates': 1e3}),
 'one pin engaged':               dict(e_infill=HI, tilt=False, plunger=(1,)),
 'folded':                        dict(e_infill=HI, tilt=False, pin_at='Q'),
}


def run3d(name):
    import frame3d as F, brace_verify as BV
    g = F.Grid(3.0); mask, _ = BV.cad_mask(g, fn='/tmp/xbrace_%d.stl' % os.getpid())
    m = F.build(mask, F.fm.XB_HOLES, **RUNS[name])
    runs = [(n, with_weight(n)) for n in (FOLDED if name == 'folded' else CASES)]
    return name, {r['case']: dict(grip=r['grip'], grip_mm=r['grip_mm'], **{k: v for k, v in r.items() if k.startswith('v')}) for r, u in F.solve_all(m, runs)}


def support_motion():
    """What the hanger's give adds at the grip: both plates follow their hanger as rigid bodies,
    the platform follows the two plates. From the 2D plate reactions on both sides, for the two
    support models of the hanger (bolts only: soft; contact with bridge and plank: stiff)."""
    import verify as V, hanger_fe as HF, foldmount as fm
    shape, _ = V.section(fm.side_plate(+1, True)); mask = V.shape_mask(shape); E = V.emod(mask)
    out = {}
    for kind in ('pins', 'cap'):
        S = V.Solver(V.g, E, fm.PL_T, V.supports(kind))
        for case in (LC4, LC5):
            mot = {False: {}, True: {}}
            for sd in (1, -1):
                U, reac = S(V.bolt_loads(with_weight(case), sd)[0])
                fk = -reac[1] if kind == 'pins' else np.zeros(2)
                for contact in mot: mot[contact][sd] = HF.plate_motion(HF.response(-reac[0], fk, contact))
            out[kind + ', ' + case] = sorted(float(np.linalg.norm(grip_from_plates(mo, fm))) for mo in mot.values())
    return out


def grip_from_plates(mot, fm):
    """Grip movement (x, y, z) when plate +1 and plate -1 move as rigid bodies in their planes
    (movement at P, rotation about P) and the platform follows as a rigid body."""
    B = np.mean(np.array(fm.PL_HOLES), axis=0); P = np.array(fm.P); YP = fm.Y_IN + fm.PL_T/2
    uB = {s: uP + w*np.array([(B - P)[1], -(B - P)[0]]) for s, (uP, w) in mot.items()}
    t = (uB[1] + uB[-1])/2; wy = (mot[1][1] + mot[-1][1])/2
    wx = (uB[1][1] - uB[-1][1])/(2*YP); wz = -(uB[1][0] - uB[-1][0])/(2*YP)
    r = np.array([GRIP_HAND[0] - B[0], 0.0, GRIP_HAND[2] - B[1]])
    return np.array([t[0], 0.0, t[1]]) + np.cross([wx, wy, wz], r)


def main(reuse=False):
    t0 = time.time(); fn = os.path.join(HERE, 'budget.json')
    if reuse:
        R = json.load(open(fn))['runs']
    else:
        # spawn: this module has already used the CAD kernel (cap_path), and a forked copy of it can hang
        with ProcessPoolExecutor(max_workers=min(3, os.cpu_count() or 1), mp_context=multiprocessing.get_context('spawn')) as ex:
            R = dict(ex.map(run3d, RUNS))
    import foldmount as fm
    sup = support_motion()
    mm = lambda name, case: R[name][case]['grip_mm']
    rng = lambda vals: [round(float(min(vals)), 2), round(float(max(vals)), 2)]
    pins = ['pins, infill low, tilt free', 'pins, infill low, tilt held', 'pins, infill high, tilt free', 'pins, infill high, tilt held']
    bush = ['pins + bushing, soft', 'pins + bushing, stiff']
    # cap: stretch of the cap path under the leg forces of the 2D FE, turned into grip movement
    ver = json.load(open(os.path.join(HERE, 'verify.json')))[1]
    capN = 2*[o['cap_N'] for o in ver['res_cap'] if o['case'] == LC5][0]
    r_, C_, e_ = cap.link(0.0, capN); gl = np.hypot(GRIP_HAND[0] - fm.P[0], GRIP_HAND[2] - fm.P[1])/cap.arm(e_)
    kc = [cap.stiffness(capN, e_, C_, r_, mat.E_TPU[1], HI)[0], cap.stiffness(capN, e_, C_, r_, mat.E_TPU[0], LO)[0]]
    capmm = [capN/kc[0]*gl, capN/kc[1]*gl]
    fr5, fr4 = rng([mm(n, LC5) for n in pins]), rng([mm(n, LC4) for n in pins])
    b5 = [min(mm(n, LC5) for n in bush) - fr5[0], max(mm(n, LC5) for n in bush) - fr5[1]]
    b4 = [min(mm(n, LC4) for n in bush) - fr4[0], max(mm(n, LC4) for n in bush) - fr4[1]]
    c5 = rng([mm(n, LC5) for n in ('cap, infill low', 'cap, infill high')])
    h5, h4, hc5 = sup['pins, ' + LC5], sup['pins, ' + LC4], sup['cap, ' + LC5]
    r2 = lambda v: [round(float(v[0]), 2), round(float(v[1]), 2)]
    rows = {                                              # column -> part of the load path -> [low, high] mm at the grip
     'hand 60 N, pins carry':  dict(frame=fr5, hanger=r2(h5), bushing=r2(b5)),
     'hand 60 N, cap carries': dict(frame=c5, hanger=r2(hc5), cap=r2(capmm)),
     'side 40 N':              dict(frame=fr4, hanger=r2(h4), bushing=r2(b4)),
    }
    out = dict(rows=rows, total={k: [round(sum(v[i] for v in ps.values()), 1) for i in (0, 1)] for k, ps in rows.items()},
               plate_2d=dict(pins=[o['grip_mm'] for o in ver['res'] if o['case'] == LC5][0], cap=[o['grip_mm'] for o in ver['res_cap'] if o['case'] == LC5][0]),
               split=dict(all=mm('pins, infill high, tilt free', LC4), rigid_platform=mm('rigid platform', LC4), rigid_plates=mm('rigid plates', LC4),
                          all_hand=mm('pins, infill high, tilt free', LC5), rigid_platform_hand=mm('rigid platform', LC5), rigid_plates_hand=mm('rigid plates', LC5)),
               one_pin={c: mm('one pin engaged', c) for c in (LC5, LC6)}, both_pins={c: mm('pins, infill high, tilt free', c) for c in (LC5, LC6)},
               folded={c: R['folded'][c]['grip_mm'] for c in FOLDED},
               misuse=rng([mm(n, LC6) for n in pins]), springs=SP, runs=R)
    json.dump(out, open(fn, 'w'), indent=1)
    print('DEFLECTION BUDGET at the grip (mm, low to high)   %.0f s' % (time.time() - t0))
    for k, ps in rows.items():
        print(' ' + k)
        for p, v in ps.items(): print('   %-10s %5.2f to %5.2f' % (p, *v))
        print('   %-10s %5.1f to %5.1f' % ('total', *out['total'][k]))
    print(' 2D plate alone, 60 N hand: pins %.2f mm, cap %.2f mm' % (out['plate_2d']['pins'], out['plate_2d']['cap']))
    s = out['split']; print(' side 40 N: all parts elastic %.1f mm, platform rigid %.1f, plates rigid %.1f' % (s['all'], s['rigid_platform'], s['rigid_plates']))
    print(' one pin engaged: 60 N hand %.1f mm (both pins %.1f), 300 N misuse %.1f mm (%.1f)' % (out['one_pin'][LC5], out['both_pins'][LC5], out['one_pin'][LC6], out['both_pins'][LC6]))
    print(' folded: ' + ', '.join('%s %.1f mm' % (c, v) for c, v in out['folded'].items()))
    return out


if __name__ == '__main__':
    main(reuse='--reuse' in sys.argv)
