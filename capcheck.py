"""Cap and deploy-stop check in the X-Z plane (fast, no meshes): where the cap comes to rest on
the tabletop for a range of tabletop thicknesses, the spring chain (length, force, closing torque,
energy) over the cap travel, and the angle of the deploy stop. Exits 1 if a limit is broken."""
import sys, math, json; sys.path.insert(0, '.')
import foldmount as fm, shapely.geometry as sg, shapely.affinity as sa

STOP_CLOSED = -3.5                      # cap closed stop (lug on the plate), check.py measures it
TIP_X = -45.0                           # rear end of the cap bridge (where a finger lifts it)


def rot(g, a, c):                       # world rotation about +Y by a deg = clockwise in X-Z
    return sa.rotate(g, -a, origin=c)


def cap_section():
    """Cap bridge (PLA) and TPU pad, section at y = 0."""
    z0, p, g = fm.CAP_Z0, fm.PAD, fm.PAD['gap']
    t = fm.CAP_TOP
    br = sg.Polygon([(-39, z0), (fm.UP_X[1] - 3, z0), (fm.UP_X[1], z0 + 3), (fm.UP_X[1], z0 + t - 3), (fm.UP_X[1] - 3, z0 + t),
                     (-42, z0 + t), (-45, z0 + t - 3), (-45, z0 + 6)])
    pad = sg.box(p['x0'] + p['lip'] + g, z0 - p['proud'], p['x1'] - p['lip'] - g, z0 + 0.01)
    return br.union(fm.cap_leg_profile()), pad


def rest_angle(dt):
    """Cap angle where it comes to rest on a tabletop dt mm thicker than TOP_T (the frame hangs
    from the underside), and what touches. The spring closes the cap toward STOP_CLOSED."""
    pla, pad = cap_section()
    table = sg.box(-420, -fm.TOP_T, 0, dt)
    hit = lambda a: rot(pla, a, fm.H).intersection(table).area > 1e-4 or rot(pad, a, fm.H).intersection(table).area > 1e-4
    if not hit(STOP_CLOSED):
        return STOP_CLOSED, 'stop (pad does not touch)'
    lo, hi = STOP_CLOSED, 30.0
    for _ in range(40):
        m = (lo + hi) / 2
        lo, hi = (m, hi) if hit(m) else (lo, m)
    a = hi + 1e-3
    p_, g_ = fm.PAD, fm.PAD['gap']
    bot = [list(rot(sg.Point(x, fm.CAP_Z0 - p_['proud']), a, fm.H).coords)[0] for x in (p_['x0'] + p_['lip'] + g_, 0.0)]
    who = 'PLA' if rot(pla, a, fm.H).distance(table) < rot(pad, a, fm.H).distance(table) - 0.01 else 'pad'
    return a, f'{who} touches; pad gap at its rear end {bot[0][1] - dt:.2f} mm, at the table edge {bot[1][1] - dt:.2f} mm'


def spring_len(a):
    c = list(rot(sg.Point(fm.SPR_C), a, fm.H).coords)[0]
    return math.dist(c, fm.SPR_S)


def run():
    ok = True
    print('cap rest on the tabletop (spring closes it):')
    for dt in (-2.0, -1.0, -0.5, 0.0, 0.5, 1.0):
        a, why = rest_angle(dt)
        good = -2.5 <= a <= 1.0 or dt != 0.0
        ok &= good
        print(f'  tabletop {fm.TOP_T + dt:5.1f} mm: rest at {a:5.2f} deg  ({why}){"" if good else "  CHECK"}')
    a_rest = rest_angle(0.0)[0]
    print(f'spring chain: {fm.SPR_N} x in series, free {fm.SPR_FREE} mm, rate {fm.SPR_RATE:.2f} N/mm, initial tension {fm.SPR_FI[0]:.0f}..{fm.SPR_FI[1]:.0f} N')
    rows = []
    for name, a in (('closed stop', STOP_CLOSED), ('at rest', a_rest), ('cap 10', 10), ('cap 20', 20), ('open stop', fm.CAP_OPEN), ('past stop', fm.CAP_OPEN + 1)):
        ln = spring_len(a); e = ln - fm.SPR_FREE
        arm = (spring_len(a + 0.25) - spring_len(a - 0.25)) / math.radians(0.5)     # dL/da = lever about H, > 0 closes
        f = [fi + fm.SPR_RATE * e for fi in fm.SPR_FI]
        rows.append((name, a, ln, e, arm, f))
        print(f'  {name:11s} {a:6.1f} deg  length {ln:5.1f}  stretch {e:5.1f}  lever {arm:5.1f}  force {f[0]:4.1f}..{f[1]:4.1f} N  torque {f[0]*arm:4.0f}..{f[1]*arm:4.0f} N mm')
        if e <= 0.5 or arm <= 2.0:
            ok = False; print('    CHECK: no preload or no closing lever')
        if f[1] > fm.SPR_FLIM + 0.5:
            ok = False; print(f'    CHECK: above {fm.SPR_FLIM} N')
    r = rows[1]
    lift = 2 * r[5][0] * r[4] / (fm.H[0] - TIP_X)
    w = sum((fm.SPR_FI[0] + fm.SPR_RATE * (spring_len(a/10) - fm.SPR_FREE)) * (spring_len(a/10 + 0.05) - spring_len(a/10 - 0.05)) for a in range(int(a_rest*10), int(fm.CAP_OPEN*10)))
    print(f'  lift at the cap\'s rear end to open it: {lift:.1f} N or more (two chains, lowest initial tension, cap weight not counted)')
    print(f'  energy the chain gives back from open to rest: {w/1000:.3f} J per side')
    # deploy stop
    t = fm.upstop_gap()
    plate = sg.Polygon(json.load(open(fm.PROFILE_FILE))['exterior'])
    bump = sg.box(fm.UPSTOP['x0'], fm.PLANK_BOTTOM - t, fm.UPSTOP['x1'], fm.PLANK_BOTTOM)
    a = 0.0
    while a > -20 and rot(plate, a, fm.P).distance(bump) > 0.01: a -= 0.05
    good = abs(a - fm.UPSTOP['angle']) < 0.3
    ok &= good
    print(f'deploy stop: bumper {t:.1f} mm high under the plank, plate meets it at {a:.2f} deg{"" if good else "  CHECK"}')
    return ok


if __name__ == '__main__':
    ok = run()
    print('ALL OK' if ok else 'CAP CHECK FAILED')
    sys.exit(0 if ok else 1)
