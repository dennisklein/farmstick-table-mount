"""Cap and deploy-stop check in the X-Z plane (fast, no meshes): where the cap comes to rest on
the tabletop for a range of tabletop thicknesses, the spring chain (length, force, closing torque,
energy) over the cap travel, and the angle of the deploy stop. Exits 1 if a limit is broken."""
import sys, math, json; sys.path.insert(0, '.')
import foldmount as fm, shapely.geometry as sg, shapely.affinity as sa

STOP_CLOSED = -3.5                      # cap closed stop (lug on the plate), check.py measures it
TIP_X = -45.0                           # rear end of the cap bridge (where a finger lifts it)


def rot(g, a, c):                       # world rotation about +Y by a deg = clockwise in X-Z
    return sa.rotate(g, -a, origin=c)


MU_MAX = 0.30                           # friction the hook may need at its contact, 38.5-41 mm (TPU on wood: about 0.4-0.8)
MU_NOM = 0.25                           # the same for 39.5-40.5 mm
LEG_CLEAR = 1.0                         # cap leg to the front face of the tabletop, at rest
DT = (-1.5, -1.0, -0.5, 0.0, 0.5, 1.0)  # tabletop thickness - TOP_T


def cap_section():
    """Cap (PLA: bridge and legs), TPU pad body and TPU land; section at y = 0, cap at 0 deg."""
    z0, p, g = fm.CAP_Z0, fm.PAD, fm.PAD['gap']
    t = fm.CAP_TOP
    br = sg.Polygon([(-39, z0), (fm.UP_X[1] - 3, z0), (fm.UP_X[1], z0 + 3), (fm.UP_X[1], z0 + t - 3), (fm.UP_X[1] - 3, z0 + t),
                     (-42, z0 + t), (-45, z0 + t - 3), (-45, z0 + 6)])
    zb = z0 - p['proud']
    pad = sg.box(p['x0'] + p['lip'] + g, zb, p['x1'] - p['lip'] - g, z0 + 0.01)
    x1, x0 = fm.PAD_LAND_X1, fm.PAD_LAND_X1 - p['land_l']
    hr = p['land_h'] - p['land_l'] * math.tan(math.radians(p['land_tilt']))
    land = sg.Polygon([(x0, zb + 0.01), (x1, zb + 0.01), (x1, zb - p['land_h'] + 0.5), (x1 - 0.5, zb - p['land_h']), (x0, zb - hr)])
    return br.union(fm.cap_leg_profile()), pad, land


def table(dt, dx=0.0):
    """Tabletop dt mm thicker than TOP_T (the frame hangs from the underside, so the top moves up),
    edge moved dx mm forward."""
    t = sa.translate(fm.table_section(), dx, dt)
    return t.union(sg.box(-420, fm.UNDER, fm.EDGE_BOT_X + dx, fm.UNDER + dt + 0.01)) if dt > 0 else t


def need_mu(tb, c):
    """Friction the hook needs at contact c: the cap is a two-force link, so the contact force points
    from H to c; tan of its angle to the table's surface normal at c (on the round-over too)."""
    ring = list(tb.exterior.coords)
    i = min(range(len(ring) - 1), key=lambda k: sg.LineString(ring[k:k + 2]).distance(c))
    (x0, z0), (x1, z1) = ring[i], ring[i + 1]
    t = math.atan2(z1 - z0, x1 - x0)
    n = (-math.sin(t), math.cos(t))
    if n[1] < 0: n = (-n[0], -n[1])                       # outward normal of the top side points up
    f = (c.x - fm.H[0], c.y - fm.H[1])
    cos_ = (f[0]*n[0] + f[1]*n[1]) / math.hypot(*f)
    return math.tan(math.acos(max(-1.0, min(1.0, cos_))))


def rest(dt, dx=0.0):
    """Where the spring lays the cap on the tabletop: angle, the part that touches, the contact
    point, the friction the hook needs there, and the gap from the cap legs to the front face."""
    from shapely.ops import nearest_points
    pla, pad, land = cap_section()
    tb = table(dt, dx)
    parts = (('PLA', pla), ('pad', pad), ('land', land))
    hit = lambda a: any(rot(g, a, fm.H).intersection(tb).area > 1e-4 for _, g in parts)
    if not hit(STOP_CLOSED):
        return dict(a=STOP_CLOSED, who='none (closed stop)', x=None, mu=None, leg=None)
    lo, hi = STOP_CLOSED, 30.0
    for _ in range(40):
        m = (lo + hi) / 2
        lo, hi = (m, hi) if hit(m) else (lo, m)
    a = hi + 1e-3
    d = {n: rot(g, a, fm.H).distance(tb) for n, g in parts}
    who = min(d, key=d.get)
    c = nearest_points(rot(dict(parts)[who], a, fm.H), tb)[1]
    mu = need_mu(tb, c)
    leg = rot(fm.cap_leg_profile(), a, fm.H).distance(sa.translate(fm.table_section(), dx, 0).difference(sg.box(-420, -3, 50, 50)))
    return dict(a=a, who=who, x=c.x, mu=mu, leg=leg)


def spring_len(a):
    c = list(rot(sg.Point(fm.SPR_C), a, fm.H).coords)[0]
    return math.dist(c, fm.SPR_S)


def mounts():
    """Each mount over its measured edge (MOUNTS: bottom and top edge ranges along the mount's width,
    the top edge 4 mm or more behind the bottom one) and tabletops 39.5 to 40.5 mm, with its own pad."""
    ok, keep = True, (fm.EDGE_TOP_X, fm.EDGE_BOT_X, fm.PAD_LAND_X1)
    print('measured edges, each mount with its own pad (tabletop 39.5-40.5 mm):')
    for m, e in fm.MOUNTS.items():
        fm.PAD_LAND_X1 = fm.pad_land_x1(m)
        rows = []
        for bot in e['bot']:
            for top in e['top']:
                if top > bot - 4.0: continue
                fm.EDGE_BOT_X, fm.EDGE_TOP_X = bot, top
                rows += [(rest(dt), bot, top, dt) for dt in (-0.5, 0.0, 0.5)]
        bad = [w for w in rows if w[0]['who'] != 'land' or w[0]['mu'] > MU_MAX or w[0]['leg'] < LEG_CLEAR]
        mu = max(rows, key=lambda w: w[0]['mu']); leg = min(rows, key=lambda w: w[0]['leg'])
        print(f'  {m}: land front at x {fm.PAD_LAND_X1:.0f}; friction needed {min(w[0]["mu"] for w in rows):.2f} to {mu[0]["mu"]:.2f}'
              f' (worst: top edge {mu[2]:.0f}, bottom {mu[1]:.0f}, tabletop {fm.TOP_T + mu[3]:.1f} mm);'
              f' cap leg at least {leg[0]["leg"]:.1f} mm from the edge (bottom edge {leg[1]:.0f})' + ('' if not bad else f'  CHECK ({len(bad)} cases)'))
        ok &= not bad
    fm.EDGE_TOP_X, fm.EDGE_BOT_X, fm.PAD_LAND_X1 = keep
    return ok


def run():
    ok = True
    print(f'cap rest on the tabletop (spring closes it); modelled edge: top x = {fm.EDGE_TOP_X}, bottom x = {fm.EDGE_BOT_X}:')
    for dt in DT:
        r = rest(dt)
        good = r['who'] == 'land' and r['mu'] <= (MU_NOM if abs(dt) <= 0.5 else MU_MAX) and r['leg'] >= LEG_CLEAR
        ok &= good
        print(f'  tabletop {fm.TOP_T + dt:4.1f} mm: rest {r["a"]:5.2f} deg on {r["who"]:4s}'
              + (f' at x {r["x"]:6.1f}, friction needed {r["mu"]:.2f}, cap leg {r["leg"]:4.1f} mm from the edge' if r['x'] is not None else '')
              + ('' if good else '  CHECK'))
    ok &= mounts()
    a_rest = rest(0.0)['a']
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
