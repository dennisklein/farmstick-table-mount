"""Check every screw and bolt in the assembly (asm/*.stl from check.py, deployed pose):
- head: the space the head (and washer) needs, plus a straight column for the key, is free of material;
- shank: the hole along the shank is open through every printed part (finds holes that a boolean lost);
- fold sweep 0-140 deg: heads on the moving frame clear the fixed parts.
Exits 1 on a hit. Run by `make check` after check.py."""
import sys, math, numpy as np, trimesh
sys.path.insert(0, '.'); import foldmount as fm

SKIP = {'table', 'plank', 'stick', 'tpu_pad'}               # the screws go into these (or it is a viewer-only part)
FIXED = ['hanger_L', 'hanger_R', 'desk_bridge', 'pivot_tube', 'cable_clip', 'upstop_L', 'upstop_R',
         'plunger_L', 'plunger_R', 'table', 'plank']           # obstacles in the fold sweep (knobs and pins are parked there)
EPS = 0.5                                                      # mm3: tolerance for tessellation
R6H, R3H = 5.9, 2.7                                            # M6 washer (DIN 125, OD 12) / M3 socket head (dk 5.5), radius
R6S, R3S = 2.9, 1.4                                            # shank radius: under the 6.5 / 3.4 clearance holes
KEY6, KEY3 = 25.0, 12.0                                        # head + straight key access, from the seat
HEAD6, HEAD3 = 6.0 + 1.6, 3.0                                  # head height (+ washer): what moves in the fold sweep
MOVING = ('frame', 'cap')


def cyl(a, b, r):
    return trimesh.creation.cylinder(radius=r, segment=[a, b], sections=48)


def cone(a, b, ra, rb):
    """Frustum from a (radius ra) to b (radius rb)."""
    a, b = np.asarray(a, float), np.asarray(b, float)
    h = np.linalg.norm(b - a); n = 48
    t = np.linspace(0, 2*math.pi, n, endpoint=False)
    ring = lambda r, z: np.c_[r*np.cos(t), r*np.sin(t), np.full(n, z)]
    v = np.vstack([ring(ra, 0), ring(rb, h), [[0, 0, 0], [0, 0, h]]])
    f = []
    for i in range(n):
        j = (i + 1) % n
        f += [[i, j, n + j], [i, n + j, n + i], [2*n, j, i], [2*n + 1, n + i, n + j]]
    m = trimesh.Trimesh(v, f)
    m.apply_transform(trimesh.geometry.align_vectors([0, 0, 1], (b - a)/h)); m.apply_translation(a)
    m.fix_normals()
    return m


def fasteners(key=True):
    """(name, moves with, head solid, shank solid); key = False: the head alone, without the key access"""
    k6, k3 = (KEY6, KEY3) if key else (HEAD6, HEAD3)
    out = []
    zb = fm.UNDER - fm.BRIDGE_T
    for i, (x, y) in enumerate(fm.BRIDGE_SCREWS):     # M6x30 countersunk, from below into the tabletop
        head = trimesh.boolean.union([cone((x, y, zb + 2.9), (x, y, zb), 3.0, R6H), cyl((x, y, zb + 0.01), (x, y, zb - k6), R6H)], engine='manifold')
        out.append((f'S{i+1} bridge screw', None, head, cyl((x, y, zb + 2.9), (x, y, fm.UNDER), R6S)))
    for sg in (1, -1):
        sd = 'R' if sg > 0 else 'L'
        for i, (bx, bz) in enumerate(fm.BRIDGE_BOLTS):   # M6x25, cheek -> hanger insert
            y = sg*fm.CHEEK_Y1
            out.append((f'bridge bolt {sd}{i}', None, cyl((bx, y, bz), (bx, y + sg*k6, bz), R6H),
                        cyl((bx, y, bz), (bx, y - sg*(fm.BRIDGE_BOLT_L - fm.WASHER6_T), bz), R6S)))
        for i, (hx, hz) in enumerate(fm.PL_HOLES):       # M6x20, plate -> platform rib insert
            y = sg*fm.Y_OUT
            out.append((f'platform bolt {sd}{i}', 'frame', cyl((hx, y, hz), (hx, y + sg*k6, hz), R6H),
                        cyl((hx, y, hz), (hx, y - sg*(20.0 - fm.WASHER6_T), hz), R6S)))
        for i, (hx, hz) in enumerate(fm.XB_HOLES):       # M6x12 in the plate counterbore -> x-brace flange insert
            y = sg*(fm.Y_OUT - fm.XB_CB[1])
            out.append((f'x-brace bolt {sd}{i}', 'frame', cyl((hx, y, hz), (hx, y + sg*k6, hz), R6H),
                        cyl((hx, y, hz), (hx, y - sg*(12.0 - fm.WASHER6_T), hz), R6S)))
        for i, x in enumerate(fm.BR_X):                  # M3x12, cap leg counterbore -> cap bridge insert
            y = sg*(fm.Y_KN0 + fm.CAPLEG_T - 3.0)
            out.append((f'cap bridge screw {sd}{i}', 'cap', cyl((x, y, fm.BR_Z), (x, y + sg*k3, fm.BR_Z), R3H),
                        cyl((x, y, fm.BR_Z), (x, y - sg*12.0, fm.BR_Z), R3S)))
        for i, (dx, dz) in enumerate(fm.PL_INS):         # M3x8, plunger housing flange -> hanger insert
            x, z = fm.K[0] + dx, fm.K[1] + dz; y = sg*(fm.Y_KN0 + fm.KN_T + 4.0)
            out.append((f'plunger screw {sd}{i}', None, cyl((x, y, z), (x, y + sg*k3, z), R3H),
                        cyl((x, y, z), (x, y - sg*8.0, z), R3S)))
        y = sg*(fm.SPR_Y + 3.0)                          # spool screws: head on the spool, outside the spring plane
        out.append((f'plate spool screw {sd}', 'frame', cyl((fm.SPR_S[0], y, fm.SPR_S[1]), (fm.SPR_S[0], y + sg*k3, fm.SPR_S[1]), R3H), None))
        out.append((f'cap spool screw {sd}', 'cap', cyl((fm.SPR_C[0], y, fm.SPR_C[1]), (fm.SPR_C[0], y + sg*k3, fm.SPR_C[1]), R3H), None))
    x1 = fm.BRIDGE_X[1]; xf = x1 - fm.ANCHOR_T
    for i, (ay, az) in enumerate(fm.ANCHOR_BOLTS):      # M6x25, flange -> wood insert in the plank
        out.append((f'anchor bolt A{i+1}', None, cyl((xf, ay, az), (xf - k6, ay, az), R6H), cyl((xf, ay, az), (x1, ay, az), R6S)))
    zs = fm.PLAT_TOP - fm.STICK_CB[1]
    for i, (bx, by) in enumerate(fm.STICK_BOLTS):       # M6x16 from below, head in the platform counterbore
        out.append((f'stick bolt {i}', 'frame', cyl((bx, by, zs), (bx, by, zs - k6), R6H), cyl((bx, by, zs), (bx, by, fm.PLAT_TOP), R6S)))
    return out


def hit(a, b):
    ba, bb = a.bounds, b.bounds
    if (ba[1] < bb[0]).any() or (bb[1] < ba[0]).any():
        return 0.0
    i = trimesh.boolean.intersection([a, b], engine='manifold')
    return 0.0 if len(i.faces) == 0 else i.volume


def run():
    import glob, os
    M = {os.path.basename(f)[:-4]: trimesh.load(f) for f in glob.glob('asm/*.stl')}
    if 'desk_bridge' not in M:
        print('asm/*.stl missing: run check.py first'); return False
    parts = {k: m for k, m in M.items() if k not in SKIP}
    ok = True
    print('screw heads (head + washer + key access) and shank holes, deployed (mm3 of material in the way)')
    for name, mv, head, shank in fasteners():
        hh = {k: hit(head, m) for k, m in parts.items()}
        sh = {k: hit(shank, m) for k, m in parts.items()} if shank is not None else {}
        bad = {f'head in {k}': v for k, v in hh.items() if v > EPS}
        bad.update({f'shank in {k}': v for k, v in sh.items() if v > EPS})
        ok &= not bad
        print(f'  {name:22s} ' + ('OK' if not bad else 'CHECK ' + ', '.join(f'{k} {v:.0f}' for k, v in bad.items())))
    print('fold sweep 0..140 deg: heads on the frame vs the fixed parts')
    fixed = {k: M[k] for k in FIXED if k in M}
    for name, mv, head, _ in fasteners(key=False):
        if mv != 'frame':
            continue
        hits = []
        for th in range(0, 141, 5):
            h = head.copy(); h.apply_transform(trimesh.transformations.rotation_matrix(math.radians(th), [0, 1, 0], [fm.P[0], 0, fm.P[1]]))
            hits += [f'{k} at {th}' for k, m in fixed.items() if hit(h, m) > EPS]
        ok &= not hits
        print(f'  {name:22s} ' + ('OK' if not hits else 'CHECK ' + ', '.join(hits[:4])))
    return ok


if __name__ == '__main__':
    if not run():
        print('SOME SCREWS NEED ATTENTION'); sys.exit(1)
    print('ALL OK')
