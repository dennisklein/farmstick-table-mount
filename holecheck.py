"""Check every side-plate and hanger hole: no overlaps, enough wall to the outline; and the wall
around every M6 insert (hangers, platform ribs, x-brace flanges)."""
import sys, json, math; sys.path.insert(0, '.'); import foldmount as fm, shapely.geometry as sg
TABLE_KEYS = ('TOP_T', 'PLANK_SET', 'PLANK_H', 'PLANK_T')
def table_ok():
    """The organic outlines (plate, hanger) are fixed shapes for one table: fea/smooth.py records it in
    outline_table.json. A different table in foldmount.py needs new outlines (make fea-topo), not just a rebuild."""
    rec = json.load(open('outline_table.json')); now = {k: getattr(fm, k) for k in TABLE_KEYS}
    diff = {k: (rec[k], now[k]) for k in TABLE_KEYS if abs(rec[k] - now[k]) > 1e-6}
    print('table in foldmount.py vs outline_table.json:', 'same' if not diff else f'DIFFERENT {diff} (outline, foldmount)')
    return not diff
def run():
    ok = table_ok()
    pd = json.load(open('plate_profile.json')); plate = sg.Polygon(pd['exterior'])
    win = [sg.Polygon(h) for h in pd['holes'] if sg.Polygon(h).area > 120]
    holes = [('P bearing', fm.P, (fm.BRG_OD+fm.BRG_FIT)/2), ('H bearing', fm.H, (fm.BRG_OD+fm.BRG_FIT)/2), ('K bushing', fm.K, fm.BUSH_OD/2),
             ('Q folded pin', fm.Q, fm.PIN_HOLE/2+1.5), ('L lock', fm.L, fm.BOLT6/2), ('S insert', fm.SPR_S, fm.INS3_D/2)] + \
            [(f'XB{i} cbore', c, fm.XB_CB[0]/2) for i, c in enumerate(fm.XB_HOLES)] + [(f'PL{i}', c, fm.BOLT6/2) for i, c in enumerate(fm.PL_HOLES)]
    print('side plate holes: min gap to other holes / outline / windows (mm)')
    for i, (n, c, r) in enumerate(holes):
        p = sg.Point(c)
        g_h = min(math.dist(c, c2) - r - r2 for j, (_, c2, r2) in enumerate(holes) if j != i)
        g_o = plate.exterior.distance(p) - r if plate.contains(p) else -1
        g_w = min([w.exterior.distance(p) - r for w in win] + [99])
        flag = 'OK' if min(g_h, g_o, g_w) >= 2.5 else 'CHECK'
        ok &= flag == 'OK'
        print(f'  {n:13s} {g_h:6.1f} {g_o:6.1f} {g_w:6.1f}  {flag}')
    # M6 heat-set inserts (CNC Kitchen M6x6.8 short): wall around hole D2 must be >= INS6_W
    hp = json.load(open('hanger_profile.json'))
    hanger = sg.Polygon(hp['exterior'], [h for h in hp['holes'] if abs(fm._area([tuple(q) for q in h[:-1]])) > 120])
    rib = sg.Polygon(fm.plat_rib_profile()).union(sg.box(fm.PLAT_X[0], fm.PLAT_TOP - fm.PLAT_D, 58.0, fm.PLAT_TOP))   # rib + the slab above it (side view)
    ins = [(f'hanger bolt {i}', hanger, c) for i, c in enumerate(fm.BRIDGE_BOLTS)] + [(f'platform rib {i}', rib, c) for i, c in enumerate(fm.PL_HOLES)]
    xb, _, _ = fm.xbrace_frame()                                        # x-brace flange, brace-local frame
    flange = sg.Polygon(xb['flange']['exterior'], xb['flange']['holes'])
    ins += [(f'x-brace flange {i}', flange, fm.xbrace_local(*c)) for i, c in enumerate(fm.XB_HOLES)]
    print(f'M6 insert holes: wall around D2 {fm.INS6_D} mm, minimum {fm.INS6_W} mm')
    for n, poly, c in ins:
        p = sg.Point(c)
        w = min([poly.exterior.distance(p)] + [r.distance(p) for r in poly.interiors]) - fm.INS6_D/2
        w = min(w, *(math.dist(c, c2) - fm.INS6_D/2 - fm.BOLT6/2 for c2 in [fm.P]) ) if n.startswith('hanger') else w
        flag = 'OK' if w >= fm.INS6_W else 'CHECK'
        ok &= flag == 'OK'
        print(f'  {n:16s} wall {w:5.1f}  {flag}')
    # M3 heat-set inserts (CNC Kitchen M3x5.7 standard): wall around hole D2 must be >= INS3_W
    # (measured to the outline and windows; the 1 mm stepped edge chamfer at the face is not counted)
    pp = json.load(open('plate_profile.json'))
    plate_poly = sg.Polygon(pp['exterior'], pp['holes'])
    ins3 = [(f'hanger plunger housing {i}', hanger, (fm.K[0] + dx, fm.K[1] + dz)) for i, (dx, dz) in enumerate(fm.PL_INS)] + \
           [('side plate spool', plate_poly, fm.SPR_S), ('cap leg spool', fm.cap_leg_profile(), fm.SPR_C)]
    print(f'M3 insert holes: wall around D2 {fm.INS3_D} mm, minimum {fm.INS3_W} mm, depth {fm.INS3_DEPTH:.1f} mm')
    for n, poly, c in ins3:
        w = poly.boundary.distance(sg.Point(c)) - fm.INS3_D/2
        flag = 'OK' if w >= fm.INS3_W else 'CHECK'
        ok &= flag == 'OK'
        print(f'  {n:26s} wall {w:5.1f}  {flag}')
    w = min(6 - 2.83, fm.CAP_TOP - 6 - fm.INS3_D/2)       # cap bridge ends: hole at z = 6 (teardrop tip down), bridge z 0..CAP_TOP
    flag = 'OK' if w >= fm.INS3_W else 'CHECK'; ok &= flag == 'OK'
    print(f'  {"cap bridge end":26s} wall {w:5.1f}  {flag}')
    return ok
if __name__ == '__main__':
    if not run(): print('SOME HOLES NEED ATTENTION'); sys.exit(1)
    print('ALL OK')
