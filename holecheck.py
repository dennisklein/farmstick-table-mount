"""Check every side-plate and hanger hole: no overlaps, enough wall to the outline."""
import sys, json, math; sys.path.insert(0, '.'); import foldmount as fm, shapely.geometry as sg
def run():
    ok = True
    pd = json.load(open('plate_profile.json')); plate = sg.Polygon(pd['exterior'])
    win = [sg.Polygon(h) for h in pd['holes'] if sg.Polygon(h).area > 120]
    holes = [('P bearing', fm.P, (fm.BRG_OD+fm.BRG_FIT)/2), ('H bearing', fm.H, (fm.BRG_OD+fm.BRG_FIT)/2), ('K bushing', fm.K, fm.BUSH_OD/2),
             ('Q folded pin', fm.Q, fm.PIN_HOLE/2+1.5), ('L lock', fm.L, fm.BOLT6/2), ('S insert', fm.SPR_S, fm.INS3_D/2)] + \
            [(f'XB{i}', c, fm.BOLT6/2) for i, c in enumerate(fm.XB_HOLES)] + [(f'PL{i}', c, fm.BOLT6/2) for i, c in enumerate(fm.PL_HOLES)]
    print('side plate holes: min gap to other holes / outline / windows (mm)')
    for i, (n, c, r) in enumerate(holes):
        p = sg.Point(c)
        g_h = min(math.dist(c, c2) - r - r2 for j, (_, c2, r2) in enumerate(holes) if j != i)
        g_o = plate.exterior.distance(p) - r if plate.contains(p) else -1
        g_w = min([w.exterior.distance(p) - r for w in win] + [99])
        flag = 'OK' if min(g_h, g_o, g_w) >= 2.5 else 'CHECK'
        ok &= flag == 'OK'
        print(f'  {n:13s} {g_h:6.1f} {g_o:6.1f} {g_w:6.1f}  {flag}')
    return ok
if __name__ == '__main__':
    print('ALL OK' if run() else 'SOME HOLES NEED ATTENTION')
