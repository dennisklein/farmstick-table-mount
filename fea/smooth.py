"""Smooth the optimised outlines (remove the pixel-grid squiggles), fill narrow slits,
then restore the functional features and re-apply every keep-out. Last, fair the outlines:
round every corner and remove the sawtooth that the swept keep-outs leave (see fair()).
Run after postprocess.py. Reads/writes ../plate_profile.json and ../hanger_profile.json."""
import json, sys, math, numpy as np
sys.path.insert(0, '..'); sys.path.insert(0, '.')
import foldmount as fm
import shapely.geometry as sg, shapely.ops as so, shapely.affinity as sa
from scipy.ndimage import gaussian_filter1d
P, H, K, Q = fm.P, fm.H, fm.K, fm.Q
def rot(geom, deg, c): return sa.rotate(geom, -deg, origin=c)
def largest(g): return g if g.geom_type == 'Polygon' else max(g.geoms, key=lambda x: x.area)
def smooth_ring(coords, sigma, step=0.4):
    r = sg.LinearRing(coords); L = r.length; n = max(int(L/step), 24)
    pts = np.array([r.interpolate(i*L/n).coords[0] for i in range(n)])
    s = sigma/step
    return list(zip(gaussian_filter1d(pts[:, 0], s, mode='wrap'), gaussian_filter1d(pts[:, 1], s, mode='wrap')))
def smooth_poly(p, sigma, min_hole, hole_sigma=None):
    hs = sigma*0.8 if hole_sigma is None else hole_sigma
    holes = [smooth_ring(h.coords, hs) for h in p.interiors if sg.Polygon(h).area > min_hole]
    return largest(sg.Polygon(smooth_ring(p.exterior.coords, sigma), holes).buffer(0))
R_FAIR = 1.5      # smallest corner radius left by the keep-out cuts
R_MIN = 1.4       # final convex corner radius: the CAD chamfer (1 mm) needs > 1 mm
def fair(p, keep, exact=None, min_hole=120):
    """Round all corners and smooth the outline so the CAD can sweep it as splines:
    close (concave corners), re-cut the keep-outs, open (convex corners), a light Gaussian
    (sigma 0.6 mm: removes the sawtooth of the swept keep-outs), re-cut the exact functional
    keep-out (stop pads), open again with R_MIN."""
    s = p.buffer(R_FAIR, 64, join_style=1).buffer(-R_FAIR, 64, join_style=1)
    s = largest(s.difference(keep))
    s = s.buffer(-R_FAIR, 64, join_style=1).buffer(R_FAIR, 64, join_style=1)
    s = smooth_poly(largest(s), 0.6, min_hole, 0.6)
    if exact is not None:
        s = largest(s.difference(exact))
    s = largest(s.buffer(-R_MIN, 64, join_style=1).buffer(R_MIN, 64, join_style=1))
    return sg.Polygon(s.exterior, [h for h in s.interiors if sg.Polygon(h).area > min_hole])
def fold_keepout():
    """Plate-local region that would hit the tabletop or the plank anywhere in the 0..140 deg fold."""
    table = sg.box(-600, -48, 60, 200); plank = sg.box(fm.PLANK_BACK - 3, fm.PLANK_BOTTOM - 3, fm.PLANK_FRONT + 3, 0)
    zones = [rot(z, -a, P) for a in np.arange(0, 140.01, 0.25) for z in (table, plank)]
    return so.unary_union(zones)
def load(fn):
    d = json.load(open(fn)); return sg.Polygon(d['exterior'], d['holes'])
def save(fn, p):
    json.dump({'exterior': list(p.exterior.coords), 'holes': [list(i.coords) for i in p.interiors]}, open(fn, 'w'))
def ring(c, r0, r1): return sg.Point(c).buffer(r1, 128).difference(sg.Point(c).buffer(r0, 128))
# ---------------- side plate ----------------
plate = load('../plate_profile.json')
lug = sg.Polygon([(-12, -175), (0.8, -175), (1.6, -165), (-12, -165)])
free = so.unary_union([rot(lug, a, H) for a in np.arange(-2.5, 30.01, 0.5)]).buffer(0.35)
stop_closed = so.unary_union([rot(lug, a, H) for a in np.arange(-16, -2.8, 0.5)])
stop_open = so.unary_union([rot(lug, a, H) for a in np.arange(30.3, 45, 0.5)])
rbox = lambda *b: sg.box(*b).buffer(-R_FAIR, 64, join_style=1).buffer(R_FAIR, 64, join_style=1)   # rounded corners: no sharp notch in the plate
keep = so.unary_union([fold_keepout(), free, rbox(-300, -400, -9, -238), rbox(41, -400, 300, 100), rbox(-300, -118, -42, 100)])
# 1) fill slits narrower than 9 mm and small windows (e.g. around the cap hinge), 2) smooth
closed = plate.buffer(4.5, join_style=1).buffer(-4.5, join_style=1)
zone = sg.Point(H).buffer(40)                                   # cap hinge area: close gaps up to ~16 mm
local = plate.intersection(zone).buffer(8, join_style=1).buffer(-8, join_style=1).intersection(zone.buffer(-2))
closed = largest(closed.union(local).buffer(0))
closed = sg.Polygon(closed.exterior, [h for h in closed.interiors if sg.Polygon(h).area > 220 and not zone.buffer(-6).contains(sg.Polygon(h))])
sm = smooth_poly(closed, sigma=3.2, min_hole=220)
# 3) functional features that must stay solid
band = sg.Polygon([P] + [(P[0] + 62*math.cos(math.radians(a)), P[1] + 62*math.sin(math.radians(a))) for a in np.arange(-145, 5.1, 1)]).difference(sg.Point(P).buffer(48, 128))
req = so.unary_union([ring(P, 0, 21.5), ring(H, 0, 19.5), band,
                      *[sg.Point(c).buffer(9, 64) for c in fm.XB_HOLES + fm.PL_HOLES],
                      sg.Point(fm.L).buffer(8.5, 64), sg.Point(fm.SPR_S).buffer(7.5, 64), sg.Point(K).buffer(fm.BUSH_OD/2 + 3.5, 64), sg.Point(Q).buffer(8, 64)])
pads = so.unary_union([stop_closed, stop_open]).buffer(0.8).intersection(plate.buffer(1.0))
res = sm.union(req.intersection(plate.buffer(6)).union(sg.Point(K).buffer(fm.BUSH_OD/2 + 3.5, 64))).union(pads)
res = res.buffer(1.5, join_style=1).buffer(-1.5, join_style=1)          # blend seams into fillets
res = largest(res.difference(keep))
res = res.buffer(-0.6, join_style=1).buffer(0.6, join_style=1)          # round any keep-out cut corners
res = largest(res.difference(free))
res = fair(res, keep, exact=free)
save('../plate_profile.json', res)
print('plate: %.1f -> %.1f cm2, windows %d -> %d, vertices %d' % (plate.area/100, res.area/100, len(plate.interiors), len(res.interiors), len(res.exterior.coords)))
# ---------------- hanger ----------------
hg = load('../hanger_profile.json')
cap = sg.Polygon([(fm.UP_X[0], -176), (fm.UP_X[1], -176), (fm.UP_X[1], fm.CAP_TOP), (-45, fm.CAP_TOP), (-45, 0), (fm.UP_X[0], 0)]).union(sg.Point(H).buffer(15)).union(
      sg.Polygon([(5, -177), (5, -154), (-13.5, -163), (-13.5, -177)]))
sweep = so.unary_union([rot(rot(cap, ph, H), th, P) for th in np.arange(60, 140.01, 0.5) for ph in range(0, 31, 5)]).buffer(3, 64)
clip = sg.box(-171, -300, fm.PLANK_BACK - 0.3, fm.HANGER_TOP)
hc = hg.buffer(4, join_style=1).buffer(-4, join_style=1)
hc = sg.Polygon(hc.exterior, [h for h in hc.interiors if sg.Polygon(h).area > 350])
hs = smooth_poly(hc, sigma=3.2, min_hole=350)
hreq = so.unary_union([sg.box(-170, fm.BRIDGE_BOLTS[0][1] - 14, fm.PLANK_BACK - 0.3, fm.HANGER_TOP), sg.Point(P).buffer(13, 64), sg.Point(K).buffer(17, 64),
                       *[sg.Point((K[0] + dx, K[1] + dz)).buffer(6.5, 64) for dx, dz in fm.PL_INS]])
# M3 insert walls for the plunger housing: the lower one sits 5.4 mm from the swept cap (fold 113 deg,
# cap open), so its wall may take the sweep clearance down to 1.5 mm there (check.py confirms)
ins3 = so.unary_union([sg.Point((K[0] + dx, K[1] + dz)).buffer(fm.INS3_D/2 + fm.INS3_W + 0.2, 64) for dx, dz in fm.PL_INS])
hsweep = sweep.difference(ins3)
hres = hs.union(hreq.intersection(hg.buffer(4))).buffer(1.5, join_style=1).buffer(-1.5, join_style=1)
hres = largest(hres.difference(hsweep).intersection(clip).union(ins3))
hres = largest(hres.buffer(-0.6, join_style=1).buffer(0.6, join_style=1).intersection(clip))
hres = fair(hres, hsweep.union(sg.box(-400, -400, 400, 400).difference(clip)), min_hole=350)
save('../hanger_profile.json', hres)
print('hanger: %.1f -> %.1f cm2, windows %d -> %d' % (hg.area/100, hres.area/100, len(hg.interiors), len(hres.interiors)))
import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
fig, ax = plt.subplots(1, 3, figsize=(15, 5.5))
for a, (before, after, t) in zip(ax[:2], ((plate, res, 'side plate'), (hg, hres, 'hanger'))):
    a.fill(*after.exterior.xy, color='#1D9E75', alpha=.85)
    for i in after.interiors: a.fill(*i.xy, color='white')
    a.plot(*before.exterior.xy, lw=.5, color='#D85A30')
    for i in before.interiors: a.plot(*i.xy, lw=.5, color='#D85A30')
    a.set_aspect('equal'); a.set_title(f'{t}: before (orange line) / after (green)')
z = ax[2]; z.fill(*res.exterior.xy, color='#1D9E75', alpha=.85)
for i in res.interiors: z.fill(*i.xy, color='white')
z.plot(*plate.exterior.xy, lw=.6, color='#D85A30'); [z.plot(*i.xy, lw=.6, color='#D85A30') for i in plate.interiors]
z.set_xlim(-35, 45); z.set_ylim(-185, -110); z.set_aspect('equal'); z.set_title('cap hinge area, close-up')
plt.tight_layout(); plt.savefig('smooth.png', dpi=80)
