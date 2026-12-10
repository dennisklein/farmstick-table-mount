"""Local joint features of the side plate, added after the smoothing (smooth.py calls apply();
run this file alone to apply them to the stored ../plate_profile.json). apply() only adds
material and then re-cuts the lug sweep, so a second run changes nothing.

- Stop notches (W10): the cap-leg stop lug has R 2 corners (fm.stop_lug()), so the four
  notches where its sweep meets the stop pads get R 2.35 with the clearance (were 0.5 to 0.95 mm).
- Gusset (O8): fills the inner corner between the bottom chord and the down leg (was R 1.5).
- Neck: the dip in the front edge of the upright below the cap hinge is filled up to an R 27
  arc, 2.2 mm more width at the narrowest point (tension there when the cap carries the load).
- Foot (W15): the window in the down leg is closed below the platform, so the plate overlaps
  the platform rib as one solid foot with three bolts (fm.PL_HOLES)."""
import json, sys, os, numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..')); sys.path.insert(0, HERE)
import foldmount as fm
import shapely.geometry as sg, shapely.ops as so
from fairing import rot, largest, R_MIN

CLEAR = 0.35                                                                  # lug sweep clearance
FREE_RANGE = (-2.5, 30.01)                                                    # cap angles the lug sweeps freely
GUSSET = sg.Polygon([(-8.0, -236.0), (-44.0, -231.0), (-8.0, -268.0)])                # corner fill, x <= -8
GUSSET_R = 6.0                                                                # fillet where the gusset meets the chord and the leg
NECK_BOX = sg.box(18.0, -178.0, 40.0, -149.5)                                 # front edge of the upright below the hinge
NECK_C, NECK_R = (52.13, -160.25), 27.0                                       # arc through (27.6, -149), (25.2, -162), (31.8, -178)
FOOT_Z = -248.0                                                               # down-leg window closed below this line
FOOT_BOX = sg.box(-9.0, -290.0, 41.0, FOOT_Z)


def free(lug, step=0.25):
    return so.unary_union([rot(lug, a, fm.H) for a in np.arange(FREE_RANGE[0], FREE_RANGE[1], step)]).buffer(CLEAR, 64)


def apply(p):
    """p: plate polygon (exterior + windows). Returns the plate with the three features."""
    new_free = free(fm.stop_lug())
    # stop notches: close the outline around the cap hinge with the lug radius, then re-cut the
    # sweep of the rounded lug; every concave corner there gets R >= STOP_R
    near_h = sg.Point(fm.H).buffer(55)
    r = fm.STOP_R + CLEAR
    c = p.buffer(r, 64, join_style=1).buffer(-r, 64, join_style=1)
    q = largest(p.union(c.intersection(near_h)).difference(new_free))
    # gusset with fillets: close the union locally, inside a zone around the corner
    zone = GUSSET.buffer(GUSSET_R + 2, join_style=2)
    g = q.union(GUSSET).buffer(GUSSET_R, 64, join_style=1).buffer(-GUSSET_R, 64, join_style=1)
    windows = sg.Polygon(q.exterior).difference(q)                    # the closing must not fill a window
    q = largest(q.union(g.intersection(zone).difference(windows)))
    # neck of the front upright below H: fill the dip in the front edge up to an R 27 arc (2 mm more
    # width at the narrowest point), blended with R 4 where the arc meets the outline
    fill = NECK_BOX.difference(sg.Point(NECK_C).buffer(NECK_R, 256))
    q = largest(q.union(fill))
    zone = NECK_BOX.buffer(6, join_style=2)
    windows = sg.Polygon(q.exterior).difference(q)
    c = q.buffer(4, 64, join_style=1).buffer(-4, 64, join_style=1)
    q = largest(q.union(c.intersection(zone).difference(windows)))
    # foot: windows that reach below FOOT_Z are closed there; the rest of the window keeps R 4 corners
    wins = []
    for r in q.interiors:
        w = sg.Polygon(r)
        if w.bounds[1] < FOOT_Z and w.intersects(FOOT_BOX):
            w = w.difference(FOOT_BOX).buffer(-4, 64, join_style=1).buffer(4, 64, join_style=1)
            w = largest(w) if not w.is_empty else None
            if w is None or w.area < 120:
                continue
        wins.append(w.exterior.coords)
    q = sg.Polygon(q.exterior, wins)
    # round convex tips left by the re-cut, then re-cut the lug sweep exactly
    o = q.buffer(-R_MIN, 64, join_style=1).buffer(R_MIN, 64, join_style=1)
    q = largest(o.intersection(near_h).union(q.difference(near_h)).buffer(0))
    return largest(q.difference(new_free))


def load(fn):
    d = json.load(open(fn)); return sg.Polygon(d['exterior'], d['holes'])


def save(fn, p):
    json.dump({'exterior': list(p.exterior.coords), 'holes': [list(i.coords) for i in p.interiors]}, open(fn, 'w'))


if __name__ == '__main__':
    fn = os.path.join(HERE, '..', 'plate_profile.json')
    p = load(fn); q = apply(p)
    print('plate: %.1f -> %.1f cm2 (%+.1f cm3 at %.0f mm), windows %d -> %d'
          % (p.area/100, q.area/100, (q.area - p.area)*fm.PL_T/1000, fm.PL_T, len(p.interiors), len(q.interiors)))
    if '--dry' not in sys.argv:
        save(fn, q)
