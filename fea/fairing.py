"""Outline helpers shared by smooth.py (plate, hanger) and brace_outline.py (x-brace):
Gaussian ring smoothing and fair(), which rounds every corner so profile_solid() can loft
the outline as one closed spline with true chamfers."""
import shapely.geometry as sg, shapely.affinity as sa, numpy as np
from scipy.ndimage import gaussian_filter1d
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
