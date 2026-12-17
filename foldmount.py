"""
Fold-away under-desk joystick mount (Thrustmaster SimTask FarmStick), parametric.
CadQuery 2.x.  Units: mm.

World frame (assembly, deployed):
  X = forward (toward you), Y = sideways, Z = up.
  Origin = at tabletop height, PLANK_SET in front of the plank's front face, centred on the mount
  (the front edge of a square tabletop; see EDGE_* for the real, sloped live edge).

Parts per mount: see README.md. Hardware is M3 and M6 (heat-set inserts), plus M8 axles at the pivot and the cap hinge.
"""
import math, os, json
import cadquery as cq

# ---------------- table ----------------
TOP_T = 40.0          # tabletop thickness
PLANK_SET = 48.0      # front face of plank, behind front edge
# Front edge: a live edge. Measured from the plank's front face at each mount, along the mount's
# width: B to the bottom edge, A to the top edge (X here = distance - PLANK_SET).
MOUNTS = {'R': dict(bot=(0.0, 3.0), top=(-10.0, -1.0)),     # right mount: B 48-51 mm, A 4-10 mm shorter
          'L': dict(bot=(-7.0, -1.0), top=(-17.0, -9.0))}   # left mount: B 41-47 mm, A 8-10 mm shorter
EDGE_TOP_X = -10.0    # modelled tabletop (right mount): top front edge
EDGE_BOT_X = 0.0      # bottom front edge
EDGE_R = 4.0          # assumed round-over of the top front edge (natural edge): no pad contact there
PLANK_H = 70.0        # plank height below underside
PLANK_T = 26.0        # plank thickness
UNDER = -TOP_T
PLANK_FRONT = -PLANK_SET
PLANK_BACK = -PLANK_SET - PLANK_T
PLANK_BOTTOM = UNDER - PLANK_H

# ---------------- bearings / fits ----------------
BRG_OD, BRG_W = 22.0, 7.0
BRG_FIT = 0.05        # added to pocket diameter: A1 + PLA press fit, from fit_coupon (tight, PLA relaxes)
BOLT6 = 6.5           # M6 clearance
BOLT8 = 8.5           # M8 clearance: tube and spacer bores (8.4) are derived from it
AXLE_HOLE = 8.1       # M8 axle holes in hangers and cap legs: print 8.1, drill 8.0 (no play on the threaded rod)
NUT6_AF, NUT6_T = 10.2, 5.2
INS3_D, INS3_L, INS3_W = 4.1, 5.7, 1.6   # CNC Kitchen M3x5.7 standard insert: hole D2 (4.0) + 0.1 from fit_coupon, length, min. wall
INS3_DEPTH = INS3_L + 1.0                # hole depth: insert length + 1 mm
INS6_D, INS6_L, INS6_W = 8.1, 6.8, 3.3   # CNC Kitchen M6x6.8 short insert: hole D2, length, min. wall
PIN6 = 6.4            # M6 clearance (lock pin, plunger housing end, knob)
PIN_GUIDE = 6.1       # plunger pin guide in the hanger: print 6.1, drill 6.0 (this hole sets the play)

# ---------------- frame layout ----------------
GAP = 90.0                         # clear gap between side plates
PL_T = 12.0                        # side plate thickness
Y_IN = GAP / 2                     # 45  plate inner face
Y_OUT = Y_IN + PL_T                # 57  plate outer face
Y_POCKET = Y_OUT - BRG_W           # 50  bearing inner face
RING_T = 0.8                       # race shim: steel DIN 988 8x14x0.8 between inner race and hanger / cap leg
Y_JOINT = Y_IN - 0.2               # 44.8  x-brace flanges and platform ribs end here; their bolts pull the plates onto them
Y_KN0 = Y_OUT + RING_T             # 58  knuckle / cap leg inner face
KN_T = 12.0                        # hanger knuckle thickness
CAPLEG_T = 10.0

P = (-95.0, PLANK_BOTTOM - 25.0)   # main pivot  (-95, -135)
H = (15.0, P[1])                   # cap hinge, at the plate's corner (15, -135)
L = (15.0, P[1] - 27.0)            # cap lock-pin hole, on the down leg
CAP_OPEN = 30.0                    # cap opening, limited by the stop lug (keeps clear of the stick grip)
SPR_C = (3.0, -161.0)              # spring post on the cap leg (tail, below the hinge)
SPR_S = (34.5, -229.0)             # spring post on the side plate's front upright
SPR_Y = 73.0                       # spring runs in this plane, outside the cap legs
# Cap spring: two extension springs 1.0 x 8 x 35 (wire x OD x length, music wire, max 2.5 kg)
# hooked together in series, one chain per side. Rate and initial tension are estimates
# (G 79 GPa, about 21 coils); capcheck.py checks the chain against them.
SPR_N = 2                          # springs in series per side
SPR_FREE = 69.0                    # chain length, groove to groove, unloaded
SPR_RATE = 1.38 / SPR_N            # N/mm
SPR_FI = (3.0, 6.0)                # initial tension range, N
SPR_FLIM = 20.0                    # keep the force below this (rated 24.5 N)
SPR_MAX = SPR_FREE + (SPR_FLIM - SPR_FI[0]) / SPR_RATE   # longest allowed chain, mm
BUSH_OD, BUSH_ID = 10.0, 6.0          # TPU bushing in the deployed plunger hole
BUSH_FIT = 0.0                        # added to the seat diameter: from fit_coupon (was 0.1)
BUSH_L = PL_T - 2.0                   # blind seat from the outer face: a 2 mm floor stops the pin pushing the bushing through
BUSH_FLOOR_D = 7.0                    # hole in the floor (pin tip clearance)
PIN_HOLE = 6.0                     # plunger pin holes in the side plate (pin = M6 bolt)
PL_INS_R = 14.5                    # M3 inserts for the plunger housing: radius around K, outside the housing body
PL_INS = [(PL_INS_R*math.cos(math.radians(a)), PL_INS_R*math.sin(math.radians(a))) for a in (45, 135)]   # (dx, dz) from K
FOLD = 140.0                       # folded angle (deg)
Q_R = 55.0                         # radius of the plunger holes from the pivot (longer = less force, less play)
# Plunger (local axis z, outward from the hanger's outer face; z = 0 on that face). See plunger_housing().
PIN_ENG = 6.0                      # pin engagement in the side plate, incl. the entry cone (pin sticks out RING_T + PIN_ENG = 6.8 mm from the hanger)
PIN_CONE = 1.5                     # 45 deg entry cone on the plunger holes in the side plate
PIN_TIP = -(KN_T + RING_T + PIN_ENG)  # -19: pin tip, engaged
PLG_COLLAR = 2 * 5.2               # two jammed M6 nuts on the pin; they rest on the hanger face when engaged
PLG_CH = 28.5                      # spring chamber roof (spring 0.8x10x20: 18 mm engaged, about 10 mm parked)
PLG_L = PLG_CH + 4.0               # housing end face
PLG_R, PLG_CHR = 11.0, 6.6         # housing body radius, chamber radius
LUG_H, LUG_ARC, LUG_R = 8.5, 60.0, (6.8, 11.0)   # two park lugs on the housing end: height, arc (deg), radii
KNOB_GAP, DETENT = 0.5, 0.6        # knob above the housing end when engaged; park detent depth in the knob
KNOB_R, KNOB_H = 14.5, 18.0
PARK_LIFT = LUG_H - KNOB_GAP - DETENT            # 7.3: knob and pin lift in the park position
PIN_L = PLG_L + KNOB_GAP + KNOB_H - PIN_TIP      # 70: pin length, cut from M6 rod
ARM_Z = (P[1] - 12, P[1] + 12)     # arm band  -147..-123
UP_X = (3.0, 27.0)                 # front upright band (in front of table edge)
PLAT_TOP = -240.0                  # top of joystick platform

# ---------------- FarmStick base (measured by the user) ----------------
# Stick frame, top view, origin = centre of the base plate: n = stick forward ("N", the side of the
# USB cable) = toward the table = world -X; e = "E" = world +Y. stick_xy() maps it to the world.
STICK_XC = 153.0                   # base centre, world X: the hand at full N tilt clears the table edge (STICK_N_REACH)
FOOT_D, FOOT_H = 10.0, 2.0         # rubber feet: diameter (measured), height under the base (ASSUMED, not measured)
FEET_EN = [(80*math.sin(math.radians(a)), 80*math.cos(math.radians(a))) for a in (0, 90, 180, 270)] + \
          [(85*math.sin(math.radians(a)), 85*math.cos(math.radians(a))) for a in (45, 135, 225, 315)]   # N/E/S/W r 80, diagonals r 85
STICK_M6_EN = [(-25.0, 78.6), (25.0, -78.6)]   # threaded M6 inserts (e, n): 165 c-c, 25 off the N-S line; about 15 mm thread
STICK_M6_DEPTH = 15.0
STICK_N_REACH = 60.0               # grip + hand at full N tilt: 60 mm past the N foot (incl. 20 mm for the hand)
STICK_BASE = (184.0, 175.0)        # base plate footprint W (E-W) x D (N-S), from the photos (approximate)


def stick_xy(e, n):
    """Stick frame (e, n) -> world (x, y)."""
    return (STICK_XC - n, e)


STICK_FEET = [stick_xy(e, n) for e, n in FEET_EN]
STICK_BOLTS = [stick_xy(e, n) for e, n in STICK_M6_EN]
STICK_X0 = STICK_XC - STICK_BASE[1]/2   # N (rear) edge of the base on the platform

# ---------------- platform (truss from fea/platform_topo.py) ----------------
PLAT_D = 24.0                      # platform depth below PLAT_TOP (a top-view truss, one depth; stiffness grows with its cube)
PLAT_X = (-10.0, 242.0)            # platform extent in X (rear: in the plates' foot; front: past the S foot pad)
PLAT_YW = 92.0                     # half width of the design space
PLAT_INFILL = 1.0                  # print the platform at 100 % infill: its members are narrow, a 40 % core would halve their stiffness
PLAT_RIB_X = (55.0, 95.0)          # ribs: full depth (to z -284) back to x 55, then a taper that meets the platform underside at x 95
PLAT_PAD_R = 9.0                   # solid disc around each foot and each stick bolt
FOOT_SQUEEZE = 0.5                 # the base hangs this far above the platform on its feet; the stick bolts close the gap
FOOT_POCKET = (11.5, FOOT_H - FOOT_SQUEEZE)   # foot seat: diameter, depth (locates the base on its feet)
STICK_CB = (13.0, 5.0)             # counterbore from below for the M6 socket head + washer: diameter, material left under the top
STICK_SCREW = 16.0                 # M6 x 16 DIN 912: 5 clamp + 1.6 washer + 0.5 gap leaves 8.9 mm in the 15 mm insert
PLAT_PROFILE_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'platform_profile.json')


def plat_rib_profile():
    """Side view (x, z) of the two ribs under the platform that bolt to the plates' feet (PL_HOLES)."""
    zb = PLAT_TOP - PLAT_D + 3.0       # 3 mm up into the platform (no coplanar faces in the union)
    return [(PLAT_X[0], zb), (PLAT_RIB_X[1], zb), (PLAT_RIB_X[1], zb - 3.0), (PLAT_RIB_X[0], -284.0), (PLAT_X[0], -284.0)]

_th = math.radians(FOLD)
Q = (P[0] + Q_R, P[1])                                            # on plate
K = (P[0] + Q_R * math.cos(_th), P[1] - Q_R * math.sin(_th))      # on hanger


# ---------------- helpers ----------------
def ycyl(x, z, r, y0, y1):
    return cq.Workplane().add(cq.Solid.makeCylinder(
        r, y1 - y0, cq.Vector(x, y0, z), cq.Vector(0, 1, 0)))

def zcyl(x, y, r, z0, z1):
    return cq.Workplane().add(cq.Solid.makeCylinder(
        r, z1 - z0, cq.Vector(x, y, z0), cq.Vector(0, 0, 1)))

def box(x0, x1, y0, y1, z0, z1):
    return cq.Workplane().box(x1 - x0, y1 - y0, z1 - z0, centered=False).translate((x0, y0, z0))

def tear_y(x, z, r, y0, y1, up=+1):
    """Horizontal hole along Y with a 45 deg teardrop roof toward world +Z (up=+1) or -Z (up=-1),
    i.e. toward the print's up direction, so it prints without support."""
    a = math.radians(45)
    pts = [(x + r*math.cos(t), z + up*r*math.sin(t)) for t in [math.radians(d) for d in range(45, 136, 1)]]
    pts = [(x + r*math.cos(t), z + up*r*math.sin(t)) for t in [math.radians(d) for d in range(135, 360+46, 5)]]
    pts = pts + [(x, z + up*r*math.sqrt(2))]
    return prism(pts, y0, y1)


def prism_yz(pts, x0, x1):
    """Polygon in the YZ plane (points (y, z)), extruded over X in [x0, x1]."""
    return cq.Workplane("YZ").polyline(pts).close().extrude(x1 - x0).translate((x0, 0, 0))


def tear_x(y, z, r, x0, x1, up=+1):
    """Horizontal hole along X with a 45 deg teardrop roof toward world +Z (up=+1) or -Z (up=-1)."""
    pts = [(y + r*math.cos(t), z + up*r*math.sin(t)) for t in [math.radians(d) for d in range(135, 360+46, 5)]]
    return prism_yz(pts + [(y, z + up*r*math.sqrt(2))], x0, x1)


def _ring_samples(coords, step):
    """Closed ring resampled at a uniform arc length (about step mm)."""
    import numpy as np, shapely.geometry as _sg
    r = _sg.LinearRing(coords); n = max(int(round(r.length/step)), 24)
    p = np.array([r.interpolate(i*r.length/n).coords[0] for i in range(n)])
    # put the spline seam on the straightest stretch: a seam in a tight corner breaks the chamfer
    d1 = np.roll(p, -1, 0) - np.roll(p, 1, 0); d2 = np.roll(p, -1, 0) - 2*p + np.roll(p, 1, 0)
    k = np.abs(d1[:, 0]*d2[:, 1] - d1[:, 1]*d2[:, 0])/np.hypot(*d1.T)**3
    w = max(3, int(6/step)); kw = sum(np.roll(k, i) for i in range(-w, w + 1))
    return np.roll(p, -int(np.argmin(kw)), 0)


def _spline_loft(p, sections):
    """Ruled loft through closed splines in the XZ plane: sections = [(y, d), ...], d = offset
    of the ring along its left normal (into the material). All rings share the parameters,
    so the rulings join matching points and the chamfers are true 45 deg faces."""
    import numpy as np
    t = np.roll(p, -1, 0) - np.roll(p, 1, 0); t /= np.hypot(*t.T)[:, None]
    n = np.c_[-t[:, 1], t[:, 0]]
    par = list(np.linspace(0, 1, len(p) + 1))
    wires = [cq.Wire.assembleEdges([cq.Edge.makeSpline([cq.Vector(x, y, z) for x, z in p + d*n], periodic=True, parameters=par)])
             for y, d in sections]
    from OCP.BRepLib import BRepLib
    from OCP.TopoDS import TopoDS
    so = TopoDS.Solid_s(cq.Solid.makeLoft(wires, ruled=True).wrapped)
    BRepLib.OrientClosedSolid_s(so)                                 # ThruSections may return it inside out
    return cq.Solid(so)


def profile_solid(poly, y0, y1, c=1.0, step=0.8, skin=0.0):
    """Extrude a shapely polygon (with holes) over Y in [y0, y1] with a 45 deg chamfer of
    size c on both faces. Every ring becomes one closed spline, so the walls are smooth
    and the build is fast. The outline must be fair (corner radius > c, see fea/smooth.py).
    skin > 0 closes the windows with a skin of that thickness at the y1 face."""
    import shapely.geometry.polygon as _sp
    poly = _sp.orient(poly, 1.0)                                    # material on the left of every ring
    body = _spline_loft(_ring_samples(poly.exterior.coords, step), [(y0, c), (y0 + c, 0), (y1 - c, 0), (y1, c)])
    e = 0.3                                                         # windows run 0.3 mm past both faces
    top = [(y1 - skin, 0)] if skin else [(y1 - c, 0), (y1 + e, c + e)]
    holes = [_spline_loft(_ring_samples(h.coords, step), [(y0 - e, c + e), (y0 + c, 0)] + top)
             for h in poly.interiors]
    if holes:
        body = body.cut(*holes)
    return cq.Workplane().add(body)


def prism(pts, y0, y1):
    """Polygon in the XZ plane, extruded over Y in [y0, y1]."""
    s = cq.Workplane("XZ").polyline(pts).close().extrude(y1 - y0)
    bb = s.val().BoundingBox()
    return s.translate((0, y0 - bb.ymin, 0))

def hull2d(pts):
    pts = sorted(set(pts))
    def cross(o, a, b):
        return (a[0]-o[0])*(b[1]-o[1]) - (a[1]-o[1])*(b[0]-o[0])
    lo, up = [], []
    for p in pts:
        while len(lo) >= 2 and cross(lo[-2], lo[-1], p) <= 0: lo.pop()
        lo.append(p)
    for p in reversed(pts):
        while len(up) >= 2 and cross(up[-2], up[-1], p) <= 0: up.pop()
        up.append(p)
    return lo[:-1] + up[:-1]

def circ_pts(c, r, n=48):
    return [(c[0] + r*math.cos(2*math.pi*i/n), c[1] + r*math.sin(2*math.pi*i/n)) for i in range(n)]

def soften(s, r=2.0, optional=False):
    """Round the edges along Y. optional=True: return the solid unrounded if OCC cannot fillet it
    (only the v2 reference plate, used for the FE comparison, needs that)."""
    if not optional:
        return s.edges("|Y").fillet(r)
    try:
        return s.edges("|Y").fillet(r)
    except Exception:
        return s

def mirror_y(s):
    return s.mirror("XZ")


# ---------------- parts ----------------
BRIDGE_BOLTS = [(-158.0, UNDER - 30.0), (-92.0, UNDER - 30.0)]  # hanger -> bridge cheeks, along Y, 30 mm below the tabletop
BRIDGE_BOLT_L, WASHER6_T = 25.0, 1.6                             # M6x25 DIN 912 + DIN 125 washer under the head
CHEEK_GAP = 0.6                                                  # cheek inner face to hanger, each side
CHEEK_Y0 = Y_KN0 + KN_T + CHEEK_GAP                              # cheek inner face (70.6)
CHEEK_T = BRIDGE_BOLT_L - WASHER6_T - CHEEK_GAP - KN_T           # 10.8: the bolt tip ends flush at the hanger inner face
CHEEK_Y1 = CHEEK_Y0 + CHEEK_T                                    # cheek outer face (81.4)
CHEEK_LEAD = 2.0                                                 # 45 deg lead-in on the cheeks' bottom inner edges
HANGER_TOP = UNDER - 16.0                                        # hanger tops press up against the bridge
BRIDGE_T = 16.0
# S1-S4 on a grid; S5, S6 (front row) sit 8 mm behind the anchor flange's rear face and inside its end
# gussets, so the countersunk heads and the driver have room
BRIDGE_SCREWS = [(x, y) for x in (-158.0, -122.0) for y in (-32.0, 32.0)] + [(-92.0, -27.0), (-92.0, 27.0)]
BRIDGE_X = (-170.0, PLANK_BACK)        # the front face (and the anchor flange) sits against the back of the plank
# Plank anchor: a flange hangs from the bridge against the plank's back face; 2x M6x25 DIN 912 + DIN 125
# washer through it into M6x15 screw-in wood inserts in the plank. Takes the tipping moment off the
# front table screws (review O6). Width limited by the side plates in the fold sweep.
ANCHOR_T = 10.0                        # flange thickness (X)
ANCHOR_W = 40.0                        # half width, |y| <= 40
ANCHOR_BOLTS = [(-22.0, UNDER - 25.0), (22.0, UNDER - 25.0)]   # (y, z) on the plank's back face
ANCHOR_ZB = UNDER - 35.0               # flange bottom
ANCHOR_GUSSET = (14.0, 5.0)            # gusset leg along the bridge underside / down the flange, thickness
ANCHOR_GUSSET_Y = (0.0, ANCHOR_W - ANCHOR_GUSSET[1]/2, -ANCHOR_W + ANCHOR_GUSSET[1]/2)   # one in the middle, one at each end


def desk_bridge():
    """Screwed to the tabletop first (against the plank). Two cheeks reach down outside
    the hangers; each hanger bolts to its cheek from the side, 30 mm below the tabletop,
    so a screwdriver fits straight on. Triangle pockets underneath keep it light.
    A flange between the side plates bolts to the back of the plank (optional, see ANCHOR_*).
    Printed table-side down: cheeks, flange and pockets face up."""
    w = Y_KN0 - 0.3                       # inner region between the hangers
    yo, yc = CHEEK_Y0, CHEEK_Y1           # cheek inner / outer face
    x0, x1 = BRIDGE_X
    zb = UNDER - BRIDGE_T
    zc = BRIDGE_BOLTS[0][1] - 14          # cheek bottom
    s = box(x0, x1, -yc, yc, zb, UNDER).edges("<Z").chamfer(1.5)
    for sg in (1, -1):
        ch = prism([(x0, UNDER), (x1, UNDER), (x1, zc + 6), (x1 - 6, zc), (x0 + 6, zc), (x0, zc + 6)], yo, yc)
        s = s.union(ch if sg > 0 else mirror_y(ch))
    # triangle pockets from below (6 mm skin stays against the table)
    import shapely.geometry as _sg
    keep = [(x, 0) for x, _ in BRIDGE_SCREWS] + BRIDGE_SCREWS
    side, rib = 26.0, 5.0
    hgt = side*math.sqrt(3)/2
    for i in range(-6, 7):
        for j in range(-3, 4):
            up = (i + j) % 2 == 0
            cxp = -128 + j*hgt
            cyp = i*side/2
            tri = [(cxp - hgt/3, cyp - side/2), (cxp - hgt/3, cyp + side/2), (cxp + 2*hgt/3, cyp)] if up else \
                  [(cxp + hgt/3, cyp - side/2), (cxp + hgt/3, cyp + side/2), (cxp - 2*hgt/3, cyp)]
            t = _sg.Polygon(tri).buffer(-rib/2)
            if t.is_empty: continue
            t = t.intersection(_sg.box(x0 + 6, -w + 8, x1 - ANCHOR_T - 2, w - 8))   # not under the anchor flange
            for yg in ANCHOR_GUSSET_Y:                                               # nor under its gussets
                t = t.difference(_sg.box(x1 - ANCHOR_T - ANCHOR_GUSSET[0] - 2, yg - ANCHOR_GUSSET[1]/2 - 2, x1, yg + ANCHOR_GUSSET[1]/2 + 2))
            for kx, ky in keep:
                t = t.difference(_sg.Point(kx, ky).buffer(9))
            if t.is_empty or t.area < 40: continue
            geoms = [t] if t.geom_type == "Polygon" else [g for g in t.geoms if g.area > 40]
            for g_ in geoms:
                g_ = g_.buffer(-1).buffer(1)
                if g_.is_empty or g_.geom_type != "Polygon": continue
                pk = cq.Workplane("XY").polyline(list(g_.exterior.coords)[:-1]).close().extrude(BRIDGE_T - 6).translate((0, 0, zb - 0.01))
                s = s.cut(pk)
    for bx, bz in BRIDGE_BOLTS:     # print up = -Z (part is flipped), so teardrops point -Z
        s = s.cut(tear_y(bx, bz, BOLT6/2, -yc - 1, -yo + 1, up=-1))
        s = s.cut(tear_y(bx, bz, BOLT6/2, yo - 1, yc + 1, up=-1))
    for sg in (1, -1):                    # 45 deg lead-in on the cheeks' bottom inner edges
        s = s.cut(prism_yz([(sg*(yo - 0.01), zc - 0.01), (sg*(yo + CHEEK_LEAD), zc - 0.01), (sg*(yo - 0.01), zc + CHEEK_LEAD + 0.01)], x0 - 1, x1 + 1))
    s = s.union(anchor_flange())
    for ay, az in ANCHOR_BOLTS:           # print up = -Z
        s = s.cut(tear_x(ay, az, BOLT6/2, x1 - ANCHOR_T - 1, x1 + 1, up=-1))
    for x, y in BRIDGE_SCREWS:            # after the flange: nothing may fill a countersink
        s = s.cut(zcyl(x, y, BOLT6/2, zb - 1, UNDER + 1))
        s = s.cut(cq.Workplane().add(cq.Solid.makeCone(6.3, 3.25, 3.1, cq.Vector(x, y, zb - 0.01), cq.Vector(0, 0, 1))))
    return s


def anchor_flange():
    """Flange under the bridge against the plank's back face, with two gussets per side of the
    bolts and one in the middle. Walls only: prints upright on the flipped bridge."""
    x1 = BRIDGE_X[1]; xf = x1 - ANCHOR_T; zb = UNDER - BRIDGE_T; zf = ANCHOR_ZB; c = 6.0
    f = prism_yz([(-ANCHOR_W, UNDER - 1), (ANCHOR_W, UNDER - 1), (ANCHOR_W, zf + c), (ANCHOR_W - c, zf),
                  (-ANCHOR_W + c, zf), (-ANCHOR_W, zf + c)], xf, x1)
    g, gt = ANCHOR_GUSSET
    for yg in ANCHOR_GUSSET_Y:
        f = f.union(prism([(xf + 1, UNDER - 1), (xf - g, UNDER - 1), (xf - g, zb), (xf + 1, zb - g)], yg - gt/2, yg + gt/2))
    return f


HANGER_SKIN = 2.0                                                 # window skin on the hanger outer face (prints first, on the bed); no window when HANGER_SOLID
HANGER_SOLID = True      # hanger outline without the window, left column widened (fea/smooth.py); side-load stiffness
HANGER_INFILL = 1.0      # print the hangers at 100 % infill: 2.5x the core modulus of 40 % gyroid (side sway, fea/budget.py)
HANGER_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "hanger_profile.json")


def hanger(side=+1):
    """Bolts sideways to the desk bridge, bears against the tabletop and the back of
    the plank; carries the pivot bolt and the plunger. Outline from the topology
    optimisation (fea/hanger_opt.py). Pure extrusion: the same STL serves both sides."""
    y0, y1 = Y_KN0, Y_KN0 + KN_T                    # 58..70
    import shapely.geometry as _sg
    prof = json.load(open(HANGER_FILE))
    holes = [h for h in prof["holes"] if abs(_area([tuple(p) for p in h[:-1]])) > 120]
    s = profile_solid(_sg.Polygon(prof["exterior"], holes), y0, y1, 1.0, skin=HANGER_SKIN)   # finger guard: the plate moves 1 mm behind the window
    s = s.cut(ycyl(P[0], P[1], AXLE_HOLE/2, y0 - 1, y1 + 1))
    s = s.cut(ycyl(K[0], K[1], PIN_GUIDE/2, y0 - 1, y1 + 1))    # plunger pin guide
    for dx, dz in PL_INS:
        s = s.cut(ycyl(K[0] + dx, K[1] + dz, INS3_D/2, y1 - INS3_DEPTH, y1 + 1))
    for bx, bz in BRIDGE_BOLTS:                                 # M6 from the bridge cheek into a heat-set insert on the inner face
        s = s.cut(ycyl(bx, bz, BOLT6/2, y0 - 1, y1 + 1))
        s = s.cut(ycyl(bx, bz, INS6_D/2, y0 - 1, y0 + INS6_L + 1))   # printed inner face up: round hole, depth L + 1
    if side < 0:
        s = mirror_y(s)
    return s


PROFILE_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "plate_profile.json")


def side_plate_solid_v2(y0, y1):
    """v2 plate (before optimisation), kept for comparison."""
    body = ycyl(P[0], P[1], 21, y0, y1)
    body = body.union(ycyl(H[0], H[1], 18, y0, y1))
    body = body.union(prism([(P[0], ARM_Z[0]), (UP_X[1], ARM_Z[0]), (UP_X[1], ARM_Z[1]), (P[0], ARM_Z[1])], y0, y1))
    leg = [(UP_X[0], ARM_Z[0]), (UP_X[1], ARM_Z[0]), (40, -235), (40, -282), (-8, -282), (-8, -235)]
    body = body.union(prism(leg, y0, y1))
    sector = [P] + [(P[0] + (Q_R + 7)*math.cos(math.radians(a)), P[1] + (Q_R + 7)*math.sin(math.radians(a))) for a in range(-150, 1, 5)]
    return body.union(prism(sector, y0, y1))


def side_plate(side=+1, optimised=True):
    """Main frame plate. Outline from the topology optimisation (fea/topopt.py ->
    plate_profile.json). Built for +Y side; mirror for -Y."""
    y0, y1 = Y_IN, Y_OUT
    if optimised:
        import shapely.geometry as _sg
        prof = json.load(open(PROFILE_FILE))
        holes = [h for h in prof["holes"] if abs(_area([tuple(p) for p in h[:-1]])) > 120]   # windows; bolt holes are recut below
        body = profile_solid(_sg.Polygon(prof["exterior"], holes), y0, y1, 1.0)
    else:
        body = soften(side_plate_solid_v2(y0, y1), 2.5, optional=True)
    for c in (P, H):
        body = body.cut(ycyl(c[0], c[1], (BRG_OD + BRG_FIT)/2, Y_POCKET, y1 + 1))
        body = body.cut(ycyl(c[0], c[1], 8.0, y0 - 1, y1 + 1))
    body = body.cut(ycyl(L[0], L[1], BOLT6/2, y0 - 1, y1 + 1))
    body = body.cut(ycyl(SPR_S[0], SPR_S[1], INS3_D/2, y1 - INS3_DEPTH, y1 + 1))   # spring spool insert
    # folded hole: plain pin hole. Deployed hole: seat for a TPU bushing, so the pin is
    # held without rattle and the frame can give a little against the spring-loaded cap.
    body = body.cut(ycyl(Q[0], Q[1], PIN_HOLE/2, y0 - 1, y1 + 1))
    body = body.cut(cq.Workplane().add(cq.Solid.makeCone(PIN_HOLE/2 + PIN_CONE, PIN_HOLE/2, PIN_CONE, cq.Vector(Q[0], y1 + 0.01, Q[1]), cq.Vector(0, -1, 0))))
    body = body.cut(ycyl(K[0], K[1], (BUSH_OD + BUSH_FIT)/2, y1 - BUSH_L, y1 + 1))      # blind bushing seat (outer face prints up)
    body = body.cut(ycyl(K[0], K[1], BUSH_FLOOR_D/2, y0 - 1, y1))
    for c in XB_HOLES + PL_HOLES:
        body = body.cut(ycyl(c[0], c[1], BOLT6/2, y0 - 1, y1 + 1))
    for c in XB_HOLES:      # flush socket heads: the hanger passes over XB0 when folded (124..140 deg)
        body = body.cut(ycyl(c[0], c[1], XB_CB[0]/2, y1 - XB_CB[1], y1 + 1))
    if side < 0:
        body = mirror_y(body)
    return body


def _area(pts):
    return 0.5*sum(pts[i][0]*pts[i-1][1] - pts[i-1][0]*pts[i][1] for i in range(len(pts)))


XB_HOLES = [(-55.0, -133.0), (-21.0, -136.0)]     # clear of the folded plunger hole Q (-40, -135)
WASHER6 = (12.0, 1.6)                             # DIN 125 M6 washer (OD, thickness) under every M6 head
XB_CB = (12.6, 6.5 + WASHER6[1])                  # counterbore (D, depth) in the plate's outer face: M6 socket head on a washer
XB_FL_T, XB_WEB_T = 8.0, 6.0                      # x-brace flange and web thickness
PL_HOLES = [(-2.0, -276.0), (33.0, -254.0), (-2.0, -254.0)]   # platform bolts: three per side in the solid foot (fea/joint_features.py)
SKIRT_X0 = 45.0                                   # platform edge skirts start here (clear straight access to the rib inserts)
RIB_T = 9.0                                       # platform rib thickness: M6 insert (7.8 deep from the plate side) + 1.2 mm floor


def tube():
    """Spacer tube between the side plates (pivot and cap hinge). Prints standing."""
    s = ycyl(0, 0, 13, -Y_IN + 1, Y_IN - 1)
    return s.cut(ycyl(0, 0, BOLT8/2 - 0.05, -60, 60))


CLIP_ANG = -135.0     # cable channel position on the pivot tube (deg in X-Z from +X): rear-down, along the deployed cable
CLIP_CBL = 5.5        # channel diameter (round USB cable up to 5 mm)


def cable_clip():
    """Snap-on clip for the stick's USB cable on the pivot tube (fixed, the frame turns around it).
    A C-shape over 220 deg (2 mm wall) with a boss carrying a straight channel along the tube's
    tangent. The cable is pressed in through a 45 deg entry slot narrower than the cable.
    Built about the tube axis (Y), like tube(). Prints flat (+Y up): teardrop channel, 45 deg slot."""
    import shapely.geometry as _sg, shapely.affinity as _sa
    ri, ro, w = 13.0, 15.0, 10.0
    rc = ro + 0.8 + CLIP_CBL/2                         # channel centre radius (2.8 mm wall to the bore)
    gap = 140.0
    a0 = math.radians(CLIP_ANG + 180 + gap/2)          # C from a0 to a0 + 220 deg (opening faces away from the channel)
    arc = [(r*math.cos(a0 + t*math.radians(360 - gap)), r*math.sin(a0 + t*math.radians(360 - gap)))
           for r, ts in ((ro, [i/96 for i in range(97)]), (ri, [1 - i/96 for i in range(97)])) for t in ts]
    c = _sg.Polygon(arc)
    for a in (a0, a0 + math.radians(360 - gap)):       # round tips
        c = c.union(_sg.Point((ri + ro)/2*math.cos(a), (ri + ro)/2*math.sin(a)).buffer((ro - ri)/2, 24))
    boss = _sg.box(-9, ri + 0.5, 9, rc + CLIP_CBL/2 + 2.2).buffer(-2, 16).buffer(2, 16)
    boss = boss.union(_sg.box(-9, ri + 0.5, 9, rc))
    boss = _sa.rotate(boss, CLIP_ANG - 90, origin=(0, 0))
    prof = c.union(boss).difference(_sg.Point(0, 0).buffer(ri, 96)).buffer(0).simplify(0.02)
    # sketch in (x, z): XZ workplane has local y = world Z, normal -Y
    s = cq.Workplane("XZ").polyline(list(prof.exterior.coords)[:-1]).close().extrude(-w).translate((0, -w/2, 0))
    # channel: teardrop (tip +Y) along the tangent, plus a 45 deg entry slot (outward and +Y), 3.4 wide
    r_ = CLIP_CBL/2
    sec = _sg.Point(0, 0).buffer(r_, 48).union(_sg.Polygon([(-r_/math.sqrt(2), r_/math.sqrt(2)), (0, r_*math.sqrt(2)), (r_/math.sqrt(2), r_/math.sqrt(2))]))
    sec = sec.union(_sa.rotate(_sg.box(0, -1.7, 20, 1.7), 45, origin=(0, 0)))
    # section plane (n = radial, y): extrude along the tangent t, then place at rc on CLIP_ANG
    sec = sec.simplify(0.02)
    ch = cq.Workplane("XY").polyline(list(sec.exterior.coords)[:-1]).close().extrude(30).translate((0, 0, -15))
    # local (x = n radial, y = y, z = t tangent) -> world
    th = math.radians(CLIP_ANG)
    n_, t_ = (math.cos(th), math.sin(th)), (-math.sin(th), math.cos(th))
    M_ = cq.Matrix([[n_[0], 0, t_[0], rc*n_[0]], [0, 1, 0, 0], [n_[1], 0, t_[1], rc*n_[1]]])
    ch = cq.Workplane().add(ch.val().transformGeometry(M_))
    s = s.cut(ch)
    return s.faces(">Y or <Y").edges().chamfer(0.5)


def inner_spacer():
    """Bridges tube end -> inner race through the plate's 16 mm hole. 5.8 mm long: the frame
    bolts pull the plates 0.2 mm in onto the x-brace and the ribs (Y_JOINT), so the inner race
    lines up with the outer race and the stack has no axial misfit. The M8 axle fills the 608
    bore itself, so no sleeve is needed."""
    L_ = (Y_POCKET - (Y_IN - Y_JOINT)) - (Y_IN - 1)
    s = zcyl(0, 0, 5.75, 0, L_)
    return s.cut(zcyl(0, 0, BOLT8/2 - 0.05, -1, L_ + 1))


CAP_Z0 = 0.8                  # underside of cap bridge and cap legs above the tabletop at cap 0 deg:
                              # the TPU pad (0.5 proud) then sits flat, 0.3 mm above the nominal top
CAP_TOP = 15.0                # cap bridge and leg arm height (top at CAP_Z0 + CAP_TOP): the arm carries the hook's bending
BR_X = (-30.0, 12.0)          # bridge bolt X positions
BR_Z = CAP_Z0 + 6.0           # bridge bolt height


def cap_leg_profile():
    import shapely.geometry as _sg, shapely.ops as _so
    z0, zt = CAP_Z0, CAP_Z0 + CAP_TOP
    parts = [_sg.Polygon([(UP_X[0], L[1] - 12), (UP_X[1], L[1] - 12), (UP_X[1], zt), (UP_X[0], zt)]),
             _sg.Polygon([(-39, z0), (UP_X[1], z0), (UP_X[1], zt), (-45, zt), (-45, z0 + 6)]),
             _sg.Point(H).buffer(15, 64),
             _sg.Polygon([(UP_X[0] + 2, -177), (UP_X[0] + 2, -154), (-13.5, -163), (-13.5, -177)])]   # tail: 1.5 mm margin around the stop lug's root
    p = _so.unary_union(parts)
    return p.buffer(2.5, join_style=1).buffer(-2.5, join_style=1).buffer(-1.5, join_style=1).buffer(1.5, join_style=1)


KEY = dict(x0=-24.0, x1=6.0, h=3.0, c=0.2)   # V key: leg tongue into a groove in the bridge end, between the M3 screws
# The tongue (45 deg flanks, h deep, 2h wide at the root, centred on BR_Z) carries the shear between
# bridge and leg, so the M3 inserts only clamp. c: clearance of the groove all round.


def key_prism(grow=0.0):
    """V tongue on the +Y leg (world frame), grown by `grow` on every face (groove: grow = KEY['c'])."""
    k, y = KEY, Y_KN0
    pts = [(y + 1.0, BR_Z - k['h'] - 1.0 - grow*math.sqrt(2)), (y + 1.0, BR_Z + k['h'] + 1.0 + grow*math.sqrt(2)),
           (y - k['h'] - grow*math.sqrt(2), BR_Z)]
    return prism_yz(pts, k['x0'] - grow, k['x1'] + grow)


LUG_PAD = 1.0                 # TPU strip glued on the lug's bottom face: damps the closed stop (cap released away from the table)


def lug_pad():
    """TPU strip for the lug's bottom face (the face that meets the plate at the closed stop), printed flat."""
    return box(0, 9.0, 0, 8.0, 0, LUG_PAD)


def cap_leg(side=+1):
    y0, y1 = Y_KN0, Y_KN0 + CAPLEG_T
    s = profile_solid(cap_leg_profile(), y0, y1, 1.0)
    s = s.cut(ycyl(H[0], H[1], AXLE_HOLE/2, y0 - 1, y1 + 1))
    s = s.cut(ycyl(L[0], L[1], BOLT6/2, y0 - 1, y1 + 1))
    s = s.cut(ycyl(SPR_C[0], SPR_C[1], INS3_D/2, y1 - INS3_DEPTH, y1 + 1))   # spring spool insert
    for x in BR_X:
        s = s.cut(ycyl(x, BR_Z, 3.4/2, y0 - 1, y1 + 1))
        s = s.cut(ycyl(x, BR_Z, 3.1, y1 - 3, y1 + 1))       # M3 head counterbore
    # stop lug, reaching in over the side plate: its front face sits 0.6 mm behind the
    # plate's down-leg edge (closed stop); its top corner meets the arm underside at CAP_OPEN
    xe = lambda z: UP_X[0] + (-8 - UP_X[0]) * (ARM_Z[0] - z) / (ARM_Z[0] + 235)
    zb = -175 + LUG_PAD                                              # room for the TPU strip on the bottom face (the closed stop)
    lug = [(-12, zb), (xe(zb) - 0.6, zb), (xe(-165) - 0.6, -165), (-12, -165)]
    lug = list(_round(lug, STOP_R).exterior.coords)[:-1]           # R 2 corners: the plate's stop notches get the same radius
    s = s.union(prism(lug, Y_IN + 5, y0 + 2.0))                   # root runs 2 mm into the leg, past the 1 mm chamfer
    s = s.union(key_prism())                                      # V key into the cap bridge (prints on the up face)
    if side < 0:
        s = mirror_y(s)
    return s


STOP_R = 2.0                  # corner radius of the stop lug (and of the four stop notches in the plate)


def _round(pts, r):
    import shapely.geometry as _sg
    return _sg.Polygon(pts).buffer(-r, 64, join_style=1).buffer(r, 64, join_style=1)


def stop_lug():
    """Envelope of the stop lug for carving the side plate (fea/postprocess.py, smooth.py,
    joint_features.py): slightly larger than the CAD lug in cap_leg(), corners R STOP_R."""
    return _round([(-12, -175), (0.8, -175), (1.6, -165), (-12, -165)], STOP_R)


def cap_bridge():
    w = Y_KN0 - 0.3
    s = prism([(-39, 0), (UP_X[1] - 3, 0), (UP_X[1], 3), (UP_X[1], CAP_TOP - 3), (UP_X[1] - 3, CAP_TOP), (-42, CAP_TOP), (-45, CAP_TOP - 3), (-45, 6)], -w, w)   # 45 deg chamfers print cleanly face-down
    for x in BR_X:
        s = s.cut(tear_y(x, 6, INS3_D/2, w - INS3_DEPTH, w + 1, up=-1))
        s = s.cut(tear_y(x, 6, INS3_D/2, -w - 1, -w + INS3_DEPTH, up=-1))
    s = cap_bridge_pocket(s)
    g = key_prism(KEY["c"]).translate((0, 0, -CAP_Z0))                 # V grooves for the legs' keys
    s = s.cut(g).cut(mirror_y(g))
    return s.translate((0, 0, CAP_Z0))


PAD = dict(x0=-36.0, x1=20.0, w=47.0, lip=1.0, lip_t=0.8, chamber=1.4, proud=0.5, gap=0.15,
           land_l=7.0, land_h=1.2, land_tilt=2.5)
def pad_land_x1(mount='R'):
    """Front end of the pad's land for a mount: 5 mm behind the round-over of the top edge where it sits
    furthest back (opening the cap 1 deg moves the land 2.4 mm forward). Only the TPU pad differs per mount."""
    return min(MOUNTS[mount]['top']) - EDGE_R - 5.0


PAD_LAND_X1 = pad_land_x1('R')                  # the modelled pad (right mount, -19); left mount -26
# The cap is a hook: it holds by friction at its contact on the tabletop, and the friction it needs
# is |x - H_x| / (z - H_z) (contact behind the hinge). So the pad carries a TPU land close to the
# front edge: land_l long, land_h proud of the pad at its front end, the face tilted land_tilt deg
# (rear end higher), so the contact stays at the land's front end on thinner tabletops too.
# TPU grip pad under the cap bridge: a dovetail pocket. The opening is 1 mm smaller all round
# than the chamber; the walls run out at 45 deg over the lip height (lip = lip_t + 0.2), then
# straight to the roof. Printed bridge-underside up, the 45 deg walls need no support.
# The pad's flange has the same 45 deg edge and snaps in (glue as well).


def _frustum(x0, x1, w, d, z0, z1):
    """Box x0..x1, -w..w at z0 that grows by d on every side at z1 (45 deg if d = z1 - z0)."""
    a = cq.Workplane("XY").workplane(offset=z0).center((x0 + x1)/2, 0).rect(x1 - x0, 2*w)
    return a.workplane(offset=z1 - z0).rect(x1 - x0 + 2*d, 2*w + 2*d).loft()


def cap_bridge_pocket(s):
    p = PAD
    zr = p['lip_t'] + p['chamber']                                  # roof
    s = s.cut(box(p['x0'], p['x1'], -p['w'], p['w'], p['lip'] - 0.01, zr))                       # chamber
    s = s.cut(_frustum(p['x0'] + p['lip'], p['x1'] - p['lip'], p['w'] - p['lip'], p['lip'], 0, p['lip']))   # 45 deg dovetail
    return s.cut(box(p['x0'] + p['lip'], p['x1'] - p['lip'], -p['w'] + p['lip'], p['w'] - p['lip'], -1, 0.01))


def tpu_pad(installed=False, mount='R'):
    """Flange (in the chamber) + body (through the lip opening, 0.5 mm proud).
    Built flange-down for printing; installed=True places it in the cap bridge."""
    p, g = PAD, PAD['gap']
    zr = p['lip_t'] + p['chamber']
    fl_t = zr - p['lip'] - 0.05                                     # straight part of the flange (0.05 below the roof)
    body_t = p['proud']
    fl = box(p['x0'] + g, p['x1'] - g, -p['w'] + g, p['w'] - g, 0, fl_t)
    dv = _frustum(p['x0'] + p['lip'] + g, p['x1'] - p['lip'] - g, p['w'] - p['lip'] - g, p['lip'], 0, p['lip']).mirror("XY").translate((0, 0, fl_t + p['lip']))
    bd = box(p['x0'] + p['lip'] + g, p['x1'] - p['lip'] - g, -p['w'] + p['lip'] + g, p['w'] - p['lip'] - g, fl_t + p['lip'] - 0.01, fl_t + p['lip'] + body_t)
    s = fl.union(dv).union(bd)
    zb = fl_t + p['lip'] + body_t - 0.01                            # land on the body face
    x1 = PAD_LAND_X1 if mount == 'R' else pad_land_x1(mount)
    x0 = x1 - p['land_l']
    hr = p['land_h'] - p['land_l'] * math.tan(math.radians(p['land_tilt']))
    land = prism([(x0, zb), (x1, zb), (x1, zb + p['land_h'] - 0.5), (x1 - 0.5, zb + p['land_h']), (x0, zb + hr)],
                 -p['w'] + p['lip'] + g, p['w'] - p['lip'] - g)
    s = s.union(land)
    if installed:   # flip: body down, flange top 0.05 below the chamber roof
        s = s.mirror("XY")
        bb = s.val().BoundingBox()
        s = s.translate((0, 0, CAP_Z0 + zr - 0.05 - bb.zmax))
    return s


XBRACE_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "xbrace_profile.json")


def xbrace_frame():
    """Top plane of the x-brace: world (x, z) = origin + rotation of local (x', z') by the tilt."""
    d = json.load(open(XBRACE_FILE))
    return d, d["origin"], d["tilt"]


def xbrace_local(x, z):
    """World (x, z) -> brace-local (x', z'): x' along the top plane, z' = 0 on it."""
    d, (ox, oz), tilt = xbrace_frame()
    t = math.radians(tilt)
    dx, dz = x - ox, z - oz
    return dx*math.cos(t) + dz*math.sin(t), -dx*math.sin(t) + dz*math.cos(t)


def xbrace():
    """Ties the two side plates under the arm. Shape from the 3D topology optimisation for the
    side load (fea/brace_topo3d.py, brace_outline.py): a horizontal shear web (X-truss, top view)
    and two flanges on the plates' inner faces, 1.2 mm inside the plate outline. M6 heat-set
    inserts at XB_HOLES, pressed in from the plate side. The top face is one plane, tilted with
    the arm's top edge: the brace prints on it, flanges up, so nothing overhangs."""
    import shapely.geometry as _sg, shapely.affinity as _sa
    d, (ox, oz), tilt = xbrace_frame()
    yi = Y_JOINT
    fl = _sg.Polygon(d["flange"]["exterior"], d["flange"]["holes"])
    web = _sg.Polygon(d["web"]["exterior"], d["web"]["holes"])
    out = profile_solid(fl, yi - XB_FL_T, yi, 0.8)
    out = out.union(mirror_y(out))
    # web: built as an X-Z profile extruded over [-t, 0.1], then turned so the extrusion is +Z.
    # One cut 0.1 below the tops makes the whole top face one exact plane (the spline tops only
    # nearly coincide, which leaves cracks in the mesh); the 0.8 chamfers stay 0.7 mm.
    w = profile_solid(_sa.scale(web, 1, -1, origin=(0, 0)), -XB_WEB_T, 0.1, 0.8)
    w = w.rotate((0, 0, 0), (1, 0, 0), 90)
    out = out.union(w).intersect(box(-300, 300, -100, 100, -100, -0.1)).translate((0, 0, 0.1))
    for hx, hz in XB_HOLES:
        lx, lz = xbrace_local(hx, hz)
        out = out.cut(ycyl(lx, lz, INS6_D/2, -yi - 1, -yi + XB_FL_T + 1))     # insert holes through the flanges
        out = out.cut(ycyl(lx, lz, INS6_D/2, yi - XB_FL_T - 1, yi + 1))
    qx, qz = xbrace_local(*Q)       # relief for the folded plunger pin tip
    for s_ in (1, -1):
        y0 = yi - XB_FL_T - 1 if s_ > 0 else -yi - 1
        out = out.cut(tear_y(qx, qz, 4.5, y0, y0 + XB_FL_T + 2, up=-1))     # printed top-down: print-up = local -Z
    return out.rotate((0, 0, 0), (0, 1, 0), -tilt).translate((ox, 0, oz))


def platform_outline():
    """Top-view outline (x, y) of the platform truss (from fea/platform_topo.py, platform_outline.py)."""
    import shapely.geometry as _sg
    d = json.load(open(PLAT_PROFILE_FILE))
    return _sg.Polygon(d["exterior"], d["holes"])


def platform():
    """Platform under the stick: a top-view truss of depth PLAT_D whose layout comes from the 3D
    topology optimisation (fea/platform_topo.py), solid pads under the 8 rubber feet (seat pockets)
    and the 2 stick bolts (M6 x 16 from below, head and washer in a counterbore), and two ribs that
    bolt to the plates' feet. Prints top face down: every wall is vertical."""
    import shapely.affinity as _sa
    zt, zb = PLAT_TOP, PLAT_TOP - PLAT_D
    s = profile_solid(_sa.scale(platform_outline(), 1, -1, origin=(0, 0)), zb, zt, 1.0)
    s = s.rotate((0, 0, 0), (1, 0, 0), 90)
    rib_in, rib_out = Y_JOINT - RIB_T, Y_JOINT
    # bolt holes to the plates (PL_HOLES): cut from the slab and from the ribs before the union (a cut
    # after the union left the joined spline solid without them). M6 teardrop through each rib; M6
    # insert melted in from the rib's outer face (the plate side), floor at the inner face; the bolt
    # pulls the insert onto the plate (as at the x-brace)
    pl = None
    for (hx, hz) in PL_HOLES:
        for sg in (+1, -1):
            c = tear_y(hx, hz, BOLT6/2, rib_in - 1, rib_out + 1, up=-1).union(
                ycyl(hx, hz, INS6_D/2, rib_out - INS6_L - 1, rib_out + 1))
            c = c if sg > 0 else mirror_y(c)
            pl = c if pl is None else pl.union(c)
    s = s.cut(pl)
    r = prism(plat_rib_profile(), rib_in, rib_out)
    s = s.union(r.union(mirror_y(r)).cut(pl))
    # the other cuts in three groups, one boolean per group (single cuts in a row, or one cutter for
    # all, leave the spline solid invalid)
    notch, feet, bolts = [], [], []
    for sg in (+1, -1):     # notches where the side plates pass
        y_a, y_b = (Y_IN - 0.4, Y_OUT + 0.6) if sg > 0 else (-Y_OUT - 0.6, -Y_IN + 0.4)
        notch.append(box(PLAT_X[0] - 1, 41.0, y_a, y_b, zb - 1, zt + 1))
    for (fx, fy) in STICK_FEET:                       # foot seats
        feet.append(zcyl(fx, fy, FOOT_POCKET[0]/2, zt - FOOT_POCKET[1], zt + 1))
    for (bx, by) in STICK_BOLTS:                      # stick bolts: M6 x 16 from below, head + washer in a counterbore
        bolts.append(zcyl(bx, by, BOLT6/2, zb - 1, zt + 1))
        bolts.append(zcyl(bx, by, STICK_CB[0]/2, zb - 1, zt - STICK_CB[1]))
    for grp in (notch, feet, bolts):
        c = grp[0]
        for k in grp[1:]:
            c = c.union(k)
        s = s.cut(c)
    return s


def stepped_bridge(x, y, z, d, span, up=+1):
    """Cutters for a two-step bridge where a round hole (diameter d) leaves a flat ceiling at
    height z (axis Z): first layer a d-wide slot across the pocket (span, along X), then a
    d x d square, then the round hole. Each layer bridges onto the one below it. up = +1:
    ceiling faces down (pocket below z); up = -1: mirrored."""
    t = 0.4                                       # two 0.2 mm layers per step
    z0 = z if up > 0 else z - t
    sl = box(x - span/2, x + span/2, y - d/2, y + d/2, z0 - 0.01*up, z0 + t)
    z1 = z + up*t if up > 0 else z - 2*t
    sq = box(x - d/2, x + d/2, y - d/2, y + d/2, z1 - 0.01, z1 + t)
    return sl.union(sq)


def _arc_sector(r0, r1, a_mid, arc, z0, z1, c=0.0):
    """Annular sector between radii r0..r1, centred on angle a_mid (deg) with the given arc,
    over z0..z1 (axis Z); c = 45 deg chamfer on the top edges."""
    prof = [(r0, z0), (r1, z0), (r1, z1 - c), (r1 - c, z1), (r0 + c, z1), (r0, z1 - c)] if c else [(r0, z0), (r1, z0), (r1, z1), (r0, z1)]
    s = cq.Workplane("XZ").polyline(prof).close().revolve(arc, (0, 0, 0), (0, 1, 0))
    return s.rotate((0, 0, 0), (0, 0, 1), a_mid - arc/2)


def plunger_housing():
    """DIY index plunger with a park position. Pin: M6 rod (PIN_L), two jammed M6 nuts as a
    collar inside the chamber, compression spring (0.8 x 10 x 20) between collar and roof,
    knob clamped between two M6 nuts on the outer end. Two lugs on the housing end sit in
    two slots in the knob when engaged; pull the knob and turn it 90 deg and it rests on
    the lugs (park): the pin stays out. Screws to the hanger's outer face with 2x M3 into
    heat-set inserts at radius PL_INS_R, outside the body. Built in local coords for the R
    side: flange on z = 0, axis +z (outward), local y = world -z. The L side uses the same
    part turned 180 deg about its axis. Printed flange down."""
    c = 0.6
    prof = [(PIN6/2, 0), (20.0 - c, 0), (20.0, c), (20.0, 4.0 - c), (20.0 - c, 4.0), (PLG_R, 4.0),
            (PLG_R, PLG_L - c), (PLG_R - c, PLG_L), (PIN6/2, PLG_L)]
    s = cq.Workplane("XZ").polyline(prof).close().revolve(360, (0, 0, 0), (0, 1, 0))
    for a in (0, 180):                                          # park lugs, chamfered tops to find the slots
        s = s.union(_arc_sector(LUG_R[0], LUG_R[1], a, LUG_ARC, PLG_L - 0.01, PLG_L + LUG_H, c=0.5))
    s = s.cut(zcyl(0, 0, PLG_CHR, -1, PLG_CH))                  # spring + collar chamber
    s = s.cut(zcyl(0, 0, PIN6/2, 0, PLG_L + LUG_H + 1))         # pin through the end wall
    s = s.cut(stepped_bridge(0, 0, PLG_CH, PIN6, 2*PLG_CHR + 0.2))  # chamber roof prints as a stepped bridge
    for dx, dz in PL_INS:                                       # local y = world -z on the R side
        s = s.cut(zcyl(dx, -dz, 3.4/2, -1, 5))
    return s


def pin_knob():
    """Plunger knob, clamped between two M6 nuts: the inner nut sits in a hex pocket in the
    underside, the outer one in a hex recess on top. Two slots in the underside take the
    housing lugs (engaged); two 0.6 mm detents at 90 deg hold the park position.
    Shallow concave waist for the fingers. Printed underside down."""
    import numpy as np
    Hk, R0, depth = KNOB_H, KNOB_R, 1.0
    zs = np.linspace(0.6, Hk - 1.0, 33)
    side = [(R0 - depth*math.sin(math.pi*(z - 0.6)/(Hk - 1.6)), z) for z in zs]
    prof = [(0, 0), (R0 - 0.6, 0)] + side + [(R0 - 1.0, Hk), (0, Hk)]
    s = cq.Workplane("XZ").polyline(prof).close().revolve(360, (0, 0, 0), (0, 1, 0))
    s = s.cut(zcyl(0, 0, PIN6/2, -1, Hk + 1))
    nut = lambda z0, h: cq.Workplane("XY").polygon(6, 10.3/math.cos(math.pi/6)).extrude(h).rotate((0, 0, 0), (0, 0, 1), 30).translate((0, 0, z0))
    s = s.cut(nut(-0.01, 5.4))                                  # inner nut, a flat faces each slot
    s = s.cut(stepped_bridge(0, 0, 5.4, PIN6, 10.3))
    s = s.cut(nut(Hk - 5.6, 5.61))                              # outer nut, flush with the top
    s = s.cut(cq.Workplane().add(cq.Solid.makeCone(5.95 + 0.8, 5.95, 0.8, cq.Vector(0, 0, Hk - 0.8 + 0.01), cq.Vector(0, 0, -1))).mirror("XY", (0, 0, Hk - 0.4)))
    for a in (0, 180):
        s = s.cut(_arc_sector(LUG_R[0] - 0.4, LUG_R[1] + 0.5, a, LUG_ARC + 6, -0.01, LUG_H + 0.4))
    for a in (90, 270):
        s = s.cut(_arc_sector(LUG_R[0] - 0.4, LUG_R[1] + 0.5, a, LUG_ARC + 6, -0.01, DETENT))
    return s


def plunger_pin(park=True):
    """The M6 rod (steel stand-in for the viewer and the checks), with its collar and the two
    knob nuts. Local coords as plunger_housing(); park lifts it by PARK_LIFT."""
    dz = PARK_LIFT if park else 0.0
    s = zcyl(0, 0, 3.0, PIN_TIP + 1.0, PIN_TIP + PIN_L)
    s = s.union(cq.Workplane().add(cq.Solid.makeCone(2.0, 3.0, 1.0, cq.Vector(0, 0, PIN_TIP), cq.Vector(0, 0, 1))))
    hexn = lambda z0: cq.Workplane("XY").polygon(6, 10.0/math.cos(math.pi/6)).extrude(5.2).rotate((0, 0, 0), (0, 0, 1), 30).translate((0, 0, z0))
    for z0 in (0.0, 5.2, PLG_L + KNOB_GAP, PLG_L + KNOB_GAP + KNOB_H - 5.2):
        s = s.union(hexn(z0 + 0.01))
    return s.translate((0, 0, dz))


def plunger_asm(side=+1, park=True):
    """[housing, knob, pin] placed on the hanger at K (world coords); park = pulled and turned."""
    dz = PARK_LIFT if park else 0.0
    h = plunger_housing().val()
    k = pin_knob().val().translate(cq.Vector(0, 0, PLG_L + KNOB_GAP + dz))
    if park:
        k = k.rotate(cq.Vector(0, 0, 0), cq.Vector(0, 0, 1), 90)
    p = plunger_pin(park).val()
    if park:                                                    # the pin turns with the knob
        p = p.rotate(cq.Vector(0, 0, 0), cq.Vector(0, 0, 1), 90)
    out = []
    for v in (h, k, p):
        if side < 0:
            v = v.rotate(cq.Vector(0, 0, 0), cq.Vector(0, 0, 1), 180)
        v = v.rotate(cq.Vector(0, 0, 0), cq.Vector(1, 0, 0), -90*side)     # local z -> world +y (R) / -y (L)
        out.append(cq.Workplane().add(v.translate(cq.Vector(K[0], side*(Y_KN0 + KN_T), K[1]))))
    return out


def spring_spool(face_y):
    """Printed spool on an M3 screw (into a heat-set insert): spring hook sits in the groove."""
    L_ = SPR_Y + 3 - face_y
    s = zcyl(0, 0, 4.5, 0, L_ - 5).union(zcyl(0, 0, 3.0, L_ - 5.01, L_ - 2.5))
    s = s.union(cq.Workplane().add(cq.Solid.makeCone(3.0, 4.5, 1.5, cq.Vector(0, 0, L_ - 2.51), cq.Vector(0, 0, 1))))   # 45 deg upper flank: no sagging ledge
    s = s.union(zcyl(0, 0, 4.5, L_ - 1.02, L_))
    return s.cut(zcyl(0, 0, 1.7, -1, L_ + 1))


def tpu_bushing():
    """TPU sleeve for the deployed plunger hole: press in from the outer face until it sits on the
    seat floor (flush with the face). Entry cone for the pin at the outer end, 0.6 mm lead-in at the
    inner end. Printed standing, inner end down."""
    L_ = BUSH_L
    s = zcyl(0, 0, BUSH_OD/2, 0, L_).cut(zcyl(0, 0, BUSH_ID/2, -1, L_ + 1))
    cone = cq.Workplane().add(cq.Solid.makeCone(BUSH_ID/2 + 1.5, BUSH_ID/2, 1.5, cq.Vector(0, 0, L_ + 0.01), cq.Vector(0, 0, -1)))
    lead = cq.Workplane().add(cq.Solid.makeCone(BUSH_OD/2 - 0.6, BUSH_OD/2 + 0.01, 0.6, cq.Vector(0, 0, -0.01), cq.Vector(0, 0, 1)))
    ring = zcyl(0, 0, BUSH_OD/2 + 1, -0.01, 0.6).cut(lead)
    return s.cut(cone).cut(ring)


UPSTOP = dict(x0=-61.0, x1=-49.0, y0=Y_IN + 1.5, y1=Y_OUT - 1.5, angle=-2.0)
# Deploy stop: a TPU block glued under the plank above each side plate's arm. The plate's top
# edge meets it when the frame swings UPSTOP['angle'] past the deployed position, so the
# deploy swing ends at a stop and the plunger pins drop into their holes.


def upstop_gap():
    """Height of the bumper: plank underside to the plate's top edge, rotated to the stop angle."""
    import shapely.geometry as _sg, shapely.affinity as _sa
    plate = _sg.Polygon(json.load(open(PROFILE_FILE))["exterior"])
    pr = _sa.rotate(plate, -UPSTOP['angle'], origin=P)              # world rotation about +Y = clockwise in X-Z
    top = max(_sg.LineString([(x, PLANK_BOTTOM - 40), (x, PLANK_BOTTOM)]).intersection(pr).bounds[3]
              for x in [UPSTOP['x0'] + i*0.5 for i in range(int((UPSTOP['x1'] - UPSTOP['x0'])/0.5) + 1)])
    return PLANK_BOTTOM - top


def upstop_bumper(side=+1):
    """In place under the plank (world frame). Chamfered 1 mm on the bottom edges."""
    u, t = UPSTOP, upstop_gap()
    s = box(u['x0'], u['x1'], u['y0'], u['y1'], PLANK_BOTTOM - t, PLANK_BOTTOM).edges("<Z").chamfer(1.0)
    return mirror_y(s) if side < 0 else s


COUPON_T = 10.0
COUPON_D = (-1, 0, 1)          # variant index: 1 dot = smaller, 2 dots = as in the CAD, 3 dots = larger


def coupon_rows():
    """(name, centre x list, y, diameters, depth or None = through, floor hole) for fit_coupon()."""
    v = lambda base, step: [base + i*step for i in COUPON_D]
    return [('608 pocket', [-30, 0, 30], 0.0, v(BRG_OD + BRG_FIT, 0.1), BRG_W, 16.0),
            ('M6 insert', [-38, -22, -6], -26.0, v(INS6_D, 0.15), INS6_L + 1.0, None),
            ('M3 insert', [12, 24, 36], -26.0, v(INS3_D, 0.1), INS3_DEPTH, None),
            ('bushing seat', [-38, -22, -6], -44.0, v(BUSH_OD + BUSH_FIT, 0.1), COUPON_T - 2.0, BUSH_FLOOR_D),
            ('pin hole', [12, 24, 36], -44.0, v(PIN_HOLE, 0.1), None, None),
            ('M8 axle', [-24, -8, 8], -61.0, v(BOLT8 - 0.2, 0.2), None, None)]


def fit_coupon():
    """Test print for the fits (O1): each hole three times, at -1/0/+1 step around the CAD value.
    Print it with the same settings as the parts, flat, top face up; the holes are vertical as in the
    side plates and hangers. Dots beside each hole: 1 smaller, 2 as in the CAD, 3 larger."""
    import shapely.geometry as _sg
    outline = _sg.box(-50, -70, 50, 15).buffer(-6).buffer(6, join_style=1)
    s = cq.Workplane("XY").polyline(list(outline.exterior.coords)[:-1]).close().extrude(COUPON_T)
    s = s.edges(">Z").chamfer(0.6)
    for name, xs, y, ds, depth, floor in coupon_rows():
        for i, (x, d) in enumerate(zip(xs, ds)):
            z0 = -1 if depth is None else COUPON_T - depth
            s = s.cut(zcyl(x, y, d/2, z0, COUPON_T + 1))
            if floor:
                s = s.cut(zcyl(x, y, floor/2, -1, COUPON_T))
            r = d/2 + 2.2
            for k in range(i + 1):          # 1..3 dots on the top face, left of the hole
                a = math.radians(150 + 30*k)
                s = s.cut(zcyl(x + r*math.cos(a), y + r*math.sin(a), 0.6, COUPON_T - 0.5, COUPON_T + 1))
    return s


# ---------------- proxies (not printed) ----------------
def table_section():
    """Tabletop in X-Z: sloped front face from (EDGE_TOP_X, 0) to (EDGE_BOT_X, UNDER), top corner rounded EDGE_R."""
    import shapely.geometry as _sg
    t = _sg.Polygon([(-420, 0), (EDGE_TOP_X, 0), (EDGE_BOT_X, UNDER), (-420, UNDER)])
    r, L = EDGE_R, math.hypot(EDGE_BOT_X - EDGE_TOP_X, UNDER)
    u = ((EDGE_BOT_X - EDGE_TOP_X) / L, UNDER / L)                  # down the face
    n = (u[1], -u[0])                                               # face normal into the wood
    s_ = (-r - r*n[1]) / u[1]                                       # fillet centre: z = -r, r from the face
    c = (EDGE_TOP_X + s_*u[0] + r*n[0], -r)
    corner = _sg.Polygon([(c[0], 0), (EDGE_TOP_X, 0), (c[0] - r*n[0], c[1] - r*n[1]), c])
    return t.difference(corner.difference(_sg.Point(c).buffer(r, 64)))


def table_proxy():
    t = prism([tuple(p) for p in table_section().exterior.coords[:-1]], -220, 220)
    p = box(PLANK_BACK, PLANK_FRONT, -220, 220, PLANK_BOTTOM, UNDER)
    return t, p

def stick_proxy():
    """FarmStick envelope from the measured base: base plate on its feet (STICK_BASE), housing
    190 x 185 up to 75 mm, grip to 230 mm. The grip is upright; the N tilt zone is checked in check.py."""
    xc = STICK_XC
    z0 = PLAT_TOP + FOOT_SQUEEZE
    w, d = STICK_BASE
    b = box(xc - d/2, xc + d/2, -w/2, w/2, z0, z0 + 12).edges("|Z").fillet(25)
    b = b.union(box(xc - 92.5, xc + 92.5, -95, 95, z0 + 12, z0 + 75).edges("|Z").fillet(30))
    for (fx, fy) in STICK_FEET:
        b = b.union(zcyl(fx, fy, FOOT_D/2, PLAT_TOP - FOOT_POCKET[1], z0 + 1))
    g = zcyl(xc, 0, 20, z0 + 75, PLAT_TOP + 180)
    h = box(xc - 22, xc + 22, -28, 28, PLAT_TOP + 170, PLAT_TOP + 230)
    return b.union(g).union(h)


def n_tilt_zone():
    """Space the grip and the hand need at full N tilt (toward the table), side view: STICK_N_REACH
    past the N foot's outer edge from the grip top (PLAT_TOP + 228) down to the fingers (48 mm
    lower), then a straight line to the housing's N edge on its top (the grip turns about a
    point in the housing, so it moves less further down). As wide as a hand (|y| < 45)."""
    xr = STICK_XC - 80 - FOOT_D/2 - STICK_N_REACH
    xn, zh, zg = STICK_XC - 92.5, PLAT_TOP + 75, PLAT_TOP + 228
    return prism([(xr, zg), (xn, zg), (xn, zh), (xr, zg - 48)], -45, 45)


import functools


@functools.lru_cache(maxsize=None)
def _cached(name):
    return {"side_plate": lambda: side_plate(+1), "cap_leg": lambda: cap_leg(+1), "hanger": lambda: hanger(+1)}[name]()


def build_all():
    parts = {
        "hanger_L": mirror_y(_cached("hanger")), "hanger_R": _cached("hanger"), "desk_bridge": desk_bridge(),
        "side_plate_L": mirror_y(_cached("side_plate")), "side_plate_R": _cached("side_plate"),
        "pivot_tube": tube().translate((P[0], 0, P[1])),
        "hinge_tube": tube().translate((H[0], 0, H[1])),
        "cap_leg_L": mirror_y(_cached("cap_leg")), "cap_leg_R": _cached("cap_leg"),
        "cap_bridge": cap_bridge(),
        "xbrace": xbrace(),
        "platform": platform(),
        "cable_clip": cable_clip().translate((P[0], 0, P[1])),
        "upstop_L": upstop_bumper(-1), "upstop_R": upstop_bumper(+1),
    }
    return parts


if __name__ == "__main__":
    import sys
    parts = build_all()
    for k, v in parts.items():
        bb = v.val().BoundingBox()
        print(f"{k:14s} x {bb.xmin:7.1f}..{bb.xmax:7.1f}  y {bb.ymin:6.1f}..{bb.ymax:6.1f}  z {bb.zmin:7.1f}..{bb.zmax:7.1f}  vol {v.val().Volume()/1000:7.1f} cm3")
    print("K", K, "Q", Q)
