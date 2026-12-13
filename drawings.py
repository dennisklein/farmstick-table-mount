"""Technical drawing set (A4 landscape PDF + PNGs) generated from the CAD/assembly meshes.
Run after check.py (needs asm/*.stl). Output: out/drawings/"""
import sys, os, math, json, numpy as np, trimesh
sys.path.insert(0, '.')
import foldmount as fm
import matplotlib; matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.backends.backend_pdf import PdfPages
import shapely.geometry as sg
OUT = 'out/drawings'; os.makedirs(OUT, exist_ok=True)
A4 = (297, 210); INK = '#111'; BLUE = '#1240e0'; THIN = .35; MED = .7
def sheet(title, scale, sheet_no, n_sheets, note=''):
    fig = plt.figure(figsize=(A4[0]/25.4, A4[1]/25.4))
    fr = fig.add_axes([0, 0, 1, 1]); fr.set_xlim(0, A4[0]); fr.set_ylim(0, A4[1]); fr.axis('off')
    fr.add_patch(plt.Rectangle((8, 8), A4[0]-16, A4[1]-16, fill=False, lw=.8, color=INK))
    # title block
    x0 = A4[0]-8-120; fr.add_patch(plt.Rectangle((x0, 8), 120, 22, fill=False, lw=.8, color=INK))
    fr.plot([x0, x0+120], [19, 19], lw=.4, color=INK); fr.plot([x0+80, x0+80], [8, 30], lw=.4, color=INK)
    fr.text(x0+2, 24, title, fontsize=8.5, weight='bold', va='center')
    fr.text(x0+2, 13.5, 'Fold-away FarmStick mount  |  PLA NX2 unless noted  |  mm', fontsize=5.6, va='center')
    fr.text(x0+82, 24, f'Scale {scale}', fontsize=7, va='center')
    fr.text(x0+82, 13.5, f'Sheet {sheet_no}/{n_sheets}', fontsize=7, va='center')
    if note: fr.text(12, 12, note, fontsize=6.2, va='bottom', color='#333')
    return fig, fr
def view(fig, x, y, w, h, xlim, ylim):
    """axes placed in paper mm; data limits chosen so 1 data mm = (w / (xlim span)) paper mm"""
    ax = fig.add_axes([x/A4[0], y/A4[1], w/A4[0], h/A4[1]]); ax.set_xlim(*xlim); ax.set_ylim(*ylim); ax.set_aspect('equal'); ax.axis('off')
    return ax
def scaled_view(fig, cx, cy, scale, xlim, ylim):
    w = (xlim[1]-xlim[0])*scale; h = (ylim[1]-ylim[0])*scale
    return view(fig, cx-w/2, cy-h/2, w, h, xlim, ylim)
def section(stl, origin, normal, axes=(0, 2)):
    m = trimesh.load(stl); s = m.section(plane_origin=origin, plane_normal=normal)
    if s is None: return []
    return [np.c_[e[:, axes[0]], e[:, axes[1]]] for e in s.discrete]
def draw(ax, polys, lw=MED, color=INK, ls='-', fill=None, z=2):
    for p in polys:
        if fill: ax.fill(p[:, 0], p[:, 1], color=fill, lw=0, zorder=z-1)
        ax.plot(p[:, 0], p[:, 1], lw=lw, color=color, ls=ls, zorder=z)
def dim(ax, p1, p2, off, text=None, fs=6.2, horiz=None):
    """linear dimension between p1,p2 with offset off (perpendicular, data mm)"""
    p1, p2 = np.array(p1, float), np.array(p2, float)
    if horiz is True: d = np.array([1., 0]);
    elif horiz is False: d = np.array([0., 1])
    else: d = (p2-p1)/np.linalg.norm(p2-p1)
    n = np.array([-d[1], d[0]])
    L = abs(np.dot(p2-p1, d)) if horiz is not None else np.linalg.norm(p2-p1)
    a = p1 + n*off; b = a + d*np.dot(p2-p1, d)
    for p, q in ((p1, a), (p1+d*np.dot(p2-p1, d) + (p2 - (p1+d*np.dot(p2-p1, d))), b)):
        ax.plot([p[0], q[0]+n[0]*np.sign(off)*1.5], [p[1], q[1]+n[1]*np.sign(off)*1.5], lw=THIN*.8, color=BLUE)
    ax.annotate('', xy=b, xytext=a, arrowprops=dict(arrowstyle='<|-|>', lw=THIN, color=BLUE, mutation_scale=5, shrinkA=0, shrinkB=0))
    m = (a+b)/2; ang = math.degrees(math.atan2(d[1], d[0]))
    if ang > 90 or ang < -90: ang += 180
    ax.text(m[0]+n[0]*np.sign(off)*1.2, m[1]+n[1]*np.sign(off)*1.2, text or f'{L:.1f}'.rstrip('0').rstrip('.'), fontsize=fs, color=BLUE,
            ha='center', va='center', rotation=ang, bbox=dict(fc='white', ec='none', pad=.3))
def label(ax, p, text, dx, dy, fs=6.2):
    ax.annotate(text, xy=p, xytext=(p[0]+dx, p[1]+dy), fontsize=fs, color=INK, ha='left' if dx >= 0 else 'right', va='center',
                arrowprops=dict(arrowstyle='-', lw=THIN, color='#555'), bbox=dict(fc='white', ec='none', pad=.2))
def holes_marks(ax, pts, r=1.6):
    for x, z in pts:
        ax.plot([x-r*2, x+r*2], [z, z], lw=.25, color='#777'); ax.plot([x, x], [z-r*2, z+r*2], lw=.25, color='#777')
def table(fr, x, y, rows, widths, fs=5.8, title=None):
    if title: fr.text(x, y+4.5, title, fontsize=6.8, weight='bold')
    yy = y
    for i, r in enumerate(rows):
        xx = x
        for c, w in zip(r, widths):
            fr.text(xx+1, yy, str(c), fontsize=fs, va='center', weight='bold' if i == 0 else 'normal'); xx += w
        fr.plot([x, x+sum(widths)], [yy-2.3, yy-2.3], lw=.25, color='#999'); yy -= 4.6
N = 6; sheets = []
P, H, K, Q, L = fm.P, fm.H, fm.K, fm.Q, fm.L
# ---------------- sheet 1: general arrangement ----------------
fig, fr = sheet('General arrangement, side view', '1:3.5', 1, N, 'Section at the left side plate. Dash-dot: folded position (140°). Datum: top front edge of the tabletop.')
ax = scaled_view(fig, 118, 112, 1/3.5, (-470, 275), (-450, 40))
draw(ax, [np.array([[-210, 0], [0, 0], [0, -40], [-210, -40], [-210, 0]])], fill='#f2e6d0')
draw(ax, [np.array([[fm.PLANK_BACK, -40], [fm.PLANK_FRONT, -40], [fm.PLANK_FRONT, fm.PLANK_BOTTOM], [fm.PLANK_BACK, fm.PLANK_BOTTOM], [fm.PLANK_BACK, -40]])], fill='#f2e6d0')
for n, y in [('desk_bridge', 0), ('hanger_R', 64), ('side_plate_R', 47), ('cap_leg_R', 63), ('cap_bridge', 0), ('platform', 40)]:
    draw(ax, section(f'asm/{n}.stl', [0, y, 0], [0, 1, 0]), lw=.5, fill='#e4ecff' if 'plate' in n else '#eef7f2')
st = section('asm/stick.stl', [0, 0, 0], [0, 1, 0]); draw(ax, st, lw=.4, ls='--', color='#7F77DD')
def rotP(polys, a):
    c, s = math.cos(math.radians(a)), math.sin(math.radians(a))
    return [np.c_[P[0]+(p[:, 0]-P[0])*c+(p[:, 1]-P[1])*s, P[1]-(p[:, 0]-P[0])*s+(p[:, 1]-P[1])*c] for p in polys]
for n, y in [('side_plate_R', 47), ('platform', 40)]:
    draw(ax, rotP(section(f'asm/{n}.stl', [0, y, 0], [0, 1, 0]), fm.FOLD), lw=.35, ls='-.', color='#888')
draw(ax, rotP(st, fm.FOLD), lw=.35, ls='-.', color='#aaa')
for c, t, dx, dy in [(P, 'P  main pivot (2× 608ZZ)', -95, -30), (H, 'H  cap hinge (2× 608ZZ)', 60, 35), (K, 'K  plunger, in use (TPU bushing)', -60, -95)]:
    ax.plot(*c, 'o', ms=2.5, color=BLUE); label(ax, c, t, dx, dy)
dim(ax, (0, 0), (0, -40), 18, '40', horiz=False); dim(ax, (fm.PLANK_FRONT, -40), (0, -40), -0, None)
dim(ax, (fm.PLANK_FRONT, fm.PLANK_BOTTOM), (0, fm.PLANK_BOTTOM), -12, '48', horiz=True)
dim(ax, (fm.PLANK_BACK, fm.PLANK_BOTTOM), (fm.PLANK_FRONT, fm.PLANK_BOTTOM), -12, '26', horiz=True)
dim(ax, (fm.PLANK_BACK, -40), (fm.PLANK_BACK, fm.PLANK_BOTTOM), -10, '70', horiz=False)
dim(ax, (P[0], 0), (0, 0), 25, f'{-P[0]:.0f}', horiz=True)
dim(ax, (-250, 0), (-250, P[1]), 0, f'{-P[1]:.0f}', horiz=False)
dim(ax, (0, 0), (H[0], 0), 12, f'{H[0]:.0f}', horiz=True)
dim(ax, (260, 0), (260, fm.PLAT_TOP), 0, f'{-fm.PLAT_TOP:.0f}', horiz=False)
dim(ax, (fm.STICK_X0, fm.PLAT_TOP), (fm.STICK_X0+fm.STICK_BASE[1], fm.PLAT_TOP), -55, f'{fm.STICK_BASE[1]:.0f} (FarmStick base)', horiz=True)
dim(ax, (0, fm.PLAT_TOP), (fm.STICK_XC, fm.PLAT_TOP), -70, f'{fm.STICK_XC:.0f} stick centre', horiz=True)
ax.plot([P[0], K[0]], [P[1], K[1]], lw=.3, color=BLUE); ax.text((P[0]+K[0])/2-4, (P[1]+K[1])/2-2, 'R55', fontsize=6, color=BLUE, ha='right')
ax.text(P[0]-60, P[1]-150, f'fold {fm.FOLD:.0f}°', fontsize=6.5, color='#555')
table(fr, 14, 196, [['Key positions (from datum)', 'X', 'Z'], ['P pivot', f'{P[0]:.0f}', f'{P[1]:.0f}'], ['H cap hinge', f'{H[0]:.0f}', f'{H[1]:.0f}'],
                    ['K plunger (in use)', f'{K[0]:.1f}', f'{K[1]:.1f}'], ['Q plunger (folded, on plate)', f'{Q[0]:.0f}', f'{Q[1]:.0f}'], ['Platform top', '', f'{fm.PLAT_TOP:.0f}']], [42, 12, 12])
sheets.append(('general_arrangement', fig))
# ---------------- sheet 2: drilling template ----------------
fig, fr = sheet('Desk bridge, drilling template', '1:1  (print at 100 %)', 2, N,
                'View from below. Hold the edge marked PLANK against the back of the plank, centre line on the stick centre. Check the 100 mm bar before drilling.')
ax = view(fig, 30, 36, 116, 168, (-178, -62), (-84, 84))
ax.set_xlim(-178, -178+116); ax.set_ylim(-84, 84)
(bx0, bx1), yc, yo = fm.BRIDGE_X, fm.CHEEK_Y1, fm.CHEEK_Y0
bb = [(bx0, -yc), (bx1, -yc), (bx1, yc), (bx0, yc), (bx0, -yc)]
draw(ax, [np.array(bb)], lw=.8)
for y in (-yo, yo): ax.plot([bx0, bx1], [y, y], lw=.4, ls='--', color='#666')
xf, aw = bx1-fm.ANCHOR_T, fm.ANCHOR_W                               # anchor flange (hangs down against the plank)
draw(ax, [np.array([(bx1, -aw), (xf, -aw), (xf, aw), (bx1, aw)])], lw=.5)
ax.text(xf-1.5, 0, 'anchor flange', rotation=90, fontsize=5.5, va='center', ha='right', color='#444')
ax.plot([bx0, bx1], [0, 0], lw=.4, ls='-.', color=BLUE); ax.text(-176, 0, 'CL', fontsize=6, color=BLUE, va='center', ha='right')
ax.text(-72, 0, 'PLANK', rotation=90, fontsize=7, va='center', weight='bold')
for i, (y, _) in enumerate(fm.ANCHOR_BOLTS):                     # anchor holes: on the plank's back face (see the view on the right)
    ax.plot([bx1-4, bx1+3], [y, y], lw=.6, color=BLUE); ax.text(bx1+1.2, y+3.5, f'A{i+1}', fontsize=6, color=BLUE, weight='bold', ha='left')
for x, y in fm.BRIDGE_SCREWS:
    ax.add_patch(plt.Circle((x, y), 3.25, fill=False, lw=.6)); ax.add_patch(plt.Circle((x, y), 6.3, fill=False, lw=.3, ls=':'))
    ax.plot([x-5, x+5], [y, y], lw=.3, color=INK); ax.plot([x, x], [y-5, y+5], lw=.3, color=INK)
fr.text(160, 196, 'Hole positions', fontsize=7, weight='bold')
az = fm.UNDER - fm.ANCHOR_BOLTS[0][1]
rows = [['Hole', 'From plank face', 'From CL', 'Drill']] + [[f'S{i+1}', f'{bx1-x:.1f}', f'{y:+.1f}', 'per wood insert (Ø8-9)'] for i, (x, y) in enumerate(fm.BRIDGE_SCREWS)] + \
       [[f'A{i+1}', f'{az:.0f} down*', f'{y:+.1f}', 'per M6x15 insert (Ø8-9), 16 deep'] for i, (y, _) in enumerate(fm.ANCHOR_BOLTS)]
table(fr, 160, 188, rows, [12, 26, 16, 48])
fr.text(160, 145, f'S1-S6: up into the tabletop.  *A1, A2: horizontal, into the back face of the plank,\n'
                  f'{az:.0f} mm below the underside of the tabletop.  Bridge outline {bx1-bx0:.1f} × {2*yc:.1f} mm.\n'
                  'Dashed: inner faces of the cheeks (hangers sit between).', fontsize=6, va='top', linespacing=1.5)
# view on the plank's back face, 1:1 (from behind, under the tabletop)
ax2 = view(fig, 165, 82, 100, 44, (-50, 50), (-40, 4))
ax2.fill([-50, 50, 50, -50], [-40, -40, 0, 0], color='#f2e6d0', lw=0); ax2.plot([-50, 50], [0, 0], lw=.8, color=INK)
ax2.text(-49, 1.5, 'underside of the tabletop', fontsize=5.5, va='bottom')
draw(ax2, [np.array([(-aw, 0), (-aw, fm.ANCHOR_ZB-fm.UNDER), (aw, fm.ANCHOR_ZB-fm.UNDER), (aw, 0)])], lw=.35, ls=':', color='#666')
ax2.plot([0, 0], [-40, 2], lw=.4, ls='-.', color=BLUE); ax2.text(1, -39, 'CL', fontsize=5.5, color=BLUE)
for i, (y, z) in enumerate(fm.ANCHOR_BOLTS):
    ax2.add_patch(plt.Circle((y, z-fm.UNDER), 4.25, fill=False, lw=.6)); ax2.plot([y-6, y+6], [z-fm.UNDER]*2, lw=.3, color=INK); ax2.plot([y, y], [z-fm.UNDER-6, z-fm.UNDER+6], lw=.3, color=INK)
    ax2.text(y+5, z-fm.UNDER+5, f'A{i+1}', fontsize=6, color=BLUE, weight='bold')
y1, z1 = fm.ANCHOR_BOLTS[1][0], fm.ANCHOR_BOLTS[1][1]-fm.UNDER
dim(ax2, (y1, 0), (y1, z1), -9, f'{-z1:.0f}', horiz=False); dim(ax2, (-y1, z1), (y1, z1), -9, f'{2*y1:.0f}', horiz=True)
fr.text(165, 128, "Back face of the plank, seen from behind (1:1). Dotted: anchor flange.", fontsize=6)
fr.plot([160, 260], [52, 52], lw=1.2, color=INK); [fr.plot([160+10*i, 160+10*i], [52, 54 if i % 5 else 56], lw=.5, color=INK) for i in range(11)]
fr.text(210, 46, '100 mm check bar', ha='center', fontsize=6.5)
sheets.append(('bridge_template', fig))
# ---------------- sheet 3: side plate ----------------
fig, fr = sheet('Side plate R (L mirrored), 12 mm', '1:1', 3, N, 'Coordinates relative to the pivot P. Bearing pockets on the outer face. Stepped 1 mm chamfers on both faces.')
ax = view(fig, 14, 26, 186, 172, (P[0]-50, P[0]+136), (P[1]-151, P[1]+21))
draw(ax, section('asm/side_plate_R.stl', [0, 47, 0], [0, 1, 0]), lw=.6)
draw(ax, section('asm/side_plate_R.stl', [0, 54, 0], [0, 1, 0]), lw=.3, ls='--', color='#777')
feat = [('A', P, 'Ø22.15 × 7 (608) / Ø16 thru'), ('B', H, 'Ø22.15 × 7 (608) / Ø16 thru'), ('C', K, f'Ø{fm.BUSH_OD+.1:.1f} thru, TPU bushing'), ('D', Q, f'Ø{fm.PIN_HOLE} thru, drill 6.0, 1.5×45° entry'),
        ('E', L, 'Ø6.5 thru (optional hard lock)'), ('F', fm.XB_HOLES[0], f'Ø6.5 + Ø{fm.XB_CB[0]:g} × {fm.XB_CB[1]:g} cbore (outer), x-brace'), ('G', fm.XB_HOLES[1], f'Ø6.5 + Ø{fm.XB_CB[0]:g} × {fm.XB_CB[1]:g} cbore (outer), x-brace'), ('J', fm.PL_HOLES[0], 'Ø6.5 platform'),
        ('M', fm.PL_HOLES[1], 'Ø6.5 platform'), ('N', fm.PL_HOLES[2], 'Ø6.5 platform'), ('S', fm.SPR_S, f'Ø{fm.INS3_D} × {fm.INS3_DEPTH:.1f} M3 insert (outer face)')]
for t, c, _ in feat:
    ax.text(c[0]+4, c[1]+4, t, fontsize=7, color=BLUE, weight='bold'); holes_marks(ax, [c])
table(fr, 204, 196, [['', 'X', 'Z', 'Feature']] + [[t, f'{c[0]-P[0]:.1f}', f'{c[1]-P[1]:.1f}', d] for t, c, d in feat], [5, 11, 11, 52], fs=5.3)
sheets.append(('side_plate', fig))
# ---------------- sheet 4: hanger + cap leg ----------------
fig, fr = sheet('Hanger R and cap leg R (L mirrored)', '1:1.25', 4, N, 'Hanger 12 mm, M6 heat-set inserts on the inner face. Cap leg 10 mm; the stop lug (dashed) reaches 8 mm inward.')
ax = scaled_view(fig, 70, 112, .8, (-176, -68), (-192, -50))
draw(ax, section('asm/hanger_R.stl', [0, 64, 0], [0, 1, 0]), lw=.6)
hf = [('A', P, f'Ø{fm.AXLE_HOLE} pivot axle (M8), drill 8.0'), ('B', K, f'Ø{fm.PIN_GUIDE} plunger pin guide, drill 6.0'), ('C', (K[0]+fm.PL_INS[0][0], K[1]+fm.PL_INS[0][1]), 'M3 insert, outer face'),
      ('D', (K[0]+fm.PL_INS[1][0], K[1]+fm.PL_INS[1][1]), 'M3 insert, outer face'), ('E', fm.BRIDGE_BOLTS[0], f'Ø6.5 + Ø{fm.INS6_D} × {fm.INS6_L:.1f} M6 insert (inner)'), ('F', fm.BRIDGE_BOLTS[1], f'Ø6.5 + Ø{fm.INS6_D} × {fm.INS6_L:.1f} M6 insert (inner)')]
for t, c, _ in hf: ax.text(c[0]+3, c[1]+3, t, fontsize=6.5, color=BLUE, weight='bold'); holes_marks(ax, [c])
dim(ax, (-170, -56), (fm.PLANK_BACK-.3, -56), 8, None, horiz=True); dim(ax, (-170, -56), (-170, -187.3), 8, None, horiz=False)
table(fr, 14, 50, [['Hanger', 'X', 'Z', '']] + [[t, f'{c[0]:.1f}', f'{c[1]:.1f}', d] for t, c, d in hf], [10, 12, 12, 40], fs=5.3)
ax2 = scaled_view(fig, 205, 112, .8, (-50, 34), (-182, 18))
draw(ax2, section('asm/cap_leg_R.stl', [0, 63, 0], [0, 1, 0]), lw=.6); draw(ax2, section('asm/cap_leg_R.stl', [0, 54, 0], [0, 1, 0]), lw=.3, ls='--', color='#777')
cf = [('A', H, f'Ø{fm.AXLE_HOLE} hinge axle (M8), drill 8.0'), ('B', L, 'Ø6.5 (optional hard lock)'), ('C', fm.SPR_C, 'M3 insert, outer face (spring)'), ('D', (fm.BR_X[0], 6), 'Ø3.4 + Ø6.2 cbore, bridge screw'), ('E', (fm.BR_X[1], 6), 'Ø3.4 + Ø6.2 cbore, bridge screw')]
for t, c, _ in cf: ax2.text(c[0]+3, c[1]+3, t, fontsize=6.5, color=BLUE, weight='bold'); holes_marks(ax2, [c])
dim(ax2, (-45, 12), (27, 12), 8, None, horiz=True); dim(ax2, (27, 12), (27, -176), -8, None, horiz=False)
table(fr, 150, 76, [['Cap leg (from datum)', 'X', 'Z', '']] + [[t, f'{c[0]:.1f}', f'{c[1]:.1f}', d] for t, c, d in cf], [24, 12, 12, 44], fs=5.3)
sheets.append(('hanger_capleg', fig))
# ---------------- sheet 5: platform ----------------
fig, fr = sheet('Platform, top view', '1:1.25', 5, N, f'Top face down, {fm.PLAT_D:g} deep, 100 % infill. Feet Ø{fm.FOOT_POCKET[0]:g} × {fm.FOOT_POCKET[1]:g}. Bolts Ø6.5, Ø{fm.STICK_CB[0]:g} cbore below. Ribs dashed.')
ax = scaled_view(fig, 120, 112, .8, (-14, 246), (-100, 100))
pl = 'asm/platform.stl'
draw(ax, section(pl, [0, 0, fm.PLAT_TOP-0.5], [0, 0, 1], axes=(0, 1)), lw=.6)
draw(ax, section(pl, [0, 0, fm.PLAT_TOP-fm.PLAT_D-5], [0, 0, 1], axes=(0, 1)), lw=.3, ls='--', color='#777')
xc = fm.STICK_XC; x0, x1 = fm.PLAT_X
dim(ax, (x0, 96), (x1, 96), 4, f'{x1-x0:.0f}', horiz=True)
dim(ax, (x0, -96), (xc, -96), -4, f'{xc-x0:.0f}', horiz=True)
(bnx, bny), (bsx, bsy) = fm.STICK_BOLTS
dim(ax, (bnx, bny), (bsx, bny), -14, f'{bsx-bnx:.1f}', horiz=True); dim(ax, (bsx, bny), (bsx, bsy), 14, f'{bsy-bny:.0f}', horiz=False)
for c in fm.STICK_FEET: ax.add_patch(plt.Circle(c, fm.FOOT_D/2, fill=False, lw=.4, ls=':', color='#7F77DD'))
ax.add_patch(plt.Circle((xc, 0), 80, fill=False, lw=.3, ls=':', color='#7F77DD')); ax.add_patch(plt.Circle((xc, 0), 85, fill=False, lw=.3, ls=':', color='#7F77DD'))
ax.text(xc - 78, 70, 'FarmStick feet: r 80 (N/E/S/W), r 85 (diagonals)', fontsize=5.5, color='#7F77DD')
ax.text(fm.STICK_X0 - 30, 4, 'N (cable,\nto the table)', fontsize=5.5, color='#7F77DD')
fr.text(222, 60, f'Bolted to both side plates with\n3× M6×20 + washer per side through the {fm.RIB_T:g} mm ribs\n(teardrop holes, M6 heat-set inserts Ø8.1 × 6.8\npressed in from the rib outer face, the plate side).\n'
                 f'Stick: 2× M6×{fm.STICK_SCREW:g} DIN 912 + washer from below\ninto the base\'s threaded inserts.', fontsize=6)
sheets.append(('platform', fig))
# ---------------- sheet 6: sections ----------------
fig, fr = sheet('Sections: pivot stack, plunger, TPU pad lip', '1:1 / 4:1', 6, N, 'Schematic sections from the CAD parameters.')
ax = view(fig, 14, 60, 130, 120, (-86, 86), (-60, 60))
def rect(ax, x0, x1, y0, y1, fc, lw=.5, hatch=None):
    ax.add_patch(plt.Rectangle((x0, y0), x1-x0, y1-y0, fc=fc, ec=INK, lw=lw, hatch=hatch))
Y = fm
for sgn in (1, -1):
    rect(ax, sgn*Y.Y_KN0, sgn*(Y.Y_KN0+Y.KN_T), -30, 30, '#cfe9df')
    rect(ax, sgn*Y.Y_IN, sgn*Y.Y_OUT, -21, 21, '#d6e2ff')
    rect(ax, sgn*Y.Y_POCKET, sgn*Y.Y_OUT, -11, 11, '#bbb', hatch='////')
    rect(ax, sgn*Y.Y_OUT, sgn*Y.Y_KN0, -5.75, 5.75, '#f3d9a6')
    rect(ax, sgn*(Y.Y_IN-1), sgn*(Y.Y_POCKET-(Y.Y_IN-Y.Y_JOINT)), -5.75, 5.75, '#f3d9a6')
rect(ax, -(Y.Y_IN-1), Y.Y_IN-1, -13, 13, '#e8e8e8')
ax.add_patch(plt.Rectangle((-82, -4), 164, 8, fc='#9aa1ad', ec=INK, lw=.4))
for t, x, y in [('hanger', 64, 33), ('side plate', 51, 24), ('608ZZ', 53.5, -15), ('steel shim', 57.5, -40), ('inner spacer', 47, -48), ('tube', 0, 16), ('M8 axle', -70, 7)]:
    ax.text(x, y, t, fontsize=5.8, ha='center')
ax.text(0, -58, 'Pivot / cap hinge stack (section along the axle)', fontsize=6.5, ha='center', weight='bold')
for a, b, tx in [((-Y.Y_KN0-Y.KN_T, 40), (Y.Y_KN0+Y.KN_T, 40), '140')]: dim(ax, a, b, 4, tx, horiz=True)
# plunger section
ax = view(fig, 150, 60, 80, 120, (40, 140), (-52, 52))
rect(ax, Y.Y_IN, Y.Y_OUT, -18, 18, '#d6e2ff'); rect(ax, Y.Y_KN0, Y.Y_KN0+Y.KN_T, -18, 18, '#cfe9df')
rect(ax, Y.Y_IN, Y.Y_OUT, -Y.BUSH_OD/2, Y.BUSH_OD/2, '#3a3f4a')
k1 = Y.Y_KN0+Y.KN_T; L_, C_, R_, r_ = Y.PLG_L, Y.PLG_CH, Y.PLG_R, Y.PLG_CHR
rect(ax, k1, k1+4, -20, 20, '#5a6070'); rect(ax, k1, k1+L_, -R_, -r_, '#5a6070'); rect(ax, k1, k1+L_, r_, R_, '#5a6070'); rect(ax, k1+C_, k1+L_, -r_, r_, '#5a6070')
rect(ax, k1+L_, k1+L_+Y.LUG_H, Y.LUG_R[0], Y.LUG_R[1], '#5a6070'); rect(ax, k1+L_, k1+L_+Y.LUG_H, -Y.LUG_R[1], -Y.LUG_R[0], '#5a6070')
kb = k1+L_+Y.KNOB_GAP
rect(ax, Y.Y_KN0+Y.KN_T+Y.PIN_TIP, k1+Y.PIN_TIP+Y.PIN_L, -3, 3, '#c8ccd3')
rect(ax, kb, kb+Y.KNOB_H, -Y.KNOB_R, -Y.LUG_R[1]-.5, '#7F77DD'); rect(ax, kb, kb+Y.KNOB_H, Y.LUG_R[1]+.5, Y.KNOB_R, '#7F77DD')
rect(ax, kb+Y.LUG_H+.4, kb+Y.KNOB_H, -Y.LUG_R[1]-.5, Y.LUG_R[1]+.5, '#7F77DD')
for z0 in (k1+.1, k1+5.3, kb, kb+Y.KNOB_H-5.2): rect(ax, z0, z0+5.1, -5, 5, '#9aa1ad')
for i in range(7): ax.plot([k1+10.4+i*2.6, k1+11.6+i*2.6], [-5.6, 5.6], lw=.5, color='#444')
for t, x, y in [('side plate', 51, 22), ('TPU bushing', 51, -24), ('hanger', 64, 22), ('housing', 92, 24), ('2× M6 nut (collar)', 76, -26), ('spring', 92, 8.5),
                ('lug', k1+L_+4, 15), ('knob', kb+9, 18), ('2× M6 nut', kb+9, -20), (f'M6 rod {Y.PIN_L:.0f} (A2)', 62, -36)]:
    ax.text(x, y, t, fontsize=5.6, ha='center')
dim(ax, (Y.Y_KN0, -14), (Y.Y_KN0+Y.KN_T+Y.PIN_TIP, -14), -3, f'{-(Y.KN_T+Y.PIN_TIP):g}', fs=5.5, horiz=True)
ax.text(90, -50, f'Plunger (engaged). Park: pull {Y.PARK_LIFT:g} mm, turn 90°, knob rests on the lugs', fontsize=6.2, ha='center', weight='bold')
# pad lip detail 4:1
ax = view(fig, 236, 70, 50, 90, (fm.PAD['x1']-9, fm.PAD['x1']+3.5), (-1.2, 3.5*2.5+1.2))
p = fm.PAD; zl, zc = p['lip_t'], p['lip_t']+p['chamber']
ax.fill([p['x1']-9, p['x1']-p['lip'], p['x1']-p['lip'], p['x1'], p['x1'], p['x1']+3.5, p['x1']+3.5, p['x1']-9], [zc, zc, zl, zl, zc, zc, 9, 9], color='#f7d4c6', ec=INK, lw=.5)
ax.fill([p['x1']-p['lip'], p['x1']+3.5, p['x1']+3.5, p['x1']], [0, 0, zl, zl], color='#f7d4c6', ec=INK, lw=.5)
g = p['gap']; ax.fill([p['x1']-9, p['x1']-g, p['x1']-g, p['x1']-p['lip']-g, p['x1']-p['lip']-g, p['x1']-9], [zc-.05, zc-.05, zl+.05, zl+.05, -p['proud'], -p['proud']], color='#3a3f4a', lw=0)
ax.plot([p['x1']-9, p['x1']+3.5], [-p['proud'], -p['proud']], lw=.3, ls=':', color='#888')
dim(ax, (p['x1']+3.5, 0), (p['x1']+3.5, zl), 1.2, f"{zl}", fs=5.5, horiz=False); dim(ax, (p['x1']+3.5, zl), (p['x1']+3.5, zc), 1.2, f"{p['chamber']}", fs=5.5, horiz=False)
dim(ax, (p['x1']-p['lip'], -0.8), (p['x1'], -0.8), -0.4, f"{p['lip']}", fs=5.5, horiz=True)
ax.text(p['x1']-8.5, -p['proud']-.5, '0.5 proud', fontsize=5.5); ax.text(p['x1']-8.5, 8, 'cap bridge', fontsize=5.5); ax.text(p['x1']-8.5, 1.1, 'TPU pad', fontsize=5.5, color='white')
ax.text(p['x1']-3, 10.5, 'Pad lip, 4:1', fontsize=6.5, ha='center', weight='bold')
sheets.append(('sections', fig))
with PdfPages(f'{OUT}/FarmStick_mount_drawings.pdf') as pdf:
    for name, f in sheets:
        pdf.savefig(f); f.savefig(f'{OUT}/{name}.png', dpi=110); plt.close(f)
print('ok', [n for n, _ in sheets])
