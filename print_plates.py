"""Arrange print-oriented STLs on Bambu Lab A1 plates (256 x 256), check printability, render."""
import trimesh, numpy as np, json, glob, os, sys, zipfile, collections
import xml.etree.ElementTree as ET
sys.path.insert(0, '.'); import foldmount as fm
import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
os.makedirs('out/plates', exist_ok=True)
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
BED=256.0; GAP=6.0; RHO=1.24
S={os.path.basename(f)[:-4]:trimesh.load(f) for f in glob.glob('out/stl/*.stl')}
PLATES=[
 ('Plate 1 - left side plate + small parts','PLA',['side_plate_L','spool_plate','spool_cap']),
 ('Plate 2 - right side plate + small parts','PLA',['side_plate_R','inner_spacer','inner_spacer','inner_spacer','inner_spacer','spool_plate','spool_cap','pin_knob','pin_knob','cable_clip']),
 ('Plate 3 - platform (252 mm long: no brim, 2 mm from the bed edge)','PLA',['platform'],2.0),
 ('Plate 4 - hangers + desk bridge','PLA',['hanger_L','hanger_R','desk_bridge']),
 ('Plate 5 - cap + x-brace + plunger housings','PLA',['cap_leg_L','cap_leg_R','cap_bridge','xbrace','plunger_housing','plunger_housing']),
 ('Plate 6 - TPU (Flex Medium 98A)','TPU',['tpu_bushing','tpu_bushing','upstop','upstop','lug_pad','lug_pad']),
 ('Plate 7 - pivot tubes (use a 5 mm brim)','PLA',['tube','tube']),   # tall, thin: own plate, brim against tipping
 ('Plate 8 - fit coupon (print this first)','PLA',['fit_coupon']),
 ('Plate 9 - TPU pads, right and left mount (print once)','TPU',['tpu_pad_R','tpu_pad_L']),
]
def build_items(fn):
    """Object names of the build items in a 3MF (what the slicer puts on the plate)."""
    ns={'m':'http://schemas.microsoft.com/3dmanufacturing/core/2015/02'}
    with zipfile.ZipFile(fn) as z: root=ET.fromstring(z.read('3D/3dmodel.model'))
    names={o.get('id'):o.get('name') for o in root.iter('{%s}object'%ns['m'])}
    return [names.get(i.get('objectid')) for i in root.find('m:build',ns).findall('m:item',ns)]
errors=[]
# every printed part is on a plate, as often as export.py asks for per mount
qty=json.load(open('out/stl/parts.json')) if os.path.exists('out/stl/parts.json') else {n:None for n in S}
onplates=collections.Counter(n for p in PLATES for n in p[2])
for n in sorted(set(qty)|set(onplates)):
    if n not in S: errors.append(f'{n}: on a plate but no out/stl/{n}.stl')
    elif qty.get(n) is not None and onplates[n]!=qty[n]: errors.append(f'{n}: {onplates[n]} on the plates, export.py asks for {qty[n]} per mount')
    elif n not in onplates: errors.append(f'{n}: exported but on no plate')
if errors: raise SystemExit('PLATE LIST ERROR\n  '+'\n  '.join(errors))
def footprint(m):
    from shapely.geometry import MultiPoint
    pts=m.vertices[:,:2]; return pts
def pack(names,edge=GAP):
    """greedy skyline-ish packing of bounding boxes, try both rotations; big first. edge: free border on the bed"""
    items=[]
    for n in names:
        m=S[n].copy(); e=m.extents
        if e[0]>e[1]: m.apply_transform(trimesh.transformations.rotation_matrix(np.pi/2,[0,0,1]))
        b=m.bounds; m.apply_translation([-b[0][0],-b[0][1],-b[0][2]]); items.append((n,m))
    items.sort(key=lambda t:-t[1].extents[0]*t[1].extents[1])
    placed=[]
    rects=[]
    def fits(x,y,w,h): 
        if x+w>BED-edge+1e-6 or y+h>BED-edge+1e-6: return False
        for (a,b,c,d) in rects:
            if x<a+c+GAP and a<x+w+GAP and y<b+d+GAP and b<y+h+GAP: return False
        return True
    for n,m in items:
        best=None
        for rot in (0,1):
            mm=m.copy()
            if rot: mm.apply_transform(trimesh.transformations.rotation_matrix(np.pi/2,[0,0,1])); b=mm.bounds; mm.apply_translation([-b[0][0],-b[0][1],0])
            w,h=mm.extents[0],mm.extents[1]
            cands=[(edge,edge)]+[(a+c+GAP,b) for a,b,c,d in rects]+[(a,b+d+GAP) for a,b,c,d in rects]
            for (x,y) in sorted(cands,key=lambda p:(p[1],p[0])):
                if fits(x,y,w,h):
                    sc=(y+h,x+w)
                    if best is None or sc<best[0]: best=(sc,x,y,w,h,mm)
                    break
        if best is None: raise SystemExit(f'does not fit: {n}')
        _,x,y,w,h,mm=best; mm.apply_translation([x,y,0]); rects.append((x,y,w,h)); placed.append((n,mm))
    # centre the group on the bed
    allb=np.array([m.bounds for _,m in placed]); lo=allb[:,0,:2].min(0); hi=allb[:,1,:2].max(0); off=(BED-(hi-lo))/2-lo
    for _,m in placed: m.apply_translation([off[0],off[1],0])
    return placed
INFILL={'hanger_L':fm.HANGER_INFILL,'hanger_R':fm.HANGER_INFILL,'platform':fm.PLAT_INFILL}   # per-part infill where it is not 40 %
def analyse(m,infill=0.40):
    n=m.face_normals; c=m.triangles_center; a=m.area_faces
    bed=a[(n[:,2]<-0.99)&(c[:,2]<0.05)].sum()
    over=(n[:,2]<-np.cos(np.radians(40)))&(c[:,2]>0.3)     # steeper than 50 deg from vertical, not on the bed
    # bridges: short horizontal spans are fine; report area
    shell=min(m.volume, m.area*1.7)
    mass=RHO*(shell+infill*(m.volume-shell))/1000
    return dict(bed_mm2=float(bed),overhang_mm2=float(a[over].sum()),height=float(m.extents[2]),mass_g=float(mass),over_faces=over)
report=[]; COLS=['#1D9E75','#0F6E56','#5DCAA5','#D85A30','#085041','#7F77DD','#BA7517','#378ADD','#993C1D']
for pi,(title,mat,names,*edge) in enumerate(PLATES):
    placed=pack(names,*edge)
    fig=plt.figure(figsize=(12,5.6)); ax=fig.add_subplot(121); ax3=fig.add_subplot(122,projection='3d')
    ax.add_patch(plt.Rectangle((0,0),BED,BED,fill=True,color='#2a2d33')); ax.add_patch(plt.Rectangle((0,0),BED,BED,fill=False,color='#888',lw=1))
    # bed tiles as two triangles each: all polygons in the collection must have 3 vertices, because
    # matplotlib pads ragged polygon lists with uninitialised values (random NaN/overflow in autoscale)
    tiles=[t for i in range(16) for j in range(16) for t in (
        [(i*16,j*16,-0.6),((i+1)*16,j*16,-0.6),((i+1)*16,(j+1)*16,-0.6)], [(i*16,j*16,-0.6),((i+1)*16,(j+1)*16,-0.6),(i*16,(j+1)*16,-0.6)])]
    P3=[np.array(t) for t in tiles]; C3=[(0.23,0.24,0.27,1.0)]*len(tiles)   # bed + parts in ONE collection so per-face depth sorting works
    rows=[]; tot=0
    for i,(n,m) in enumerate(placed):
        r=analyse(m,INFILL.get(n,0.40)); tot+=r['mass_g']; rows.append((n,r))
        col='#2f3640' if mat=='TPU' else COLS[i%len(COLS)]
        col='#9aa3ad' if mat=='TPU' else col
        sec=m.section(plane_origin=[0,0,0.1],plane_normal=[0,0,1])
        tri=m.vertices[m.faces][:,:,:2]
        from matplotlib.collections import PolyCollection
        ax.add_collection(PolyCollection(tri,facecolor=col,edgecolor='none'))
        if r['over_faces'].any(): ax.add_collection(PolyCollection(tri[r['over_faces']],facecolor='#ff3b30',edgecolor='none'))
        cx,cy=m.bounds.mean(0)[:2]; ax.text(cx,cy,n,ha='center',va='center',fontsize=7,color='white')
        ls=np.clip((m.face_normals@np.array([.35,-.45,.82]))*.45+.65,.35,1)
        import matplotlib.colors as mc; base=np.array(mc.to_rgb(col)); fc=base[None,:]*ls[:,None]
        fc[r['over_faces']]=np.array(mc.to_rgb('#ff3b30'))*ls[r['over_faces'],None]
        P3+=list(m.vertices[m.faces]); C3+=[tuple(c)+(1.0,) for c in np.clip(fc,0,1)]
    ax3.add_collection3d(Poly3DCollection(P3,facecolors=C3,edgecolor='none'))
    ax.set_xlim(-5,BED+5); ax.set_ylim(-5,BED+5); ax.set_aspect('equal'); ax.set_title(f'{title}\nA1 bed 256 x 256 mm, top view (red = overhang > 50°)',fontsize=10)
    ax3.set_xlim(0,BED); ax3.set_ylim(0,BED); ax3.set_zlim(0,120); ax3.set_box_aspect((1,1,.47)); ax3.view_init(28,-60)
    ax3.set_axis_off()
    fn=f'out/plates/plate_{pi+1}.png'; plt.tight_layout(); plt.savefig(fn,dpi=80); plt.close()
    sc=trimesh.Scene(); seen=collections.Counter()
    for n,m in placed:                                            # one node per copy: equal names collapse into one build item
        seen[n]+=1; sc.add_geometry(m,geom_name=f'{n}_{seen[n]}',node_name=f'{n}_{seen[n]}')
    fn3=f'out/plates/plate_{pi+1}_{mat}.3mf'
    try:
        sc.export(fn3); got=sorted(x.rsplit('_',1)[0] for x in build_items(fn3))
        if got!=sorted(names): errors.append(f'{os.path.basename(fn3)}: build items {got} != plate list {sorted(names)}')
    except Exception as ex: errors.append(f'{os.path.basename(fn3)}: 3MF export failed: {ex}')
    hmax=max(r['height'] for _,r in rows)
    report.append(dict(plate=title,material=mat,mass_g=round(tot),hours=round(tot/(22 if mat=='PLA' else 9),1),max_height=round(hmax,1),
        parts=[dict(name=n,bed_mm2=round(r['bed_mm2']),overhang_mm2=round(r['overhang_mm2']),height=round(r['height'],1),mass_g=round(r['mass_g'],1)) for n,r in rows],img=os.path.basename(fn)))
json.dump(report,open('out/plates/plates.json','w'),indent=1)
for p in report:
    print(f"{p['plate']:45s} {p['material']}  ~{p['mass_g']} g  ~{p['hours']} h  max h {p['max_height']} mm")
    for q in p['parts']: print(f"     {q['name']:16s} bed {q['bed_mm2']:6d} mm2  overhang {q['overhang_mm2']:5d} mm2  h {q['height']:5.1f}  {q['mass_g']} g")
if errors: print('PLATE ERRORS\n  '+'\n  '.join(errors)); sys.exit(1)
print(f'3MF check: build items match plates.json on all {len(report)} plates')
