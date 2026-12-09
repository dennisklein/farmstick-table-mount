import numpy as np, trimesh, sys, matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
sys.path.insert(0,'.'); import foldmount as fm
names=['plunger_L','plunger_R','hanger_L','hanger_R','pivot_tube','side_plate_L','side_plate_R','xbrace','platform','cap_leg_L','cap_leg_R','cap_bridge','hinge_tube','table','plank','stick']
M={k:trimesh.load(f'asm/{k}.stl') for k in names}
col={'plunger':'#444','hanger':'#1D9E75','side':'#0F6E56','pivot':'#888','hinge':'#888','xbrace':'#5DCAA5','platform':'#5DCAA5','cap':'#D85A30','table':'#BA7517','plank':'#BA7517','stick':'#7F77DD'}
frame=['side_plate_L','side_plate_R','xbrace','platform','stick']; cap=['cap_leg_L','cap_leg_R','cap_bridge','hinge_tube']
def R(a,pt): return trimesh.transformations.rotation_matrix(np.radians(a),[0,1,0],[pt[0],0,pt[1]])
def draw(ax,th,ph,elev,azim,title):
    for k in names:
        m=M[k].copy()
        if k in cap: m.apply_transform(R(ph,fm.H))
        if k in frame or k in cap: m.apply_transform(R(th,fm.P))
        if k in('table',):
            m=m.slice_plane([0,0,0],[1,0,0]); m=m.slice_plane([-300,0,0],[1,0,0])  # keep only front part
            m=trimesh.intersections.slice_mesh_plane(M[k],[1,0,0],[-250,0,0],cap=True)
        if k=='plank': m=trimesh.intersections.slice_mesh_plane(M[k],[0,1,0],[0,-160,0],cap=True)
        c=[v for kk,v in col.items() if k.startswith(kk)][0]
        pc=Poly3DCollection(m.vertices[m.faces],facecolor=c,edgecolor='none',alpha=0.35 if k in('table','plank','stick') else 1.0)
        ls=np.clip(np.abs(m.face_normals@np.array([0.3,-0.6,0.75]))*0.6+0.4,0,1)
        import matplotlib.colors as mc
        base=np.array(mc.to_rgb(c)); fc=np.clip(base[None,:]*ls[:,None],0,1)
        pc.set_facecolor(np.c_[fc, np.full(len(fc),0.35 if k in('table','plank','stick') else 1.0)])
        ax.add_collection3d(pc)
    ax.set_xlim(-450,250); ax.set_ylim(-350,350); ax.set_zlim(-420,80)
    ax.set_box_aspect((700,700,500)); ax.view_init(elev,azim); ax.set_axis_off(); ax.set_title(title)
fig=plt.figure(figsize=(16,12))
draw(fig.add_subplot(221,projection='3d'),0,0,25,-130,'deployed iso (rear)')
draw(fig.add_subplot(222,projection='3d'),0,0,0,-90,'deployed side')
draw(fig.add_subplot(223,projection="3d"),140,fm.CAP_OPEN,20,-60,'folded iso')
draw(fig.add_subplot(224,projection="3d"),140,fm.CAP_OPEN,0,-90,'folded side')
plt.tight_layout(); plt.savefig('render.png',dpi=70)
