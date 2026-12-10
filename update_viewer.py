"""Pack assembly meshes + plate/drawing images for the 3D page and patch its text (v4)."""
import trimesh, numpy as np, base64, json, sys, shutil, glob
sys.path.insert(0, '.'); import foldmount as fm
names = ['table', 'plank', 'desk_bridge', 'cable_clip', 'upstop_L', 'upstop_R', 'hanger_L', 'hanger_R', 'plunger_L', 'plunger_R', 'knob_L', 'knob_R', 'pivot_tube', 'side_plate_L', 'side_plate_R', 'xbrace',
         'platform', 'stick', 'cap_leg_L', 'cap_leg_R', 'cap_bridge', 'hinge_tube', 'tpu_pad']
out = {'P': fm.P, 'H': fm.H, 'K': fm.K, 'fold': fm.FOLD, 'capOpen': fm.CAP_OPEN, 'C': fm.SPR_C, 'S': fm.SPR_S, 'SY': fm.SPR_Y, 'BB': fm.BRIDGE_BOLTS,
       'INS': fm.PL_INS, 'BRX': fm.BR_X, 'PLH': fm.PL_HOLES, 'RIBIN': fm.Y_JOINT - fm.INS6_L, 'XBH': fm.XB_HOLES, 'XBY': fm.Y_JOINT, 'BUSH': fm.BUSH_OD, 'PIN': {'tip': fm.PIN_TIP, 'L': fm.PIN_L, 'park': fm.PARK_LIFT, 'ride': fm.PIN_ENG},
       'Y': {'in': fm.Y_IN, 'out': fm.Y_OUT, 'kn0': fm.Y_KN0, 'kn1': fm.Y_KN0+fm.KN_T, 'cap1': fm.Y_KN0+fm.CAPLEG_T, 'cheek': fm.CHEEK_Y1}, 'parts': {}}
Q = 20                                        # positions in 1/20 mm as int16 (range +-1638 mm)
out['Q'] = Q
for k in names:
    m = trimesh.load(f'asm/{k}.stl'); m.merge_vertices()
    assert np.abs(m.vertices).max()*Q < 32767, k
    idx = m.faces.astype(np.uint16 if len(m.vertices) < 65536 else np.uint32)
    out['parts'][k] = {'p': base64.b64encode(np.round(m.vertices*Q).astype(np.int16).tobytes()).decode(),
                       'i': base64.b64encode(idx.ravel().tobytes()).decode(), 'w': idx.itemsize}
json.dump(out, open('viewer/viewer_parts.json', 'w'))
# analysis data for the page, from the FE results (fea/final_fe.py, hand_calcs.py, brace_verify.py, budget.py)
sys.path.insert(0, 'fea'); import materials as mat
ver = json.load(open('fea/verify.json')); hc = json.load(open('fea/hand_calcs.json')); bv = json.load(open('fea/brace_verify.json')); bud = json.load(open('fea/budget.json'))
opt = ver[1]; capres = {o['case']: o for o in opt['res_cap']}; mis = 'LC6 misuse 300 N on front edge'
fine = opt['fine']; hot = max((fine[k][mis]['spots'][0] for k in ('pins', 'cap')), key=lambda q: q['vm'])
rnd = lambda v, unit: round(v, 2) if unit == '' else round(v) if unit == 'N' else round(v, 1)     # friction, forces, stresses
an = {'cmp': [[a['case'], round(a['grip_mm'], 2), round(b['grip_mm'], 2), round(a['vm_p998'], 1), round(b['vm_p998'], 1), round(b['vm_max'], 1), round(b['plunger_N']), round(b['pivot_N'])]
              for a, b in zip(ver[0]['res'], opt['res'])],
      # pins carry / cap carries, per load case (None: the hook cannot carry this case)
      'paths': [[o['case'], round(o['plunger_N']), round(o['pivot_N']), round(c['cap_N']) if c['cap_N'] > 0.5 else None, round(c['pivot_N']) if c['cap_N'] > 0.5 else None]
                for o in opt['res'] + opt['res_folded'] for c in [capres.get(o['case'], dict(cap_N=0, pivot_N=0))]],
      'vol': [round(ver[0]['vol_cm3'], 1), round(opt['vol_cm3'], 1)],
      'joints': [dict(r, oper=None if r['oper'] is None else rnd(r['oper'], r['unit']), misuse=rnd(r['misuse'], r['unit'])) for r in hc['rows']],
      'cap': dict(hc['cap'], share=[round(100*min(hc['cap']['share_60N'].values())), round(100*max(hc['cap']['share_60N'].values()))]),
      'budget': {k: bud[k] for k in ('rows', 'total', 'plate_2d', 'split', 'one_pin', 'both_pins', 'misuse')},
      'play': hc['pin']['play'], 'infill': [e/1000 for e in mat.E_INFILL],
      'hot': dict(fine_h=fine['h'], member=round(opt['res'][5]['vm_p998'], 1), vm=round(hot['vm']), principal=round(hot['principal']), at=hot['at'],
                  neck=round(max(q['principal'] for q in fine['cap'][mis]['spots']))),
      'brace': [[lab, bv[k]['cad_volume_cm3'], bv[k]['cases']['LC4 side 40 N']['grip_mm'], bv[k]['cases']['LC4 side 40 N'].get('vm_brace')]
                for lab, k in (('No brace', 'no brace, tilt free'), ('v5 brace (flat strip, captive nuts)', 'v5 brace, tilt free'), ('Optimised X-brace', 'new brace, tilt free'))]}
json.dump(an, open('viewer/analysis.json', 'w'))
for f in ('fea/vm_compare.png', 'fea/vm_paths.png'):
    shutil.copy(f, 'viewer/')
pl = json.load(open('out/plates/plates.json'))
json.dump([dict(plate=p['plate'], material=p['material'], mass_g=p['mass_g'], hours=p['hours'], img=p['img'], parts=[q['name'] for q in p['parts']]) for p in pl],
          open('viewer/plates.json', 'w'))
for f in glob.glob('out/plates/plate_*.png') + glob.glob('out/drawings/*.png'):
    shutil.copy(f, 'viewer/')
s = open('viewer/index.html').read()
def rep(a, b):
    global s
    if b in s: return                         # already applied (makes the script safe to rerun)
    assert a in s, a[:80]; s = s.replace(a, b)
rep("const COL={plunger:", "const COL={tpu_pad:'#23262d',bushing:'#23262d',plunger:")
rep(" hanger:['Hanger (×2)','Bolted to the bridge, resting against the plank. Holds the main pivot bolt and a plunger. Solid, without a window, and printed at 100 % infill: stiff against a side push.'],",
    " hanger:['Hanger (L/R)','Presses up against the bridge and rests against the plank. Bolted through the bridge cheek from the side into an M6 heat-set insert on its inner face. Holds the main pivot bolt and a plunger. Solid, without a window, and printed at 100 % infill: stiff against a side push.'],\n tpu_pad:['TPU pad','Snaps into a dovetail pocket in the cap bridge (glue as well). A tilted land near the table edge carries the cap: the hook holds by friction there.'],\n bushing:['TPU bushing (×2)','In the side plate\\u2019s in-use plunger hole. Holds the pin without rattle and gives a little, so the plunger and the spring-loaded cap never fight.'],")
rep(" plunger:['Plunger (×2)','Spring-loaded pin through the hanger into the side plate. Clicks into one hole in use and another folded. Pull the knob to release.'],",
    " plunger:['Plunger (×2)','Spring-loaded pin through the hanger into the side plate. In use it sits in a TPU bushing, which gives a little; folded it clicks into a plain hole. Pull the knob to release; pull and turn it a quarter turn to park it, and the pin stays out.'],")
rep(" desk_bridge:['Desk bridge','Screwed to the tabletop first, pushed against the back of the plank. Both hangers bolt to its ends from the side, so they are aligned and tied together.'],",
    " desk_bridge:['Desk bridge','Screwed to the tabletop first, pushed against the back of the plank. Two cheeks reach down outside the hangers; the hangers bolt to them from the side, 30 mm below the tabletop, so they are aligned and tied together.'],")
rep(" bbolt:['Bridge bolt (×4)','M6×35 from the side, through the hanger into a nut in the bridge.'],",
    " bbolt:['Bridge bolt (×4)','M6×25 from the side, through the bridge cheek and the hanger into an M6 heat-set insert.'],")
rep("const PARTS=[['hanger','hanger','2','147 × 96 × 12','Flat, either face down'],['desk_bridge','desk_bridge','1','115 × 96 × 16','Table side down'],",
    "const PARTS=[['hanger','hanger_L / _R','1 + 1','131 × 96 × 12','Outer face down, 100% infill'],['desk_bridge','desk_bridge','1','167 × 96 × 44','Table side down, cheeks up'],")
rep("['cap_bridge','tpu_pad (TPU)','1','94 × 56 × 1.5','Flat; glue into the cap bridge'],",
    "['tpu_pad','tpu_pad_R or _L (TPU)','1','94 × 56 × 3.8','Flange down; plate 9 has both, print it once'],['bushing','tpu_bushing (TPU)','2','Ø11 × 12','Standing; press into the side plates'],")
rep("['bbolt','M6×35 + nut','4','Hangers to bridge'", "['bbolt','M6×25','4','Bridge cheeks to hangers'")
rep(" ['Side plates: inserts and bearings','Melt an M3 insert into each plate\\u2019s spring spot. Press two 608ZZ into each plate from the outer face; the pockets are a light press fit.'],",
    " ['Side plates: inserts, bearings, bushing','Melt an M3 insert into each plate\\u2019s spring spot. Press two 608ZZ into each plate from the outer face; the pockets are a light press fit. Press the TPU bushing into the in-use plunger hole.'],")
rep(" ['Cap: inserts, bridge and legs','Melt 4 inserts into the cap bridge ends and 1 into each cap leg. Screw the legs to the bridge with M3×12. Glue in the TPU pad.'],",
    " ['Cap: inserts, bridge, legs and pad','Melt 4 inserts into the cap bridge ends and 1 into each cap leg. Screw the legs to the bridge with M3×12. Push the TPU pad\\u2019s flange in under the lip, with a little glue.'],")
rep("cap=['cap_leg_L','cap_leg_R','cap_bridge','hinge_tube'];", "cap=['cap_leg_L','cap_leg_R','cap_bridge','hinge_tube','tpu_pad'];")
rep("    D.BB.forEach((b,i)=>ycyl(3,sg*(Y.kn0-25),sg*(Y.kn1+6),b[0],b[1],scene,'bb'+s+i,'bbolt'));",
    "    D.BB.forEach((b,i)=>ycyl(3,sg*(Y.cheek-25),sg*(Y.cheek+4),b[0],b[1],scene,'bb'+s+i,'bbolt'));\n    ycyl(D.BUSH/2,sg*Y.in,sg*Y.out+sg*.3,Kx,Kz,frameC,'bush'+s,'bushing');")
rep(" [['cap_bridge',[0,0,120]],", " [['cap_bridge',[0,0,120]],['tpu_pad',[0,0,-40],.9],")
rep(" [['side_plate_L',[0,-90,0]],['side_plate_R',[0,90,0]],", " [['side_plate_L',[0,-90,0]],['side_plate_R',[0,90,0]],['bushL',[0,-70,0],.75],['bushR',[0,70,0],.75],")
rep("const MOVING=['side_plate_L',", "const MOVING=['ins6HL0','ins6HL1','ins6HR0','ins6HR1','ins6PL0','ins6PL1','ins6PR0','ins6PR1','ins6XL0','ins6XL1','ins6XR0','ins6XR1','tpu_pad','bushL','bushR','side_plate_L',")
if 'id="plateGal"' not in s: rep('''<section class="band" style="padding-top:0"><div class="wrap">
  <div class="panel"><h2>Checked, and still open</h2><ol>''', '''<style>
.gal{display:flex;gap:16px;overflow-x:auto;scroll-snap-type:x mandatory;padding-bottom:6px}
.gal figure{flex:0 0 min(92%,760px);scroll-snap-align:start;margin:0;background:var(--bg);border:1px solid var(--line);border-radius:6px;padding:10px}
.gal img{width:100%;height:auto;display:block;background:#fff}
.gal figcaption{font-size:13px;color:var(--mut);margin-top:6px}
.navbtns{display:flex;gap:8px;margin:8px 0 0}
</style>
<section class="band" style="padding-top:0"><div class="wrap">
  <div class="panel"><h2>Print plates on the A1: no supports, about 70 h and 1.5 kg PLA per mount</h2>
  <p style="max-width:80ch;margin:0 0 12px">Six PLA plates and one TPU plate per mount, packed on the 256 × 256 mm bed. Red marks surfaces steeper than 50° that aren’t on the bed. They are all small and print fine: the 0.25 mm steps of the bed-side chamfers, the 1 mm TPU-pad lip, and short bridges over nut traps and the plunger housing chamber. Printability fixes: horizontal holes are teardrops, hex nut traps point a corner up, the spring-spool grooves have a 45° flank, and the cap bridge has chamfers instead of fillets on its bed side. Mass and time are rough estimates (±30%). The 3MF files in the zip open in Bambu Studio with this layout.</p>
  <div class="scroll"><table><thead><tr><th>Plate</th><th>Parts</th><th class="n">Mass</th><th class="n">Time</th></tr></thead><tbody id="plates"></tbody></table></div>
  <div class="gal" id="plateGal" style="margin-top:14px"></div>
  <div class="navbtns"><button class="ghost" data-gal="plateGal" data-d="-1">Previous</button><button class="ghost" data-gal="plateGal" data-d="1">Next</button></div>
  </div>
</div></section>

<section class="band" style="padding-top:0"><div class="wrap">
  <div class="panel"><h2>Technical drawings</h2>
  <p style="max-width:80ch;margin:0 0 12px">Six A4 sheets generated from the CAD. The drilling template prints at 1:1; check its 100 mm bar first. The PDF is in the zip.</p>
  <div class="gal" id="dwgGal"></div>
  <div class="navbtns"><button class="ghost" data-gal="dwgGal" data-d="-1">Previous</button><button class="ghost" data-gal="dwgGal" data-d="1">Next</button></div>
  </div>
</div></section>

<section class="band" style="padding-top:0"><div class="wrap">
  <div class="panel"><h2>Checked, and still open</h2><ol>''')
rep('''  <li>End stops: the cap lug touches the plate at 0° and between 30° and 33°.</li>''',
    '''  <li>Plunger and cap don’t fight: the plunger sets the frame angle, and the spring-loaded cap lands on the table anywhere in a window of about 3° (about ±7 mm at the pad) before its closed stop. The TPU bushing in the in-use plunger hole takes up the last fraction of a millimetre. The cap opens to 30°.</li>''')
if "const DWG=" not in s:     # gallery code already present (also after the language toggle rewrote it)
  rep("fetch('viewer_parts.json')", """const DWG=[['general_arrangement','General arrangement, side view (1:3.5)'],['bridge_template','Desk bridge drilling template (1:1)'],['side_plate','Side plate with hole table (1:1)'],['hanger_capleg','Hanger and cap leg (1:1.25)'],['platform','Platform, top view (1:1.25)'],['sections','Sections: pivot stack, plunger, TPU pad lip']];
document.getElementById('dwgGal').innerHTML=DWG.map(d=>`<figure><img loading="lazy" src="${d[0]}.png" alt="${esc(d[1])}"><figcaption>${esc(d[1])}</figcaption></figure>`).join('');
fetch('plates.json').then(r=>r.json()).then(pl=>{
  const cnt=a=>Object.entries(a.reduce((m,n)=>(m[n]=(m[n]||0)+1,m),{})).map(([n,c])=>c>1?`${c}× ${n}`:n).join(', ');
  document.getElementById('plates').innerHTML=pl.map(p=>`<tr><td>${esc(p.plate.replace(/ - .*/,''))} <span class="small">${esc(p.material)}</span></td><td>${esc(cnt(p.parts))}</td><td class="n">${esc(p.mass_g)} g</td><td class="n">${esc(p.hours)} h</td></tr>`).join('');
  document.getElementById('plateGal').innerHTML=pl.map(p=>`<figure><img loading="lazy" src="${esc(p.img)}" alt="${esc(p.plate)}"><figcaption>${esc(p.plate)}</figcaption></figure>`).join('');
}).catch(()=>{});
document.querySelectorAll('[data-gal]').forEach(b=>b.addEventListener('click',()=>{const g=document.getElementById(b.dataset.gal);g.scrollBy({left:(+b.dataset.d)*g.clientWidth*.9,behavior:'smooth'})}));
fetch('viewer_parts.json')""")
rep("insert:'#c9a227',", "insert:'#c9a227',insert6:'#c9a227',")
rep("    ycyl(D.BUSH/2,sg*Y.in,sg*Y.out+sg*.3,Kx,Kz,frameC,'bush'+s,'bushing');",
    "    ycyl(D.BUSH/2,sg*Y.in,sg*Y.out+sg*.3,Kx,Kz,frameC,'bush'+s,'bushing');\n    D.BB.forEach((b,i)=>ycyl(4.35,sg*Y.kn0,sg*(Y.kn0+6.8),b[0],b[1],scene,'ins6H'+s+i,'insert6'));\n    D.PLH.forEach((c,i)=>ycyl(4.35,sg*D.RIBIN,sg*(D.RIBIN+6.8),c[0],c[1],frameC,'ins6P'+s+i,'insert6'));\n    D.XBH.forEach((c,i)=>ycyl(4.35,sg*(D.XBY-6.8),sg*D.XBY,c[0],c[1],frameC,'ins6X'+s+i,'insert6'));")
rep('<p>Bolts under a 40 mm tabletop behind a 70 mm front plank.', '<p>Bolts under a 40 mm tabletop behind a 70 mm front plank, via a desk bridge.')
open('viewer/index.html', 'w').write(s)
print('ok')
