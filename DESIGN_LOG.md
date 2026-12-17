# Design log

Why the mount looks the way it does, in the order the decisions were made.

## Concept (v1)
- Plate screwed under the table + hinge + arm, stick folds 180° under the table.
- The table's front plank (48 mm in, 70 mm high) forced the hinge **below** the plank and the
  base **behind** it; the arm wraps under the plank and comes up in front of the table edge.
- The user wanted the stick **lower** (grip top about level with the table) and a **clip on top of the table**.
- Reference: an Etsy fold-away HOTAS mount (two side plates, X-brace, crossbar, edge cap held by springs).
  Adopted: side plates + crossbars + edge cap. Adapted to the plank.

## Mechanism (v2)
- 608ZZ bearings at both joints (user had them). Later run on M6 with printed stub sleeves filling the 8 mm bore.
- Cap hinge moved down to the plate corner (user request). With a low hinge, the cap swings through the grip
  if opened far, so the open stop is at 30°. 30° still clears the table edge for the fold (needs > 24°).
- Hinged cap + spring: the spring gives the preload and the plunger sets the frame angle. The first analysis
  also said that the table reaction opens a hinged cap, so the cap cannot carry load. That was wrong: with
  friction under the pad the cap is a hook that locks itself (see "Load paths and corrected analysis").
- Cap snaps over the edge on deploy: the table edge pushes it about 10° open, the spring closes it.
- Index plungers (DIY: M6×50 pin, spring, two jammed nuts, printed housing + knob) on the hangers.

## Structural optimisation (v3)
- Load cases (`fea/loads.py`): weight; 40 N push/pull at the grip; 40 N side; 60 N hand resting on top;
  300 N lean on the platform front edge (misuse).
- The plunger was the weak link: at 30 mm from the pivot it saw about 560 N at a 60 N hand and 9× play
  amplification at the grip. Moved to 55 mm.
- SIMP topology optimisation over the free space (fold sweep, cap lug sweep, plank, platform keep-outs) gave a
  truss. Side plate vs the v2 layout: 136 vs 151 cm³, grip deflection 1.2 vs 7.4 mm (60 N hand),
  peak stress 14.7 vs 59 MPa (misuse). Hanger: frame around one window.
- Weakest remaining: 608 at misuse 1.3× its static rating; M6 pivot bolt 1.5× (use 8.8 steel).

## Mounting (v3 to v4)
- Two separate hangers were hard to align and hard to screw (access from below blocked by the frame).
  Now: a **desk bridge** is screwed to the table first (against the plank, drilling template on sheet 2);
  the whole moving unit is built on the bench and lifted in; hangers bolt to the bridge's **cheeks from the side,
  30 mm below the table** (straight screwdriver access). Cheeks 13 mm so an M6×25 ends flush at the hanger's inner face, where it threads into an M6 heat-set insert.

## Tolerances (v4)
- The plunger sets the frame angle; the cap is hinged and sprung, so it adapts. Its closed stop now sits about 3°
  past the nominal clip position, so the cap always lands on the table with spring preload, giving a window of
  about ±7 mm at the pad. The in-use plunger hole has a **TPU bushing** (no rattle, a little give); the folded
  hole is plain (6.1 printed, drill 6.0).
- TPU pad on the cap bridge: flange snaps in under a 0.8 mm lip (1 mm overhang) and is glued as well;
  stands 0.5 mm proud.

## Printability (v4)
- Every part prints without supports on the A1. Horizontal holes are teardrops, nut traps vertex-up,
  spool grooves have a 45° flank, the cap bridge's bed-side edges are chamfered (not filleted),
  stepped 1 mm chamfers on plates, hangers and cap legs.
- Platform lightened with triangle pockets between the ribs.

## Cleanup (v5)
- Outlines of the side plate and hanger smoothed (Gaussian on the contour, 3.2 mm), slits under 9 mm
  closed (16 mm around the cap hinge), functional bosses, plunger track and stop pads restored, keep-outs re-applied.
  Side plate 143.6 cm³; FE: 1.11 mm grip deflection (60 N hand), 14.2 MPa at misuse.
- Bug found by the user: moving the plunger to 55 mm put the folded plunger hole Q on top of an x-brace bolt
  hole. X-brace holes moved to (-55, -133) and (-21, -136); `holecheck.py` added.
- The in-use plunger hole sat on the plate edge (8 mm plank margin in the old fold keep-out was too wide);
  margin 3 mm, bushing 10 mm OD, boss restored.
- X-brace flanges follow the plate outline (no corners sticking out), flat top edge, printed upside down.
- Knob: 1.2 mm concave waist and 0.8 mm dished top (flanks < 15°, prints without support).

## M6 heat-set inserts
- Bridge bolts and platform bolts thread into CNC Kitchen M6×6.8 short inserts (D2 8.1 mm, 6.8 mm long, min. wall 3.3 mm) instead of captive nuts.
  Holes are round, depth L + 1 = 7.8 mm, open on the hanger's inner face and on the platform ribs' inner faces. Platform bolts are now M6×20.
- Wall around D2 (checked in `holecheck.py`): hanger 8.0 / 10.0 mm, platform ribs 4.0 mm.
- The x-brace keeps its captive nuts: its flanges follow the plate outline, and hole XB0 is only 3.8 mm from the edge (6.8 mm for XB1), under the 7.35 mm needed (4.05 + 3.3). (Superseded in v6: the new x-brace has M6 inserts, see below.)

## M3 heat-set inserts
- CNC Kitchen M3x5.7 standard insert (art. no. TC-M3x5.7, 100 pcs): hole D2 4.0 mm, depth L + 1 = 6.7 mm (was 6.0), min. wall 1.6 mm. 12 per mount.
- The short M3x3.0 would also fit, but the standard one holds more thread. All parts at the insert spots are 10 mm or thicker.
- Wall around D2 (checked in `holecheck.py`, not counting the 1 mm stepped edge chamfer at the face): hanger 10.9 / 2.0 mm, side plate 7.8 mm, cap leg 2.0 mm, cap bridge ends 3.2 mm.
- Parameters: `INS3_D`, `INS3_L`, `INS3_W`, `INS3_DEPTH` in `foldmount.py`.

## Smooth outlines (v6)
- The 3D page showed rough edges. Causes, in the geometry: outlines were polylines simplified to 0.08 mm
  (15-40° facets in tight corners), chamfers were 4 steps of 0.25 mm, and the swept keep-outs
  (fold, cap-leg sweep at 2° steps) left a sawtooth on the hanger. In the page: flat shading.
- Fix: `fair()` in `fea/smooth.py` rounds every corner (r 1.5 mm; only the stop-pad notches stay sharp)
  and smooths the sweep sawtooth; sweeps sampled at 0.25° / 0.5°. `profile_solid()` builds each ring
  as one spline with a true 45° chamfer (side plate 6 s instead of 27 s). The page shades smooth
  with a 32° crease angle.
- The finer cap sweep cuts the hanger 1.7 mm deeper near the lower M3 plunger-housing insert. `smooth.py`
  keeps a 1.8 mm wall around it (1.6 min.), which takes the clearance to the swept cap from 3 to 1.5 mm
  at that spot (`check.py`: no collision).

## M8 axles (v6)
- The pivot and the cap hinge run on M8 8.8 threaded rod instead of M6. M8 fits the 608 bore
  (8 mm) directly, so the printed stub sleeves are gone. (Correction, v7: M8 rod is 7.76-7.97 mm over the
  thread, so it has 0.03-0.24 mm of play in the 608 bore; not zero.)
- Pivot axle bending at misuse: 3.6× margin (M6: 1.5×). Holes in hangers and cap legs 8.5 mm (v7: 8.1, drilled 8.0),
  tube and spacer bores 8.4 mm. Axles 165 mm (pivot) and 160 mm (hinge), nyloc + washer each end.
- All other joints stay M6 / M3.

## X-brace from a 3D optimisation (v6)
- 3D voxel model of the frame (`fea/frame3d.py`: plates, platform, brace; 3 mm voxels; bolts as bonded
  discs; the 608s as pins, tilt free or held). The brace only matters for the side load (LC4): the plates
  hang on the bearings like two pendulums, and the brace makes them one frame with the platform.
  Grip sway at 40 N side load, tilt free: no brace 14.0 mm, v5 brace 6.7 mm. All other cases: no change.
- 3D topology optimisation for LC4 (`fea/brace_topo3d.py`). Fully bonded to the plates (concept, 6 mm
  voxels): material goes to a horizontal shear web at the top, between pivot and hinge. With the real
  joints (2 bolts per plate, 3 mm voxels, 17 cm³): a clean X from bolt to bolt, deeper at the flanges.
- CAD (`fea/brace_outline.py` -> `xbrace_profile.json` -> `xbrace()`): web (top view) and flange (side
  view) outlines from the density field, faired like the plate, lofted with chamfers. The top face is
  one plane, tilted 4.6° with the arm's top edge (the highest plane that stays 1.2 mm inside the plate
  outline and leaves the insert wall above XB0): the brace prints on it, and only the insert holes
  overhang. The flange arches over the folded plunger hole Q (pin tip).
- M6×6.8 inserts in the flanges (wall 3.4 / 3.7 mm), pressed in from the plate side, so the bolt pulls
  them onto the plate. M6×12 socket heads from outside.
- Bug found: the XB0 bolt head stood 6 mm proud of the plate's outer face, and the hanger passes over it
  at fold 124-140° (1 mm gap). The heads now sit flush in Ø11 × 6.5 counterbores (`XB_CB`).
- Result (bearing tilt free / held): grip sway 5.6 / 4.8 mm (v5 6.7 / 5.2), peak brace stress 4.3 MPa
  (v5 7.0), 16.0 cm³ (v5 16.8). `make brace` re-checks (`fea/brace_verify.json`).

## Plunger with park position (v7, design review W1, W2, W3, W9, W11)
- W1: the two M3 screws of the housing sat at radius 11 mm, on the surface of the 11 mm body, which
  blocked about half of the shank and the head. The inserts moved to radius 14.5 mm at 45° and 135° (above K).
  Hanger wall 6.3 / 4.9 mm. An M3 socket head clears the body by 0.75 mm. One STL: the left housing is the
  same part turned 180° about its axis.
- W2: the knob sat on a bolt head in an open hex socket, so a pull took it off, and the parts list also gave
  a rod (no head). Now the pin is a 70 mm length of M6 rod. The knob is clamped between two M6 nuts (one in
  a hex pocket in its underside, one in a recess on top), so it can pull and turn the pin. The collar (two
  jammed nuts) still stops on the hanger face. One protrusion everywhere: 7 mm from the hanger's inner face
  (1 mm race-spacer gap + 6 mm into the plate).
- W3: park position. Two 60° lugs on the housing end sit in two slots in the knob's underside when engaged.
  Pull the knob 8 mm and turn it 90°: it rests on the lugs in two 0.6 mm detents, and the pin tip stays
  0.4 mm inside the hanger guide (1.4 mm clear of the plate). The lugs are wide arcs, not pegs, because
  they are loaded across the layers when someone twists the knob without pulling it.
- With both pins out, the stick is a pendulum with its rest at about 75° (gravity torque about P is zero
  there; 3.3 N·m toward 75° in use and 3.1 N·m folded). With both pins out only the cap hook holds the
  frame, and a push of 5-17 N on the cap releases it (FE analysis PR), so the sequence keeps a hand on the grip. The pin track on the plate is continuous from the in-use hole to the folded
  hole (the bushing fills the hole edge from 0° to 8°), so released pins ride on the plate and click in
  by themselves. New sequence (README, Use): park one pin, hold the grip, park the other, lift the cap,
  lower the stick to its 75° rest, release both knobs, push on to 140°. Two hands throughout.
- Friction ring at P (review option): not added. An axial TPU ring between plate and hanger would need
  about 0.01 mm of compression for a useful 1-2 N·m and would put axial load on the 608s (see W13). With a
  stable rest at 75° and the park position, the hand guides the swing.
- Spring room: the chamber is 28.5 mm (was 26). With the 0.8 × 10 × 20 spring: 18.1 mm engaged, 10.7 mm
  parked, 9.8 mm while turning the knob (solid length about 6.4-8 mm).
- W9: the pin guide in the hanger was 6.7 mm on an M6 thread of 5.79-5.97 mm: 0.7-0.9 mm of play, 3.5-4.3 mm
  at the grip. Now printed 6.1, drilled 6.0. The M8 axle holes in hangers and cap legs: printed 8.1,
  drilled 8.0 (were 8.5). Constants `PIN_GUIDE`, `AXLE_HOLE`; tube and spacer bores stay 8.4 (`BOLT8`).
- W11: the pin bends over a 4.75 mm lever (1 mm gap, 1.5 mm cone, half of the 4.5 mm contact), not 2 mm:
  about 400 MPa at the 300 N misuse case. 8.8 steel (640 MPa yield) holds it; A2-70 (450) barely, A2-50
  (210) does not. Normal use is about 70 MPa, fine for any grade. A deeper pin does not help in this model:
  it lengthens the lever. The hand calculation (`fea/hand_calcs.py`) is corrected in the FE update.
  The user chose A2 rod (already bought) and accepts that a misuse lean can bend a pin.
- Stepped bridges (W25) under the chamber roof and the knob's nut pocket. `check.py` now includes knobs
  and pins: parked during the fold sweep, engaged in the holes at 0° and 140° (no overlap). Past 140° the
  plates touch the plank at about 143°.

## Frame joints and axle stacks (v7, design review W10, W12 to W15, O8)
- Axle stacks (W13): the x-brace and the platform ribs end at `Y_JOINT` = Y_IN − 0.2, so the frame
  bolts pull each plate 0.2 mm inward. The 6 mm inner spacers then pushed the inner races 0.2 mm out of
  line with the outer races (side play, or 90 to 140 N axial load on the bearings). Inner spacers are
  now 5.8 mm. The tube stays 88 mm: a shorter tube would load the bearings axially.
- The old order (bearings first, tube and spacers last) could not work: the 26 mm tube does not pass
  through a plate. Now the tube stacks go between the plates on the axle rods before the frame is bolted.
- The printed 1 mm race rings carried the full nut force on 48 mm² (64 MPa at 5 N·m). They are now
  steel shims DIN 988 8 × 14 × 1 (same thickness, so nothing else moves). The nuts are set by turn, not
  torque (nyloc drag alone can reach 6 N·m): tighten until the play is gone, then 1/8 turn.
- Platform rib inserts (W12): the hole was 7.8 mm deep in an 8 mm rib (0.2 mm skin that cannot print),
  and from the inner face the other rib blocks the soldering iron. Ribs are now 9 mm (`RIB_T`), the
  inserts go in from the plate side (1.2 mm floor), and the edge skirts start at x = 45 (`SKIRT_X0`),
  so the iron has a straight path to every rib hole.
- Bolted joints in PLA (W14): a DIN 125 washer under every M6 head (x-brace counterbores now
  Ø12.6 × 8.1). Torque: M3 0.3 to 0.4 N·m, M6 2 to 3 N·m; tighten again after 1 day and 2 weeks.
- Plate (W10, O8, W15), in `fea/joint_features.py` (called by `smooth.py`, adds material only):
  - Stop notches: the lug corners are R 2 (`stop_lug()`, `STOP_R`), so the four notches where the lug
    sweep meets the stop pads are R 2.35 (were 0.5 to 0.95 mm). Lug faces and stop angles are unchanged.
  - Gusset in the inner corner of the bottom chord and the down leg (was R 1.5); the keep-out there
    (x < −9, z < −238) protected nothing and is now limited to x < −42.
  - Neck: the dip in the front edge of the upright below the cap hinge, near (23.5, −170.5), is filled
    up to an R 27 arc (+2.2 mm width). It is in tension when the cap carries the load.
  - Solid foot: the down-leg window is closed below z = −248, where the plate overlaps the platform
    rib, and a third platform bolt per side sits at (−2, −254).
  - Plate +10 cm³ (152.9 cm³). 2D FE (99.8th percentile, as before): 60 N hand 1.11 → 0.96 mm,
    300 N misuse 14.2 → 11.7 MPa.
- Side sway (W15), 3D frame model (`fea/frame3d.py`, current brace, 40 N side load):
  tilt free 5.55 → 4.89 mm, tilt held 4.79 → 4.26 mm; hand 1.38 → 1.11 mm, misuse 11.1 → 9.0 mm.
  A flat X-lacing under the ribs, fully bonded (26 cm³), gave only 4.89 → 4.38 mm; a bolt-on version
  would give less. It is left for the platform redesign once the stick's hole pattern is measured (O7).

## Load paths and corrected analysis (design review)
- **Two load paths.** A downward load turns the frame about the pivot P. Path A: the plunger pins hold the
  plates on the hangers. Path B: the cap is a two-force link from the hinge H to its contact on the
  tabletop, and the pad needs a friction coefficient of |x - H_x| / (z - H_z) there to lock. With a square
  edge and the old seat (cap 1.4° open on the edge) that was 0.14. With the live edge and the TPU land
  (cap section of v7) it is 0.23 at 40 mm, 0.21 to 0.31 for 38 to 41 mm tabletops. TPU on a tabletop has
  0.4 to 0.8, so the hook holds. `fea/cap_path.py` has the geometry,
  the stiffness and the stresses of the cap parts.
- Forces per side, 60 N hand / 300 N misuse. Pins carry: pin 157 / 916 N, pivot 189 / 1044 N. Cap carries:
  cap leg 81 / 470 N, pivot 43 / 317 N, pins near zero. With both paths and no play at the pins the cap
  takes 32 to 49 % of the moment (stiffness of the TPU bushing vs the cap); with play it takes up to 100 %.
  The share cannot be predicted, so every part is checked for both paths (`verify.py` supports
  'pins', 'cap', 'both', 'folded'; `hand_calcs.py` groups its rows by path).
- **Decision (user): the cap hook is the designed load path for downward loads, the pins are the
  backup.** The cap seat must put the pad pressure near the table's front edge: the hook needs a friction
  of 0.14 there, but 0.38 when the pad lies flat and the pressure sits at its rear edge (the area of the
  contact does not matter, its position does). A top edge that sits 10 mm behind the bottom edge (live
  edge) raises 0.14 to 0.20, and a contact on a rounded edge adds the slope of the surface there (4° add
  0.07). `cap_path.py` finds the contact from the CAD sections of the pad, the cap and the tabletop
  (`table_section()` in foldmount.py if present, else a square edge at x = 0), so it follows a new cap
  seat. `cd fea && python3 cap_path.py` prints rest angle, contact kind and friction for 38 to 41 mm tabletops.
  The land seat in the cap section below follows this. Test on the first build: pins out, cap down, 60 N on the grip.
- With the pins out and the cap shut, the hook alone holds the frame. A push of 5 to 17 N on the cap
  releases it: lift the cap before you pull the knobs.
- **Stress is reported two ways.** Member stress = 99.8th percentile of the element stresses (what the old
  "peak" was). Element maximum = the true hot spot, with its position. Side plate at 300 N misuse: member
  stress 11.5 MPa (pins) / 11.1 MPa (cap). Hot spot: the inner corner at (-40, -235), compression, 19 / 19 /
  21 MPa on 1 / 0.5 / 0.25 mm meshes: it does not rise with a finer mesh. Before the gusset and the
  rounded notches (frame joints section) it was a sharp corner at (-9, -239) with 29 / 36 / 42 MPa, and
  the member stress was 14.1 / 15.7 MPa. Under the cap path the neck of the front upright below H has
  16 MPa tension (24 MPa before the neck was filled).
- **More load cases** (`fea/loads.py`): LC7 hand 80 mm off centre, LC8 lift 60 N, LC9 side 100 N, LC10
  300 N on a front corner, LC11/LC12 folded (weight; knee 100 N from the side). The six design cases keep
  their names; the optimisations use only those. The mass of the moving unit comes from the CAD
  (`fea/mass_props.py`): 1.13 kg, centre of gravity 30 mm in front of the table edge (was a 0.45 kg guess).
- **Bought hardware.** The rods are A2 stainless without a class mark, so margins are given for A2-50
  (yield 210 MPa) and A2-70 (450 MPa); `fea/materials.py` holds all material data. Pins as the only path
  at misuse: pin bending 409 MPa (A2-50 0.5x, A2-70 1.1x), pivot axle 177 MPa (1.2x / 2.5x). Cap path:
  hinge axle 165 MPa (1.3x / 2.7x), and the pins see almost nothing. The TPU is Extrudr FLEX medium,
  Shore 98A (harder than the 95A assumed before): good for the bushing, and the pad still has grip.
- Events where a pin can bend (pins carry alone): only one pin engaged at misuse (817 MPa), 300 N on a
  front corner (658 MPa; the pivot 608 then has 1847 N, 0.7x its static rating), side push 100 N
  (349 MPa), knee from the side when folded (287 MPa).
- **Table screws.** The front screw row is in tension when the pins carry: 124 N in use, 672 N at misuse
  (flexible bridge; 552 N if the bridge is rigid). M6x15 wood inserts in chipboard pull out at 1070 to
  2290 N (mean values), so 1.6x to 3.4x at misuse, and 0.5x against a working limit of one third.
  With the cap path the pivot pushes the hanger up against the bridge and the screws see no tension.
- Weakest points of the cap path at misuse: with the old seat the M3 insert seat at the bridge end (59 MPa
  edge pressure, yields locally). With the v7 cap (V key, 15 mm arm, contact 20 mm behind the leg): the top
  arm of the cap leg 32 MPa (1.3x), the cap leg 28 MPa, the key 14.7 MPa, the plate neck below H 16 MPa.
  Cap path stiffness 260 to 304 N/mm (old seat 391 to 466).
- **3D frame model corrected** (`fea/frame3d.py`). The old model called 76 % of the plate cells solid
  "skin" (any 3 mm cell next to a surface). Now each cell gets its true solid share from the print
  settings: 2.2 mm of walls in the layer plane, 1.0 mm top and bottom layers along the print axis, wall
  2.2 GPa, infill 0.25 to 0.4 GPa (estimate). Solid share: plates 39 %, platform 40 %, brace 74 %.
  Grip sway at 40 N side load, frame only: 7.0 to 7.7 mm with free bearing tilt, 6.2 to 6.8 mm held
  (old model: 4.9 / 4.3, the numbers of the frame joints section). No brace 14.1 mm, v5 brace 8.1 mm:
  the optimised brace is still the best. Before the frame joints work the corrected model gave 7.5 mm
  (no brace 18.9, v5 brace 8.9).
- **Deflection budget at the grip** (`fea/budget.py`), elastic, low to high. Hand 60 N: 2.2 to 2.9 mm
  when the pins carry (frame 1.4 to 1.6, hanger 0.6, TPU bushing 0.2 to 0.7), 2.3 to 2.6 mm when the cap
  carries (frame 1.0 to 1.1, cap 1.2 to 1.4). Side push 40 N: 10.3 to 13.8 mm (frame 6.2 to 7.7, hanger
  3.3 to 4.0, bushing 0.9 to 2.2). The side plate alone (2D, rigid pins) gives 0.9 mm at 60 N: the old
  headline number left out the platform, the hanger and the bushing. Pin play comes on top
  (`hand_calcs.py`). Not included: desk bridge, tabletop, the stick's own base. Before the frame joints
  work: 2.4 to 3.1, 2.1 to 2.3 and 10.9 to 14.3 mm.
- What the budget shows: for the side push, the platform and the plates share the frame's part (rigid
  platform: 2.2 mm, rigid plates: 3.0 mm, in place of 7.0 mm), and the hanger between pivot and plunger
  is the next largest spring. Stiffer hangers and a stiffer platform joint are worth more than more
  material in the plates.

## Cap, stick interface and leg zone (v7, design review W18-W26, O1, O6)
- Cap seat: at cap 0° the pad stood 0.5 mm into the tabletop, so the cap rested 1.5° open on the table's
  front edge (line contact). The cap bridge and the leg tops now sit `CAP_Z0` = 0.8 mm higher: the pad is
  0.3 mm above the nominal top. (The live edge below changed the contact to a land on the pad.)
- Correction to v2: with friction under the TPU pad, the cap is a self-locking hook and can carry load (review W6).
- Cap spring: the bought 1.0 × 8 × 35 springs (rated 2.5 kg) stretch about 12-15 mm, the old posts needed 17 mm.
  A search over post positions (plate material, insert wall, clear of the hinge nut, the pivot nut and the
  plunger housing in the whole fold) gave at most 75 N mm closing torque for one spring. Two springs hooked
  together in series double the travel: posts `SPR_C` (3, -161) on the cap tail and `SPR_S` (34.5, -229) on the
  plate's front upright. 7-10 N per side at rest, 17-20 N at the open stop, energy back to the stop 0.16 J per side
  (review: 0.5-0.9 J). Rate and initial tension are estimates; measure one chain.
- The closed stop is the lug's bottom face on the plate. A 1 mm TPU strip there damps it (lug bottom raised 1 mm, so the stop through the TPU stays at -3.5°; PLA on PLA at -5.8°).
- Deploy stop: a TPU bumper under the plank, above each plate's arm, meets the plate 2° past the in-use position.
  A stop on the hanger is not possible: the plate sweeps every point near the hanger during the fold.
- Plank anchor (O6): a 10 mm flange between the plates bolts to the plank with 2× M6 into wood inserts,
  so the front table screws no longer carry the tipping moment alone. Cheek gap 0.6 mm with a 2 mm lead-in;
  the bridge front now sits on the plank face (the hangers were 0.2 mm into the plank).
- Stick: 2× M6 holes, probably 50 mm apart (Thrustmaster T.16000M/FCS/TCA/FarmStick base family, not measured);
  the slot cross takes both directions. Socket heads with washers in a 13 mm channel, 3 mm skin (countersunk heads
  touched only the slot edges). The USB cable leaves the rear of the base: rear notch in the platform and a clip on
  the pivot tube, so the cable passes the pivot on its axis. Platform corners R 9 against warping.
- Finger guard: the plate moves 1 mm behind the hanger window, so a 2 mm skin closes the window on the outer face.
- TPU bushing: sits on a 2 mm floor at the bottom of a blind seat, so the pin cannot push it through.
- `fit_coupon`: each fit three times, one step apart, to tune `BRG_FIT`, `INS3_D`, `INS6_D` and the pin holes
  before the long prints.
- Cap as the main load path (user's choice; the plunger pins are the backup). The cap is a two-force link from the
  hinge H to its contact on the tabletop, so it holds only by friction there: needed friction = |x - H_x| / (z - H_z),
  smallest for a contact near the front edge. A stop on the front face of the tabletop does not help: every contact
  force above H that pushes the cap forward opens it.
- Live edge (measured): the top surface is 10 mm shorter than the bottom. `EDGE_TOP_X`, `EDGE_BOT_X` (model: bottom
  edge 48 mm in front of the plank, not confirmed) and `EDGE_R` (assumed 4 mm round-over) set `table_section()`, the
  table proxy and the pad. The flat seat put the contact on the pad's rear end (friction 0.38). Now a TPU land on
  the pad, 7 mm long, 1.2 mm proud, face tilted 2.5° (rear end higher), ends 5 mm behind the round-over
  (`PAD_LAND_X1`). The friction counts the surface normal: on the round-over it leans forward and adds about 0.07,
  and a thicker tabletop opens the cap, which moves the land forward 2.4 mm per degree. So the land starts 5 mm back:
  contact at x -22 to -13 for tabletops 38.5 to 41 mm, friction 0.23 at 40 mm, 0.21-0.24 for 39.5-40.5 mm,
  0.28 at 38.5 and 0.30 at 41 (there the land reaches the round-over). Cap legs 1.4 mm or more clear of the
  bottom corner. Each mm the edge sits further back costs about 0.007 on flat wood; set `EDGE_TOP_X` from the
  measurement, and only the TPU pad changes.
- Measured edges (user, plank front face to the edge, along each mount): right mount bottom 48-51 mm, top 4-10 mm
  shorter; left mount bottom 41-47 mm, top 8-10 mm shorter (`MOUNTS`). Only the TPU pad changes per mount:
  `pad_land_x1()` puts the land 5 mm behind the round-over where the top edge sits furthest back (right -19,
  left -26). `capcheck.py` checks both mounts over the measured ranges, tabletop 39.5-40.5 mm: right 0.21-0.24,
  cap legs 1.1 mm or more from the bottom edge (51 mm); left 0.27-0.30 (the top edge up to 17 mm back puts the
  contact 6 mm further from H; the floor there is about 0.27). Mechanism check at both extremes: same results.
- Cap arm 15 mm high (`CAP_TOP`, was 12): with the contact 13 mm further back, the leg's top arm was the weakest
  spot in the cap at the misuse load (36 MPa, 1.1x); bending stress goes with 1/h², so about 23 MPa now.
- V key: a 45° tongue (3 mm) on each cap leg's inner face sits in a groove in the bridge end (0.2 mm clearance,
  closed ends), between the two M3 screws. It carries the bridge-to-leg shear in Z and X, so the M3 inserts
  (59 MPa edge pressure at the misuse load before) only clamp. The 45° flanks wedge: about 230 N axial on each
  M3 screw at the misuse load. The screw carries it easily; the insert's pull-out is not rated here. Flatter flanks
  would wedge less but need support in the bridge groove. The legs go on the bridge sideways, before the hinge axle.

## Stiffer hanger (v8)
- The deflection budget (`fea/budget.py`) put 3.3 to 4.0 mm of the 10.3 to 13.8 mm grip sway at a 40 N
  side push into the hangers: in-plane give between the bridge bolts and the loads at P and K.
- 2D FE of the hanger (`fea/hanger_fe.py`), grip sway from the hanger at 40 N side, contact / bolts-only
  support:
  | Hanger | Outline | Infill | Sway from the hanger |
  |---|---|---|---|
  | v7 | frame around one window | 40 % | 3.28 / 4.01 mm |
  | window closed, left column widened | solid | 40 % | 2.36 / 2.86 mm |
  | v7 outline | window | 100 % | 1.46 / 1.78 mm |
  | **v8** | solid | 100 % | **0.93 / 1.11 mm** |
- Variants that were tried and dropped: a rib or web between P and K only, diagonals P to the bridge or
  K to the bridge, an X brace in the window. Each gives 1 to 6 % less sway. Filling every free mm² gives
  only 5 % more than the v8 outline. The give is spread over the whole frame and the soft 40 % gyroid
  core (0.7 GPa smeared, against 2.2 GPa solid). So both: the window is closed and the left column
  widened down to the plunger boss (`HANGER_SOLID`, in `fea/smooth.py` after fair(), the cap sweep stays
  cut), and the hangers print at 100 % infill (`HANGER_INFILL`; `fea/hanger_fe.py` then uses the wall
  modulus for the core).
- Budget with v8: side push 40 N 8.0 to 10.9 mm (hanger 0.9 to 1.1); hand 60 N 1.7 to 2.4 mm when the
  pins carry (hanger 0.2, was 2.2 to 2.9), 2.3 to 2.6 mm when the cap carries (the hanger has almost no
  part there).
- The window was a topology hole, not a keep-out: the cap legs and the spring pass outside it. A 2°
  fold sweep (cap open and shut) finds no contact with the hangers; `make check` passes. A closed
  hanger is also the finger guard of W20.
- Cost: 85 → 122 cm³ per hanger (v7 with the window skin); with 100 % infill about 76 → 151 g each, plate 4
  about 17 → 24 h (rough estimate). Infill alone (keep the window, `HANGER_SOLID = False`) costs about 40 % of that and
  gives three quarters of the gain.
- Only the hanger outline is regenerated: `fea/smooth.py` also rewrites the plate outline, which differs
  by about 40 mm² from the released one; that file was restored.

## Platform for the measured stick base (v9)
- The user measured the FarmStick base (top view, origin = base centre, N = stick forward = the cable side):
  8 rubber feet Ø10, 2 mm high, N/E/S/W on r 80, the diagonals on r 85; 2 threaded M6 inserts, about 15 mm deep,
  at (e, n) = (-25, 78.6) and (25, -78.6): 165 mm apart, 25 mm off the N-S line; mass 850 g. N points toward the
  table (world -X), E is world +Y (user confirmed both, and the foot height). `STICK_*`, `FEET_EN`, `stick_xy()`.
- The grip and the hand need 60 mm past the N foot at full N tilt (user, incl. 20 mm for the hand). With the stick
  centre at x 137.5 that zone reached x -7.5, into the table edge. `STICK_XC` = 153 puts it at x 8, 5 mm in front
  of the furthest bottom edge in `MOUNTS` (x 3). More is not possible: the platform is then 252 mm long
  (`PLAT_X` -10 to 242) on the 256 mm A1 bed. The zone is a side-view wedge (`n_tilt_zone()`: full reach from the
  grip top down to the fingers, then a line to the housing's N edge); `check.py` asserts that no part enters it
  and that its front stays 3 mm or more in front of every measured table edge. The hinge tube (x 28, z -148 to
  -122) is below the wedge: the grip turns about a point in the housing and moves little there.
- Support only the 8 feet and the 2 bolts (user); the FE sets the rest. The platform prints top face down, so it is
  a top-view truss of one depth: `fea/platform_topo.py` optimises one density per 3 mm column (SIMP, p 3, filter
  6.6 mm) in a 3D voxel model of the whole frame (both plates, the CAD x-brace, the fixed ribs, supports at P and K).
  The stick is a rigid body on its feet and bolts (RBE3 over their nodes; `frame3d.setup()` now loads every case
  this way, also the misuse cases). Objective: the operating cases LC2 to LC5 with the weight, plus LC6 and LC10
  scaled to 60 N. The side load LC4 and the corner misuse LC10 act to E and to W: the user has one mount on each
  side of the seat (identical parts), so each mount sees side pushes in both directions. A first run with the
  loads to E only gave an asymmetric truss (members to the W feet nearly gone); with both directions the truss is
  a nearly symmetric ring through all 8 feet. Fixed: a disc r 9 around each foot and bolt. `fea/platform_outline.py` thresholds the smoothed
  field at 0.25 (the optimum keeps thin grey members to the outer feet), adds the pads and the slab over the ribs,
  fairs it and asserts that every pad hangs on members of 6 mm or more.
- Runs (60 N hand at the grip, 3D frame, the old platform with the stick at 137.5: 1.45 mm):
  | Platform | Volume | Hand 60 N | Side 40 N | Misuse 300 N |
  |---|---|---|---|---|
  | full slab 15 mm, short ribs (x 58) | 685 cm³ | 2.25 mm | 4.1 | 17.8 |
  | full slab 15 mm, deep ribs to x 55, taper to x 120 | 685 cm³ | 1.56 | 4.0 | 11.8 |
  | truss 15 mm, 40 % infill | 200 cm³ | 3.2 to 3.5 | 10.7 to 11.7 | 31 to 34 |
  | truss 24 mm, 100 % infill, loads to E only | 320 cm³ (CAD 370 with ribs) | 1.62 to 1.73 | 4.4 to 4.7 | 12.6 to 13.3 |
  | **truss 24 mm, 100 % infill, loads to E and W (v9)** | 320 cm³ (CAD 369 with ribs) | **1.67 to 1.78** | **4.3 to 4.7** | **12.9 to 13.6** |
  The deep root matters most: the ribs to the plates' feet (`plat_rib_profile()`, `PLAT_RIB_X`) stay 44 mm deep
  back to x 55, as before. Depth beats width in a top-view truss (stiffness with the cube of the depth), and narrow
  members with a 40 % core lose half their stiffness, so the platform prints at 100 % infill (`PLAT_INFILL`;
  `frame3d.SOLID` gives it no soft core). A 24 mm platform reaches z -264 (the old one -258 at the front, ribs -284
  as before): the fold sweep finds no contact.
- Stick seat: foot pockets Ø11.5 × 1.5 (`FOOT_POCKET`): the base hangs `FOOT_SQUEEZE` = 0.5 mm above the platform on
  its feet, the two M6×16 DIN 912 from below close the gap (8.9 mm of thread in the 15 mm inserts). Heads and washers
  in Ø13 counterbores, 5 mm under the top. Pocket and counterbore floors are short bridges in the top-down print.
- Results (`fea/platform_verify.py` -> `platform_verify.json`, infill 250 / 400 MPa for the plates): grip 60 N hand
  1.78 / 1.67 mm, push 40 N 1.80 / 1.73, side 40 N 4.66 / 4.35 to E and 4.63 / 4.33 to W (was 6.96: the truss ties
  the plates' feet), misuse 13.6 / 12.9 (was 12.3), on a front corner 16.9 / 16.0 (E) and 16.4 / 15.5 (W). Platform
  stress at misuse 11.5 MPa cell maximum on the front edge, 15.5 MPa on a front corner (allowable 40). Stick bolt
  tension (rigid base tipping over its feet): 80 N at a 40 N side push, 264 N at 100 N on the grip top (both sides).
- The stick moved 15.5 mm forward and the frame is 54 g heavier (platform 459 g at 100 %; moving unit 1.20 kg): the
  forces in pins, bearings and axles rise 3 to 5 % (`hand_calcs.json`), e.g. plunger pin at misuse 409 -> 424 MPa.
  X-brace check (LC4, tilt free): no brace 10.8 mm, v5 brace 5.4, current brace 4.4 (was 14.1 / 8.1 / 7.0).
  Deflection budget: hand 60 N 2.0 to 2.7 mm (pins carry) and 2.6 to 2.9 mm (cap carries); side push 40 N 5.4 to
  7.2 mm (was 8.0 to 10.9).
- Build: the platform is one boolean per group of cuts (notches, rib holes, foot pockets, stick bolts); single cuts in
  a row, or one cutter for all, leave the spline solid invalid. The slab stops 1 mm in front of the ribs' rear face
  and the ribs reach 3 mm up into it, so no faces are coplanar.
- `print_plates.py`: plate 3 has a 2 mm border (the platform is 252 mm long), all other plates 6 mm.

## Screw holes after the first test prints (v9.1)
- Platform rib holes (`PL_HOLES`): the printed platform had none. The cutter group for the rib holes went
  into one boolean after the ribs were joined to the spline slab; OCC returned a valid solid without the
  holes, and no check looked at the platform's holes in 3D. Now the rib holes are cut from the slab and from
  the rib prisms before the union (`platform()`); the holes at z -254 sit in the slab, the holes at z -276 in
  the ribs, so no hole face meets the 3 mm overlap of the two. The M6 teardrop goes through each rib only (it
  used to run across the whole platform at mid depth, through truss members). Side plate and hanger are
  unchanged (the user's test fit was good).
- Desk bridge S5, S6: the anchor flange (rear face x -84) and its end gussets (|y| 35 to 40) were joined
  after the countersinks were cut, so they filled the seats of the front screws at (-86, ±32). The front pair
  moved to (-92, ±27): countersink 1.7 mm from the flange and from the gussets; the countersinks are cut
  after the flange. The triangle pockets stay 2 mm off the flange and the gussets (`ANCHOR_GUSSET*`), so no
  slivers are left between them. The front screw row is 6 mm closer to the rear row: front table screw
  tension at misuse 694 -> 729 N (`hand_calcs.json`); the anchor flange is the main path for that moment.
  The drilling template (sheet 2) follows `BRIDGE_SCREWS`: S5, S6 are new positions.
- Stick seat: the test fit showed the stick mounts well on its feet; the foot pockets are gone, the top is
  flat (user). The base stands on its 2 mm feet: the M6×16 DIN 912 now engage about 7.4 mm in the 15 mm
  inserts (was 8.9).
- E and W feet: the test fit shows them 15 mm to N of the E-W line (`FEET_EW_N`): now at stick (±80, 15),
  world (138, ±80). They sit on the existing truss outline (6 mm inside its edge), so the outline stays.
  `fea/platform_verify.py` with the new feet: grip 60 N hand 1.78 / 1.67 mm (same), side 40 N 4.57 / 4.27 to E,
  4.55 / 4.25 to W (was 4.66 / 4.35), misuse 13.7 / 13.0, front corner 16.8 / 15.9 (E), 16.2 / 15.4 (W);
  platform stress at most 15.5 MPa (front corner, E). Stick bolt tension 76 N at a 40 N side push (84 N to W),
  251 / 277 N at 100 N on the grip top (was 264 N both ways).
  Deflection budget (`fea/budget.py`): hand 60 N 2.0 to 2.7 mm (pins carry), 2.6 to 2.9 (cap carries), as
  before; side push 40 N 5.3 to 7.1 mm (was 5.4 to 7.2).
- `headcheck.py` (in `make check`): every screw and bolt as a 3D solid on `asm/*.stl`: head + washer + a
  straight key column free of material, shank hole open through every printed part, heads on the frame
  clear the fixed parts in the fold sweep (0 to 140°, head only: the x-brace heads are flush in their
  counterbores). It finds both faults above.

## Platform re-optimised for the measured feet (v9.2)

- The v9.1 outline was still the v9 optimum: its solid pads sat at the old E/W feet, the moved feet only
  landed on the ring (user). `fea/platform_topo.py 320 40` again with `FEET_EW_N` (35 iterations, then
  `RESUME=1` for the last 5; compliance 3753, change 0.035 at the end), then `platform_outline.py`.
- New layout: the ring through the 8 feet stays, plus a diagonal from the W rib (x 60, y -40) to the
  E foot and the S stick bolt (x 231, y 25); the stick's bolts sit point-symmetric, so the truss does too.
  The member from the SE foot to the E foot is grey in the field (density 0.06 to 0.4): at the old
  threshold 0.25 it ended as a stub, so `THR` is now 0.2 and the ring stays closed. Outline 156 cm²
  (was 144), slab 374 cm³; moving unit 1.23 kg (was 1.20, `mass_props.json`).
- `fea/platform_verify.py`, infill 250 / 400 MPa: grip 60 N hand 1.73 / 1.62 mm (was 1.78 / 1.67), side 40 N
  4.47 / 4.17 to E and 4.45 / 4.16 to W (was 4.57 / 4.27), misuse 13.1 / 12.4, front corner 15.5 / 14.6 (E),
  16.1 / 15.2 (W). Platform stress at most 15.4 MPa (front corner, W).
  Deflection budget: hand 60 N 1.9 to 2.7 mm (pins carry), 2.5 to 2.8 (cap carries); side push 40 N 5.2 to
  6.9 mm (was 5.3 to 7.1). 2D plate FE (`make fea`) within 3 % of before.
- X-brace bolts: `frame3d.bond_forces()` sums the brace's element forces on the bonded discs (the moment
  a bonded disc carries is left out). Worst bolt: 49 N tension, 37 N shear at a 40 N side push; 128 / 92 N
  at 100 N on the grip top (misuse at most 80 / 91 N). In `platform_verify.json`.
- Counterbore floors under M6 heads (`hand_calcs.py`, user question): the washer bears on the ring between
  the hole and its OD (80 mm²). Stick bolt, 5 mm floor: 3.5 MPa at 277 N, punching shear 1.5 MPa. X-brace,
  3.9 mm floor in the plate: 1.6 MPa from the tension, 3.9 MPa from the shear on the shank (6 × 3.9 mm).
  Both about 10× below 40 MPa. The limit is the preload: README's 2 to 3 N·m give about 1.7 to 2.5 kN,
  21 to 31 MPa on the ring; a full M6 torque (10 N·m) would crush any PLA floor. The rib's two-diameter
  hole holds the insert, not a head: its 1.2 mm floor carries no load.
