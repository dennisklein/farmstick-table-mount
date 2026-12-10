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
- Hinged cap + spring: the table reaction tends to **open** a hinged cap, so it can't carry load by itself;
  the spring only gives preload. The frame angle is set by the plunger.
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
- The x-brace keeps its captive nuts: its flanges follow the plate outline, and hole XB0 is only 3.8 mm from the edge (6.8 mm for XB1), under the 7.35 mm needed (4.05 + 3.3).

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
  frame, and a push of 8-20 N on the cap releases it (FE analysis PR), so the sequence keeps a hand on the grip. The pin track on the plate is continuous from the in-use hole to the folded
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
