# Fold-away FarmStick mount

A 3D-printable under-desk mount for the Thrustmaster SimTask FarmStick that clips over the table edge
in use and folds 140° back under the desk. 608ZZ bearings at the joints, topology-optimised truss
side plates, M3 + M6 hardware, plus M8 axles at the two bearing joints. One mount per stick; print everything twice for two.

- **Interactive 3D page** (hover parts, fold demo, assembly animation, analysis, plates, drawings):
  https://dennisklein.github.io/farmstick-table-mount/ (English; German: `?lang=de`)
- **Ready to print:** `release/stl/` (oriented), `release/plates/*.3mf` (A1 layouts),
  `release/drawings/FarmStick_mount_drawings.pdf` (incl. a 1:1 drilling template)

## Table it's designed for
Tabletop 40 mm. Front plank 48 mm behind the edge, 70 mm high, 26 mm thick.
The side plate and hanger outlines are optimised shapes for this table only. For another table,
changing `TOP_T`, `PLANK_*` in `foldmount.py` is not enough: `make check` stops because the values
differ from `outline_table.json`. New outlines come from `make fea-topo`, but the FE scripts still hold
numbers for this table (`fea/topopt.py`, `fea/hanger_opt.py`, `fea/smooth.py`): adapt those first.

## Print (Bambu Lab A1)
Extrudr PLA NX2, 5 walls, 5 top/bottom layers, 40 % gyroid, 0.2 mm. TPU: Extrudr Flex Medium (98A) for
`tpu_bushing`, `upstop`, `lug_pad` and the pads. The pad differs per mount (its land follows the table edge):
plate 9 has `tpu_pad_R` (right mount) and `tpu_pad_L` (left mount); print plate 9 once, every other plate twice. No supports. The platform is 252 mm long on the 256 mm bed: no brim, glue stick on the plate.
Print the two hangers and the platform at 100 % infill (`HANGER_INFILL`, `PLAT_INFILL`): their members are narrow, and a 40 % core would halve their stiffness.
Print the two pivot tubes on their own plate (plate 7) with a 5 mm brim. The fit coupon is on plate 8.
About 75 h and 1.6 kg PLA per mount (rough estimate).
Keep the mount below about 45 °C (no direct sun, not near a radiator): PLA loses its press fits and bolt preload first.

### Test print first
Do not start with the 140 h for two mounts. Print in steps:
1. `fit_coupon` (about 2 h). Each fit is there three times: 1 dot = one step smaller than the CAD value,
   2 dots = the CAD value, 3 dots = one step larger. Rows, from the top: 608 pocket (`BRG_FIT`, step 0.1),
   M6 insert and M3 insert (`INS6_D` step 0.15, `INS3_D` step 0.1), bushing seat and pin hole (step 0.1),
   M8 axle hole (step 0.2). Press in a 608, melt in one insert of each size, push in a pin, a printed bushing and an M8 rod.
   Set the values that fit best at the top of `foldmount.py` and run `make release`.
   Done for the 608 pocket, both inserts, the pin hole and the M8 axle hole; the bushing seat is not tested yet.
2. One side plate, one hanger, one plunger set: check the bearing fit, the pin and the park position.
3. The rest. The platform fits the measured stick base (8 feet, 2 M6 inserts, see below).

## Hardware per mount
| Item | Qty | Where | Buy (amazon.de) |
|---|---|---|---|
| 608ZZ bearing | 4 | side plates | [IBB 608ZZ ×20](https://www.amazon.de/dp/B0CFFBVNVM) |
| M8 threaded rod 8.8, 165 mm | 1 | pivot axle | [M8×1000 rod 8.8](https://www.amazon.de/dp/B07X4KKG3V) |
| M8 threaded rod 8.8, 160 mm | 1 | cap hinge axle | [M8×1000 rod 8.8](https://www.amazon.de/dp/B07X4KKG3V) |
| M8 nyloc + M8 washer (DIN 125) | 4 + 4 | both ends of both axles | [M8 nyloc ×100](https://www.amazon.de/dp/B07FY7YVDN) · [M8 washers ×100](https://www.amazon.de/dp/B00BMNED5M) |
| **Steel shim DIN 988, 8 × 14 × 0.8 mm** | 4 | between each 608 inner race and the hanger / cap leg (replaces the printed race spacer) | [DIN 988 shims, pick 8 × 14 × 0.8](https://www.amazon.de/dp/B06WP9SWPY) |
| M6×12 socket head (ISO 4762) | 4 | side plates to x-brace (into M6 inserts in the brace flanges; head + washer sit in the plate counterbores) | [M6 8.8 assortment](https://www.amazon.de/dp/B085HY74CF) |
| M6×20 | 6 | platform to side plates (into M6 inserts in the ribs) | [M6 8.8 assortment](https://www.amazon.de/dp/B085HY74CF) |
| M6×25 | 4 | bridge cheeks to hangers (into M6 inserts in the hangers) | [M6 8.8 assortment](https://www.amazon.de/dp/B085HY74CF) |
| **M6 washer DIN 125 (6.4 × 12 × 1.6)** | 14 | under every M6 socket head: x-brace 4, platform 6, bridge bolts 4 | [M6 washers A2 ×100](https://www.amazon.de/dp/B07NWWKGYK) |
| **M6 short heat-set insert, CNC Kitchen "M6 Short Threaded Inserts, M6×6.8" (art. no. TC-M6x6.8)** | 14 | hangers 4, platform ribs 6, x-brace 4. Two packs of 20 cover two mounts | [3DJake](https://www.3djake.com/cnc-kitchen/m6-short-threaded-inserts) |
| M6 threaded rod A2, 70 mm + 4 M6 nuts (DIN 934) each | 2 | plunger pins: 2 nuts as the collar, 2 clamp the knob | M6×150 A2 rod (bought); [M6×1000 rod 8.8](https://www.amazon.de/dp/B002ZMV0JQ) is stronger |
| M6×30 countersunk + M6×15 wood insert | 6 | desk bridge to tabletop | [M6 DIN 7991 8.8](https://www.amazon.de/dp/B00ITRUQZU) · [M6 wood inserts](https://www.amazon.de/dp/B0C5X7BM2W) |
| M6×25 socket head + DIN 125 washer + M6×15 wood insert | 2 | desk bridge flange to the back of the plank (recommended; needed if the tabletop is chipboard or hollow) | as above |
| M6×16 socket head (DIN 912) + DIN 125 washer | 2 | joystick to platform, from below into the stick's threaded inserts (about 9 mm of thread engaged; the inserts are 15 mm deep) | [M6 8.8 assortment](https://www.amazon.de/dp/B085HY74CF) |
| **M3 standard heat-set insert, CNC Kitchen "Threaded Inserts M3 Standard, M3 x 5.7" (art. no. TC-M3x5.7, 100 pcs)** | 12 | cap bridge 4, hangers 4, side plates 2, cap legs 2. One pack covers 8 mounts | [3DJake](https://www.3djake.com/cnc-kitchen/threaded-inserts-m3-standard) |
| M3×12 / M3×8 / M3×25 | 6 / 4 / 2 | cap bridge + cap spools / plunger housings / plate spools | [M3 screw assortment](https://www.amazon.de/dp/B07FXGBGJC) |
| Extension spring 1.0 × 8 × 35 mm (music wire, max 2.5 kg) | 4 | cap: two hooked together per side | [Extension springs 1×8×35](https://www.amazon.de/dp/B0DTF8H77M) |
| Compression spring 0.8 × 10 × 20 (ID ≥ 6.5, OD ≤ 12, solid ≤ 9 mm) | 2 | plungers | [Compression springs 0.8×10×20](https://www.amazon.de/dp/B0CNQ4FFP8) |

Steel grade: 8.8 has the largest margin. A2 stainless also works: the analysis in `fea/hand_calcs.py` gives the margins for A2-50 and A2-70 (threaded rod often has no class mark). With A2-50 rod, a plunger pin can bend at the 300 N misuse load if the cap hook does not carry.

Shopping notes (links are plain amazon.de product pages, checked by search only, so confirm size, stock and price on the page):
- One 1 m M8 rod (8.8) gives the pivot axle (165 mm) and the cap-hinge axle (160 mm) for two mounts. The M8 rod fits the 608 bore directly. One M6×150 rod gives two plunger pins (70 mm each). Cut with a hacksaw and deburr the ends. Grind the pin tip round and file the last 8 mm of thread smooth: it slides in the plate and the TPU bushing. The pins are A2 stainless: fine in normal use (about 70 MPa), but a 300 N lean on the platform can bend a pin (about 400 MPa; A2-70 yields at 450, A2-50 at 210). If a pin bends, cut a new one, or use 8.8 rod.
- M6×12, M6×20 and M6×25: pick those lengths in the 8.8 assortment (A2-70 stainless also works for these frame bolts). Put a washer under every head.
- Stainless M8 rod (A2) also works for the axles if it is A2-70: the pivot axle then has a 2.5× margin at the 300 N misuse case (8.8: 3.6×). Unmarked A2 rod can be as weak as A2-50 (1.2×).
- Axle ends: nylocs, or two plain M8 nuts jammed against each other. The race shims must be steel (not printed): the axle nut force goes through them.
- Springs: choose the listed variant (wire × OD × length in mm) and compare with the sizes above. Test-fit one before you buy more.
- Heat-set inserts are not on Amazon. Buy them from CNC Kitchen.
- Filament: [Extrudr PLA NX2 matte](https://www.amazon.de/dp/B0741C6L41) (about 1.5 kg per mount) and TPU (Extrudr Flex Medium 98A, about 20 g per mount; [eSUN TPU 95A](https://www.amazon.de/dp/B07PM2PS12) also works).

## Assembly
The axle stacks (inner spacer, tube, inner spacer) go between the plates before the frame is bolted:
a 26 mm tube does not pass through a plate.

1. Side plates: M3 insert at the spring spot. Press the 608s into the pockets from the outer face (push on the outer ring only, e.g. with a 22 mm socket in a vise). Press the TPU bushing into the in-use plunger hole.
2. Inserts: an M6×6.8 insert flush into each of the 6 platform rib holes and the 4 x-brace flange holes, always from the face that touches the plate.
3. Frame: lay the right plate outer face down. Push the two M8 rods through its bearings as guides. On each rod: inner spacer (5.8 mm), tube, inner spacer. Put the left plate on over both rods. Slide the x-brace and the platform in between the plates and bolt them (x-brace 4× M6×12, platform 6× M6×20, a washer under each head). The bolts pull the plates onto the brace and the ribs; the spacer stack then fills the gap between the inner races exactly. Pull the rods out: the stacks stay trapped between the bearings.
4. Cap: drill the axle holes of the cap legs (printed 8.1) to 8.0 mm. Inserts in the bridge ends and cap legs. Push each leg onto a bridge end (the V key on the leg goes into the groove), then M3×12. Push the TPU pad into its dovetail pocket (+ glue).
   Glue a `lug_pad` on the bottom face of each cap leg's stop lug (the lug that reaches in over the side plate).
5. Cap hinge: hold the cap over the hinge, push the 160 mm rod through cap leg, steel shim, the hinge stack, steel shim, cap leg; washer + nyloc on each end.
6. Spools (M3) and springs: on each side, hook two springs together and hook the chain onto the cap-leg spool
   and the side-plate spool. The cap closes with about 7 N of spring force per side.
7. Hangers: drill the pin guide (printed 6.1) and the axle hole (printed 8.1) to 6.0 and 8.0 mm.
   M3 inserts, M6×6.8 insert in each bridge-bolt hole (inner face). Push the 165 mm rod through hanger, steel shim, the pivot stack, steel shim, hanger; washer + nyloc on each end.
   Plungers: on each 70 mm pin, jam two M6 nuts so that 18.8 mm of rod sticks out below them (the tip end).
   Put the spring on the long end and push the pin through the housing from the flange side. Screw the housing
   to the hanger with 2× M3×8, the pin through the guide. The pin then sticks out 6.8 mm from the hanger's inner face.
   Thread an M6 nut onto the outer end, slide the knob on (nut in the underside pocket, slots over the lugs),
   and thread a second nut into the top recess. Set the knob just clear of the housing end (about 0.5 mm,
   a sheet of paper folded twice) and tighten the top nut.
   Drill the folded plunger hole in the side plates to 6.0 mm.
8. Axle nuts: tighten each pair until the axial play is gone, then 1/8 turn more. Do not tighten them to a torque: the drag of a nyloc alone can be 6 N·m.
9. Desk bridge: against the plank, centred on the stick; drill with sheet 2 (1:1), wood inserts, 6× M6.
   Make one test hole first to see the core of the tabletop. Screw M6×15 wood inserts into the back of the plank
   at A1 and A2 (sheet 2) and bolt the bridge's front flange to them with 2× M6×25 and washers.
10. Lift the unit between the bridge cheeks, close the cap over the edge, bolt each hanger through its cheek (2× M6×25 + washer into the M6 inserts).
11. Deploy stop: put double-sided tape on the top of each `upstop` bumper. Set a bumper on the top edge of each
    side plate, below the plank, with its front end 1 mm behind the front face of the plank. Pull the knobs and push the stick up until the bumpers
    press on the plank. Then the frame stops 2° past the in-use position and the pins drop in.
12. Stick onto the platform: set its 8 rubber feet into the pockets, cable side (N) toward the table. Bolt it with
    2× M6×16 and washers from below into the stick's threaded inserts. The base hangs 0.5 mm above the platform on its feet;
    the bolts close that gap. Run the USB cable from the stick's table side back between the side plates and press it
    into the clip on the pivot tube. The cable passes the pivot on its axis, so folding does not pull on it.

Tightening torques (PLA creeps, so a joint loses preload over time):
- M3 into inserts: 0.3 to 0.4 N·m (a 2.5 mm key, light finger force on the long arm).
- M6 into inserts, with a washer: 2 to 3 N·m (a 5 mm key, about 25 to 30 N on the end of the long arm).
- Tighten all M6 bolts again after 1 day and after 2 weeks.

## Before you drill: leg room and table
- In use, the platform's lowest point (its two ribs) is 284 mm below the tabletop: 436 to 496 mm above the floor for desks 720 to 780 mm high.
  This is below the top of your thighs. Put each mount beside your legs, not above them: about 700 mm between the two stick centres.
- Folded, the stick hangs back under the desk, 364 mm below the tabletop underside, from 188 to 435 mm behind the table edge.
  This is in the knee zone. Check the knee room at both mount positions.
- Make a cardboard mock-up of the platform (252 × 184 mm, 264 mm below the tabletop) and sit at the desk with it before you drill.
- The front edge is a live edge. Measured from the plank's front face along each mount (`MOUNTS` in `foldmount.py`):
  right mount bottom edge 48 to 51 mm, top edge 4 to 10 mm shorter; left mount bottom edge 41 to 47 mm, top edge
  8 to 10 mm shorter. Only the TPU pad follows the edge: its land sits on flat wood behind the round-over of the top
  edge where it is furthest back, so each mount has its own pad (`tpu_pad_R`, `tpu_pad_L`). `make check` checks both
  mounts over these ranges.
- The cap is a hook: it holds by friction under the pad's land. With the top edge 10 mm back it needs a friction
  coefficient of 0.21 to 0.24 at the right mount and 0.27 to 0.30 at the left mount, where the top edge sits up to
  17 mm further back (`make check` prints it). If you can, put the left mount where its top edge sits furthest forward. Test your table: put the
  printed pad, land down, with a weight on a loose board of the same wood (or on the tabletop with the desk tilted), and tilt it until it slides.
  It must hold to at least 17° (0.3). If it slides earlier (wax or oil finish), keep both plunger pins in when you use the stick.
- The stick base is measured (`STICK_*` in `foldmount.py`): 8 rubber feet Ø10, 2 mm high (N/E/S/W on r 80 mm, the diagonals on
  r 85 mm), 2 threaded M6 inserts 165 mm apart (25 mm each side of the N-S line), 850 g. N is the cable side, toward the table.
  At full N tilt the grip and the hand need 60 mm past the N foot: the stick centre sits 153 mm in front of the table's bottom
  edge, so that zone stays 5 mm in front of the edge (`make check` checks it).

## Use
Each plunger has a park position: pull the knob and turn it a quarter turn. It then rests on two lugs and
the pin stays out. Turn it back and the pin springs in, or rests on the side plate until it finds its hole.
With both pins out, only the cap hook holds the stick, and a light push on the cap (5 to 17 N) releases it.
The stick then swings like a pendulum (1.9 kg) and comes to rest at about 75°. So hold the grip whenever
both pins are parked. Two hands are enough for every step below.

Fold:
1. Park one plunger. The other pin still holds the stick.
2. Hold the grip with one hand. Park the second plunger with the other hand. Your hand now holds the stick.
3. Lift the cap with the free hand (it stops at 30°) and let the stick swing down slowly.
   Release the cap when it is clear of the table edge (after about 25° of the swing).
4. Let the stick come to rest at about 75°. Turn both knobs back: the pins now rest on the side plates.
5. Push the stick back until both pins click in at 140°.

Deploy:
1. Park one plunger. Hold the grip with one hand and park the second plunger with the other.
   Let the stick swing down to its rest at about 75°.
2. Turn both knobs back: the pins rest on the side plates.
3. Swing the stick up and forward. The table edge pushes the cap open about 10°, the cap snaps over,
   and both pins click into the in-use holes.

Do not let the stick swing free: it releases about 2.5 J and passes through the knee zone.

## Rebuild / edit
```bash
pip install -r requirements.txt
make release
```
See `CLAUDE.md` for the file map and the verification steps, and `DESIGN_LOG.md` for the reasoning.
