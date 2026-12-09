# Fold-away FarmStick mount

A 3D-printable under-desk mount for the Thrustmaster SimTask FarmStick that clips over the table edge
in use and folds 140° back under the desk. 608ZZ bearings at the joints, topology-optimised truss
side plates, M3 + M6 hardware only. One mount per stick; print everything twice for two.

- **Interactive 3D page** (hover parts, fold demo, assembly animation, analysis, plates, drawings):
  https://dennisklein.github.io/farmstick-table-mount/ (English; German: `?lang=de`)
- **Ready to print:** `release/stl/` (oriented), `release/plates/*.3mf` (A1 layouts),
  `release/drawings/FarmStick_mount_drawings.pdf` (incl. a 1:1 drilling template)

## Table it's designed for
Tabletop 40 mm. Front plank 48 mm behind the edge, 70 mm high, 26 mm thick.
Change `TOP_T`, `PLANK_*` at the top of `foldmount.py`, then `make release`.

## Print (Bambu Lab A1)
Extrudr PLA NX2, 5 walls, 5 top/bottom layers, 40 % gyroid, 0.2 mm. TPU 95A for `tpu_pad` and `tpu_bushing`.
No supports. Print one side plate first and test the 608 press fit (`BRG_FIT`).
About 61 h and 1.3 kg PLA per mount (rough estimate).

## Hardware per mount
| Item | Qty | Where |
|---|---|---|
| 608ZZ bearing | 4 | side plates |
| M6 rod 160 mm or M6×160 | 1 | pivot |
| M6×150 | 1 | cap hinge |
| M6 nyloc + washers | 2 + 4 | pivot, hinge |
| M6×25 + nut | 4 | x-brace (nuts captive in the flanges) |
| M6×20 | 4 | platform to side plates (into M6 inserts in the ribs) |
| M6×25 | 4 | bridge cheeks to hangers (into M6 inserts in the hangers) |
| M6×50 full thread + 2 nuts | 2 | plunger pins |
| M6×30 countersunk + M6 wood insert | 6 | desk bridge to tabletop |
| M6 countersunk | 2 | joystick (length after measuring) |
| **M6 short heat-set insert, [CNC Kitchen](https://www.3djake.com/cnc-kitchen/m6-short-threaded-inserts) "M6 Short Threaded Inserts, M6×6.8" (art. no. TC-M6x6.8)** | 8 | hangers 4, platform ribs 4. One pack of 20 covers two mounts |
| M3 heat-set insert | 12 | cap bridge 4, hangers 4, side plates 2, cap legs 2 |
| M3×12 / M3×8 / M3×25 | 6 / 4 / 2 | cap bridge + cap spools / plunger housings / plate spools |
| Extension spring ~35 mm, OD ≤ 9, to ≥ 60 mm | 2 | cap |
| Compression spring ID ≥ 6.5, OD ≤ 12, ~22 mm | 2 | plungers |

Use 8.8 steel bolts (not A2 stainless).

## Assembly
1. Side plates: M3 insert at the spring spot, press in the 608s, press the TPU bushing into the in-use plunger hole.
2. Platform ribs: press an M6×6.8 insert into each of the 4 holes from the rib's inner face. X-brace and platform between the plates (X-brace M6×25 + captive nuts, platform M6×20 into the inserts).
3. Cap: inserts in the bridge ends and cap legs, legs to bridge (M3×12), TPU pad flange in under the lip (+ glue).
4. Cap hinge: M6×150 through cap leg, race spacer, bearing, inner spacer, tube, and the same out the other side.
5. Spools (M3) and springs.
6. Hangers: M3 inserts, M6×6.8 insert in each bridge-bolt hole (inner face), pivot stack on the M6 rod, plungers (M6×50 + knob, spring, two jammed nuts; housing M3×8).
   Set the collar so the pin sticks out about 7 mm from the hanger's inner face. Drill the folded plunger hole to 6.0 mm.
7. Desk bridge: against the plank, centred on the stick; drill with sheet 2 (1:1), wood inserts, 6× M6.
8. Lift the unit between the bridge cheeks, close the cap over the edge, bolt each hanger through its cheek (2× M6×25 into the M6 inserts).
9. Stick onto the platform.

## Use
Fold: pull both plunger knobs, lift the cap (stops at 30°), swing the stick down and back, release the knobs:
they click in at 140°. Deploy: pull the knobs, swing up; the cap rides over the edge and snaps on.

## Rebuild / edit
```bash
pip install -r requirements.txt
make release
```
See `CLAUDE.md` for the file map and the verification steps, and `DESIGN_LOG.md` for the reasoning.
