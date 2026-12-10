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
Extrudr PLA NX2, 5 walls, 5 top/bottom layers, 40 % gyroid, 0.2 mm. TPU 95A for `tpu_pad` and `tpu_bushing`.
Print the two pivot tubes on their own plate (plate 7) with a 5 mm brim.
No supports. Print one side plate first and test the 608 press fit (`BRG_FIT`).
About 61 h and 1.3 kg PLA per mount (rough estimate).

## Hardware per mount
| Item | Qty | Where | Buy (amazon.de) |
|---|---|---|---|
| 608ZZ bearing | 4 | side plates | [IBB 608ZZ ×20](https://www.amazon.de/dp/B0CFFBVNVM) |
| M8 threaded rod 8.8, 165 mm | 1 | pivot axle | [M8×1000 rod 8.8](https://www.amazon.de/dp/B07X4KKG3V) |
| M8 threaded rod 8.8, 160 mm | 1 | cap hinge axle | [M8×1000 rod 8.8](https://www.amazon.de/dp/B07X4KKG3V) |
| M8 nyloc + washers | 2 + 4 | pivot, hinge | [M8 nyloc ×100](https://www.amazon.de/dp/B07FY7YVDN) · [M8 washers ×100](https://www.amazon.de/dp/B00BMNED5M) |
| M6×12 socket head (ISO 4762) | 4 | side plates to x-brace (into M6 inserts in the brace flanges; heads sit flush in the plate counterbores) | [M6 8.8 assortment](https://www.amazon.de/dp/B085HY74CF) |
| M6×20 | 4 | platform to side plates (into M6 inserts in the ribs) | [M6 8.8 assortment](https://www.amazon.de/dp/B085HY74CF) |
| M6×25 | 4 | bridge cheeks to hangers (into M6 inserts in the hangers) | [M6 8.8 assortment](https://www.amazon.de/dp/B085HY74CF) |
| **M6 short heat-set insert, CNC Kitchen "M6 Short Threaded Inserts, M6×6.8" (art. no. TC-M6x6.8)** | 12 | hangers 4, platform ribs 4, x-brace 4. Two packs of 20 cover two mounts | [3DJake](https://www.3djake.com/cnc-kitchen/m6-short-threaded-inserts) |
| M6×50 full thread + 2 nuts | 2 | plunger pins | [M6×1000 rod 8.8](https://www.amazon.de/dp/B002ZMV0JQ) |
| M6×30 countersunk + M6 wood insert | 6 | desk bridge to tabletop | [M6 DIN 7991 8.8](https://www.amazon.de/dp/B00ITRUQZU) · [M6 wood inserts](https://www.amazon.de/dp/B0C5X7BM2W) |
| M6 countersunk | 2 | joystick (length after measuring) | [M6 DIN 7991 8.8](https://www.amazon.de/dp/B00ITRUQZU) |
| **M3 standard heat-set insert, CNC Kitchen "Threaded Inserts M3 Standard, M3 x 5.7" (art. no. TC-M3x5.7, 100 pcs)** | 12 | cap bridge 4, hangers 4, side plates 2, cap legs 2. One pack covers 8 mounts | [3DJake](https://www.3djake.com/cnc-kitchen/threaded-inserts-m3-standard) |
| M3×12 / M3×8 / M3×25 | 6 / 4 / 2 | cap bridge + cap spools / plunger housings / plate spools | [M3 screw assortment](https://www.amazon.de/dp/B07FXGBGJC) |
| Extension spring ~35 mm, OD ≤ 9, to ≥ 60 mm | 2 | cap | [Extension springs 1×8×35](https://www.amazon.de/dp/B0DTF8H77M) |
| Compression spring ID ≥ 6.5, OD ≤ 12, ~22 mm | 2 | plungers | [Compression springs 0.8×10×20](https://www.amazon.de/dp/B0CNQ4FFP8) |

Use 8.8 steel bolts (not A2 stainless).

Shopping notes (links are plain amazon.de product pages, checked by search only, so confirm size, stock and price on the page):
- One 1 m M8 rod (8.8) gives the pivot axle (165 mm) and the cap-hinge axle (160 mm) for two mounts. The M8 rod fits the 608 bore directly. One 1 m M6 rod gives the plunger pins (50 mm each). Cut with a hacksaw and deburr the ends.
- M6×12, M6×20 and M6×25: pick those lengths in the 8.8 assortment. Nuts and washers are in the box.
- Springs: choose the listed variant (wire × OD × length in mm) and compare with the sizes above. Test-fit one before you buy more.
- Heat-set inserts are not on Amazon. Buy them from CNC Kitchen.
- Filament: [Extrudr PLA NX2 matte](https://www.amazon.de/dp/B0741C6L41) (about 1.3 kg per mount) and [eSUN TPU 95A](https://www.amazon.de/dp/B07PM2PS12).

## Assembly
1. Side plates: M3 insert at the spring spot, press in the 608s, press the TPU bushing into the in-use plunger hole.
2. Platform ribs: press an M6×6.8 insert into each of the 4 holes from the rib's inner face. X-brace flanges: press an M6×6.8 insert flush into each of the 4 holes from the face that touches the plate. X-brace and platform between the plates (x-brace M6×12 from the outside, heads in the counterbores; platform M6×20 into the inserts).
3. Cap: inserts in the bridge ends and cap legs, legs to bridge (M3×12), TPU pad flange in under the lip (+ glue).
4. Cap hinge: 160 mm M8 rod through cap leg, race spacer, bearing, inner spacer, tube, and the same out the other side; nyloc + washer on each end.
5. Spools (M3) and springs.
6. Hangers: M3 inserts, M6×6.8 insert in each bridge-bolt hole (inner face), pivot stack on the 165 mm M8 rod, plungers (M6×50 + knob, spring, two jammed nuts; housing M3×8).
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
