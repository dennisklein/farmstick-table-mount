# FarmStick fold-away mount: project guide for Claude

A 3D-printable, fold-away under-desk mount for two Thrustmaster SimTask FarmStick joysticks
(one mount per stick, identical). Parametric CAD in CadQuery (Python), checked by scripts,
printed on a Bambu Lab A1. This file is the context to read first; `DESIGN_LOG.md`
records why things are the way they are (read it before changing the mechanism).

## The user and their setup (requirements, keep them)

- Table: tabletop 40 mm thick. A front plank (apron) sits 48 mm behind the front edge,
  70 mm high below the top, 26 mm thick. All mounting must be behind the plank.
  The front edge is a live (natural) edge, measured per mount (`MOUNTS`): right mount bottom edge 48-51 mm from the
  plank, top 4-10 mm shorter; left mount bottom 41-47 mm, top 8-10 mm shorter. The model shows the right mount
  (`EDGE_TOP_X`, `EDGE_BOT_X`); only the TPU pad differs per mount (`tpu_pad(mount=)`, plate 9).
- The cap hook is the main load path in use (the user's choice); the plunger pins are the backup.
- Joystick: Thrustmaster SimTask FarmStick, 230 H × 190 W × 185 D mm, 850 g (weighed). Base measured by the user
  (`STICK_*`, `FEET_EN` in `foldmount.py`; stick frame: N = stick forward = cable side = toward the table = world -X,
  E = world +Y): 8 rubber feet Ø10 × 2 high, N/S on r 80, E/W 80 out and 15 to N (`FEET_EW_N`), diagonals on r 85, on a flat platform top; 2 threaded M6 inserts (15 mm deep)
  165 mm apart, 25 mm off the N-S line (N insert to the W). Full N tilt needs 60 mm past the N foot (incl. the hand):
  `n_tilt_zone()`, checked in `check.py`. The platform supports only the feet and the 2 bolts; the rest comes from the FE.
- Behaviour: stick sits **low** (grip top about level with the tabletop), in front of the
  table edge. A cap clips over the table edge when in use. Folds back under the desk.
  Folded state must be held. Cap has end stops and a spring that holds it clipped.
  Plungers have a park position (pull the knob, turn 90°); with both pins out the stick hangs at about 75°.
  Fold and deploy must work with two hands (sequence in the README, Use).
- Load path (user decision): the **cap hook is the designed load path** for downward loads, the plunger pins are the backup. The pad pressure must sit near the table's front edge (`fea/cap_path.py` gives the friction the hook needs from the CAD sections; keep it below about 0.25, TPU on wood has 0.4 to 0.8).
- Printer: Bambu Lab A1 (256 × 256 × 256 mm). Material: Extrudr PLA NX2 matte
  (E about 2.6 GPa, tensile 47 MPa on the datasheet). TPU: Extrudr Flex Medium (98A) for the grip pad, bushings and bumpers.
- Hardware: **M3 (they own an assortment with heat-set inserts) and M6**, plus **M8 threaded rod as the pivot and cap-hinge axles** (fits the 608 bore directly, `BOLT8`; the user approved this exception). The rods they bought are A2 stainless without a class mark (M8×200, M6×150 for the plunger pins): the analysis gives margins for A2-50 and A2-70 (`fea/materials.py`). M3 inserts are CNC Kitchen M3×5.7 standard (hole D2 4.1 from the coupon, depth 6.7, min. wall 1.6, `INS3_*`). M6 joints in printed parts use CNC Kitchen M6×6.8 short heat-set inserts (hole D2 8.1, min. wall 3.3, `INS6_*`), including the x-brace flanges (M6×12 from outside, heads flush in plate counterbores `XB_CB`).
  Joints use 608ZZ bearings (they have a stock). Race spacers are steel shims DIN 988 8×14×0.8 (`RING_T`); a DIN 125 washer goes under every M6 head (`WASHER6`). Springs, shims and washers are the other purchases.
- They like: triangle/truss look, chamfers, parts that look designed, easy assembly
  (the moving unit is built on the bench and lifted onto a desk bridge).
- Communication: they read on a phone; keep answers short, show visuals.

## Files

| File | What it does |
|---|---|
| `foldmount.py` | All parametric geometry. Dimensions at the top. World frame: X forward (toward the user), Y sideways, Z up; origin = at tabletop height, 48 mm in front of the plank (the bottom front edge), centred on the mount. `build_all()` returns the assembly (deployed). |
| `plate_profile.json`, `hanger_profile.json` | Outlines of the topology-optimised side plate and hanger (post-processed: stop pads, clearance cuts). Read by `side_plate()` and `hanger()`. The hanger is solid since v8 (`HANGER_SOLID`, window closed in `fea/smooth.py`) and prints at 100 % infill (`HANGER_INFILL`). Made for the table in `outline_table.json`; `holecheck.py` stops if `foldmount.py` has another table. |
| `platform_profile.json` | Top-view outline of the platform truss (world x, y), from `fea/platform_topo.py` + `fea/platform_outline.py`; read by `platform()` and `fea/frame3d.py`. |
| `xbrace_profile.json` | X-brace outlines (web in top view, flange in side view) in the brace's local frame, with its tilted top plane. From `fea/brace_outline.py`; read by `xbrace()`. |
| `holecheck.py` | Every side-plate hole vs every other hole, the outline and the windows (≥ 2.5 mm wall); wall around every M3 and M6 insert (hangers, platform ribs, x-brace flanges, ...). Run by `make check`. |
| `headcheck.py` | 3D check of every screw and bolt on `asm/*.stl`: head + washer + straight key access free of material, shank hole open through every printed part (finds holes a boolean lost), heads on the frame clear the fixed parts in the fold sweep. Run by `make check` after `check.py`. New fasteners go into its `fasteners()`. |
| `capcheck.py` | Cap and deploy stop in 2D (fast): cap rest angle, contact point and the friction the hook needs for tabletops 38.5-41 mm and the live edge ±3 mm, spring chain length/force/torque over the cap travel, deploy-stop angle. Exits 1 on a broken limit. Run by `make check`. |
| `check.py` | Mechanism check: fold sweep 0–140° with cap open (knobs and pins parked), cap travel, end stops, snap-over on deploy, pins engaged at 0° and 140°, spring lengths. Also exports `asm/*.stl` (assembly pose) used by the other scripts. |
| `export.py` | Print-oriented STLs in `out/stl/` (+ STEP assembly in `out/`). Reports bed fit. |
| `print_plates.py` | Packs STLs onto A1 plates, flags overhangs > 50°, estimates mass/time, writes `out/plates/*.png|.3mf|plates.json`. |
| `drawings.py` | Six-sheet A4 drawing set (PDF + PNGs) in `out/drawings/`, incl. a 1:1 drilling template. |
| `update_viewer.py` | Packs `asm/*.stl` + plate/drawing PNGs into `viewer/` and patches the page text. |
| `viewer/index.html` | The interactive 3D page (three.js r128 from cdnjs). Published to GitHub Pages by `.github/workflows/pages.yml`: https://dennisklein.github.io/farmstick-table-mount/ |
| `fea/` | Load cases (`loads.py`), 2D plane-stress FE (`fe2d.py`), SIMP topology optimisation (`topopt.py`, `hanger_opt.py`), outline extraction (`extract.py`), post-processing (`postprocess.py`: stop pads, clearance cuts), smoothing (`smooth.py`: removes grid squiggles, fills slits, restores bosses and keep-outs; `fairing.py`: corner rounding shared with the brace), verification for both load paths, pins and cap hook (`verify.py`, `final_fe.py`, `hand_calcs.py`, `cap_path.py`, `hanger_fe.py`), platform truss: 2.5D topology optimisation in the 3D frame model (`platform_topo.py`, slow, about 80 min), outline (`platform_outline.py`), check (`platform_verify.py` -> `platform_verify.json`, read by `hand_calcs.py`), material data (`materials.py`), mass of the moving unit from the CAD (`mass_props.py`), deflection budget (`budget.py`). `joint_features.py`: local plate features added after the smoothing (rounded stop notches, corner gusset, neck, solid foot under the platform bolts); adds material only, safe to rerun. X-brace: 3D voxel FE of the whole frame (`frame3d.py`), 3D SIMP for the side load with bolted joints (`brace_topo3d.py` -> `brace_topo3d_bolts_h3.npz`), outlines (`brace_outline.py`), check vs no brace and the v5 brace (`brace_verify.py` -> `brace_verify.json`). |
| `release/` | Last generated STLs, plate 3MFs and drawings, committed so the user can print without running anything. |

## Commands

```bash
pip install -r requirements.txt          # cadquery, trimesh, manifold3d, shapely, ...
make check      # build + mechanism check (about 1.5 min); exits 1 on any failed expectation (holecheck + check.py assertions)
make export     # print STLs + STEP (about 1.5 min)
make plates     # A1 plate layouts + printability report; exits 1 if a part is missing from a plate or a 3MF
make drawings   # PDF drawing set
make viewer     # refresh viewer/ assets
make release    # all of the above, then copy outputs into release/
make fea        # FE check of the stored plate/hanger outlines for both load paths + hand calcs (changes no part; about 4 min)
make fea-topo   # NEW topology optimisation -> new plate/hanger outlines (moves them by mm; slow, about 6 min); only on purpose
make brace      # x-brace outlines from the stored 3D density field + 3D frame check (about 10 min)
cd fea && python3 budget.py   # deflection budget, 12 runs of the 3D frame model (about 10 min; --reuse keeps the 3D runs)
make brace-topo # re-run the 3D x-brace optimisation (slow, about 40 min), then make brace
cd fea && python3 platform_topo.py 320 40 && python3 platform_outline.py   # NEW platform truss (slow, about 80 min); only on purpose
cd fea && python3 platform_verify.py      # 3D FE of the platform, all load cases (about 2 min)
```

Build time: `profile_solid()` turns each ring of an organic profile into one closed spline and
lofts it with true 45° chamfers (side plate about 6 s). L/R parts are built once and mirrored
(`_cached`). The outline must be fair: corner radius above the chamfer (`fair()` in
`fea/fairing.py` leaves ≥ 1.4 mm). Never feed it polyline-faceted outlines or use CadQuery
`.chamfer()` on many small edges: that took over 10 min. OCC `Volume()` is unreliable on these
spline solids; measure volume on the exported mesh.

## Verification (do this after any geometry change)

1. `make check` (also runs on each pull request: `.github/workflows/check.yml`). The scripts exit 1 on failure. `holecheck.py` and `headcheck.py` must end with ALL OK. Expected from `check.py`: no `fold N [...]` lines with the cap open; the only cap-closed
   hit is at fold 10° (the user holds the cap open there; the table edge opens it on the
   way up). End stops: overlap 0 at cap -5°, -2°, 0° and 30°, > 0 at 33° and at -6.5° (PLA lug on the plate at about -5.8°; the 1 mm TPU strip `LUG_PAD` on its bottom face touches at about -3.5°). These expectations are assertions in `check.py`.
2. `make export`: every part `wt=True fits=True`.
3. `make plates`: no new red (overhang) areas beyond chamfer steps, the pad lip, nut-trap bridges.
4. If the side plate or hanger outline changed: `make fea`
   and compare with `fea/verify.json` and `fea/hand_calcs.json` (truss plate alone, 60 N hand: 1.0 mm at the
   grip when the pins carry, 0.5 mm when the cap carries; 300 N misuse: member stress 12.1 / 11.7 MPa, hot
   spot 20.2 / 19.6 MPa on the 0.5 mm mesh). Each part must hold for both load paths (pins, cap hook).
   If the x-brace, the plate or the platform changed: `make brace` and compare `fea/brace_verify.json`
   (side load LC4, bearing tilt free: 4.4 mm grip sway; v5 brace 5.4, no brace 10.8), then
   `cd fea && python3 budget.py` and compare `fea/budget.json` (60 N hand: 1.9 to 2.8 mm at the grip with
   the whole load path; 40 N side push: 5.2 to 6.9 mm). If the platform changed: `cd fea && python3 platform_verify.py`
   (60 N hand 1.62 to 1.73 mm, side 40 N to E or W 4.2 to 4.5, misuse stress at most 15.4 MPa; x-brace bolts at most 128 N tension, 92 N shear), then `make fea`.
5. `make viewer`, then test the page headlessly (CDN is blocked in some sandboxes: copy
   `three.min.js` and `OrbitControls.js` from `npm i three@0.128.0` next to a test copy).

## Conventions

- Horizontal holes (in print orientation) are teardrops via `tear_y(..., up=±1)`; `up` is the
  world direction that points up on the print bed for that part. Insert holes are round (`ycyl`); `holecheck.py` checks their wall.
- New parts: add to `build_all()` (if they move or collide), `export.py` spec (with print
  rotation and quantity), the viewer (`update_viewer.py` + `INFO/PARTS/HW` in `index.html`),
  the README and the drawings if relevant.
- Keep hardware to M3 + M6 (plus the two M8 axles). Keep everything printable on the A1 without supports.
- The folded plunger hole Q sits 55 mm in front of the pivot on the arm: keep other holes (x-brace!) clear of it; `holecheck.py` enforces this. The x-brace flange arches over Q (pin tip clearance).
- Bolt heads on a plate's outer face pass under the hanger or the cap legs (1 mm gap): check the fold sweep, or counterbore them flush (as at `XB_HOLES`).
- The x-brace flanges and platform ribs end at `Y_JOINT` (0.2 mm inside the plates); `inner_spacer()` takes its length from it, so the inner and outer races stay in line when the frame bolts are tight. Change them together.
- M6 inserts in printed parts go in from the face that touches the mating part (bolt pulls the insert onto it) or sit on a shoulder; leave a floor of at least 1 mm and a straight path for the soldering iron.
- Generated folders `asm/`, `out/` are not committed; `release/` is.

## Open items

- `fit_coupon` printed: `BRG_FIT` 0.05, `INS6_D` 8.1, `INS3_D` 4.1, `PIN_HOLE` 6.0, `AXLE_HOLE` 8.1 confirmed. `BUSH_FIT` 0.0 (bushing seat).
- Cap springs are bought: 1.0 × 8 × 35, two in series per side (`SPR_*`). Rate and initial tension are estimates: hang a
  known weight on one chain and correct `SPR_RATE`, `SPR_FI`, `SPR_FREE`, then run `python3 capcheck.py`.
- Plunger springs: 0.8 × 10 × 20 (bought); the chamber (`PLG_CH`) assumes a solid length ≤ 9 mm.
- Print one plunger set (housing, knob) early and test the park position and the 6.0 mm drilled guide.
- `stick_proxy()` is an envelope around the measured base (footprint from photos, about 184 × 175); the grip is upright.
- Mass/time estimates in `print_plates.py` are rough; replace with Bambu Studio numbers when sliced.
