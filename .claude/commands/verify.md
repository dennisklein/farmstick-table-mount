Run the full verification for the fold-away mount after a geometry change, as described in CLAUDE.md:

1. `make check` and compare against the expected output in CLAUDE.md (no collisions with the cap open, end stops engage).
2. `make export` and confirm every part is watertight and fits the A1 bed.
3. `make plates` and look at the plate PNGs for new red overhang areas.
4. If a side plate or hanger outline changed, run the FE verification in `fea/` and compare with `fea/verify.json`.
5. `make viewer` and headless-test `viewer/index.html`.

Report what changed, what passed, and anything that needs the user's decision. $ARGUMENTS
