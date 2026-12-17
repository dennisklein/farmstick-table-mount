PY ?= python3

.PHONY: check export plates drawings viewer release fea fea-topo brace brace-topo clean

check:
	$(PY) holecheck.py
	$(PY) check.py
	$(PY) headcheck.py
	$(PY) capcheck.py

export:
	$(PY) export.py

plates: export
	$(PY) print_plates.py

drawings: check
	$(PY) drawings.py

viewer: check plates drawings
	$(PY) update_viewer.py

release: check export plates drawings viewer
	mkdir -p release/stl release/plates release/drawings
	rm -f release/stl/*.stl release/plates/*
	cp out/stl/*.stl release/stl/
	cp out/plates/*.3mf out/plates/*.png out/plates/plates.json release/plates/
	cp out/drawings/*.pdf out/drawings/*.png release/drawings/

# FE check of the stored outlines; changes no part
fea:
	cd fea && $(PY) final_fe.py && $(PY) hand_calcs.py

# New topology optimisation: writes a NEW plate_profile.json and hanger_profile.json
# (outline moves by mm). Only on purpose, e.g. for another table; then check and release.
# Note: fea/hanger_opt.py still uses the v3 supports, and the scripts hold numbers for this table.
fea-topo:
	cd fea && $(PY) topopt.py && $(PY) extract.py && $(PY) hanger_opt.py && $(PY) postprocess.py && $(PY) smooth.py
	$(MAKE) fea check

brace:
	cd fea && $(PY) brace_outline.py && $(PY) brace_verify.py

brace-topo:
	cd fea && $(PY) brace_topo3d.py 17 bolts
	$(MAKE) brace

clean:
	rm -rf asm out __pycache__ fea/__pycache__
