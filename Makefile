PY ?= python3

.PHONY: check export plates drawings viewer release fea brace brace-topo clean

check:
	$(PY) holecheck.py
	$(PY) check.py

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

fea:
	cd fea && $(PY) topopt.py && $(PY) extract.py && $(PY) hanger_opt.py && $(PY) postprocess.py && $(PY) smooth.py && $(PY) final_fe.py && $(PY) hand_calcs.py

brace:
	cd fea && $(PY) brace_outline.py && $(PY) brace_verify.py

brace-topo:
	cd fea && $(PY) brace_topo3d.py 17 bolts
	$(MAKE) brace

clean:
	rm -rf asm out __pycache__ fea/__pycache__
