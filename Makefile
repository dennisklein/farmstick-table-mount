PY ?= python3

.PHONY: check export plates drawings viewer release fea clean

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
	rm -f release/stl/*.stl
	cp out/stl/*.stl release/stl/
	cp out/plates/*.3mf out/plates/*.png out/plates/plates.json release/plates/
	cp out/drawings/*.pdf out/drawings/*.png release/drawings/

fea:
	cd fea && $(PY) topopt.py && $(PY) extract.py && $(PY) hanger_opt.py && $(PY) postprocess.py && $(PY) smooth.py && $(PY) final_fe.py && $(PY) hand_calcs.py

clean:
	rm -rf asm out __pycache__ fea/__pycache__
