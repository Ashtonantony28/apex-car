PY ?= /home/user/car-venv/bin/python
# Full verification, in dependency order. Each target exits non-zero on a failed requirement.
verify: test sim car-cad car-audit rc-cad rc-audit rc-ecad rc-fw-test rc-fw-build sil

test:        ; $(PY) -m pytest -q tests
sim:         ; $(PY) -m sim.report
car-cad:     ; $(PY) -m car.cad.build
car-audit:   ; $(PY) -m car.cad.audit
car-render:  ; $(PY) -m car.cad.render
rc-cad:      ; $(PY) -m rc.cad.build
rc-audit:    ; $(PY) -m rc.cad.audit
rc-render:   ; $(PY) -m rc.cad.render
rc-ecad:     ; cd rc/ecad && $(PY) -m pytest -q
rc-fw-test:  ; bash rc/firmware/tests/run.sh
rc-fw-build: ; bash rc/firmware/build.sh
sil:         ; $(PY) -m rc.firmware.sil.run

.PHONY: verify test sim car-cad car-audit car-render rc-cad rc-audit rc-render rc-ecad rc-fw-test rc-fw-build sil
