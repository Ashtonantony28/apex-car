#!/usr/bin/env python3
"""Trim thermal vias of two footprints in the board file (host Python, text edit of the S-expression).

    python3 layout/trim.py <board.kicad_pcb>          (layout/run.sh place runs it after place.py)

lib/build_lib.py patch_drills grows every footprint via to 0.3 mm drill / 0.6 mm pad (JLC 2-layer rule).
Two thermal-via footprints then clash:
  * U2 (DRV8701 VQFN-24, EP 2.7 mm): the outer ring of its 3 x 3 via array sits 0.16 mm from the signal
    pins, so only vias within KEEP_R of the centre stay; preroute.py adds a 2 x 2 array inside the EP;
  * U4 (logic buck, bottom side, under the ESP32 module): its vias would surface beside the module's pins,
    so all go, with the far-side copper pad they fed; the EP is soldered to the B.Cu ground pour (about 0.2 W, design_calcs buck_logic).
Idempotent. Done on the text because removing pads through pcbnew from a script crashed KiCad 10's
Python bindings here.
"""
import math
import re
import sys

KEEP_R = {"U2": 0.6, "U4": 0.0}      # by reference (BRG.U2.X, PWR.U4.X)


def blocks(s, start_pat):
    """Yield (start, end) of every balanced S-expression starting with start_pat."""
    for m in re.finditer(start_pat, s):
        depth, i = 0, m.start()
        while True:
            c = s[i]
            if c == "(":
                depth += 1
            elif c == ")":
                depth -= 1
                if depth == 0:
                    yield m.start(), i + 1
                    break
            elif c == '"':
                i = s.index('"', i + 1)
                while s[i - 1] == "\\":
                    i = s.index('"', i + 1)
            i += 1


def trim(text):
    removed = 0
    out, last = [], 0
    for a, b in blocks(text, r"\(footprint "):
        fp = text[a:b]
        m = re.search(r'\(property "Reference" "([^"]+)"', fp)
        ref = m.group(1) if m else ""
        if ref not in KEEP_R:
            continue
        cuts = []
        for pa, pb in blocks(fp, r'\(pad "[^"]*" thru_hole'):
            pad = fp[pa:pb]
            at = re.search(r"\(at ([-\d.]+) ([-\d.]+)", pad)
            x, y = float(at.group(1)), float(at.group(2))      # footprint-local coordinates
            if math.hypot(x, y) > KEEP_R[ref] + 1e-6:
                cuts.append((pa, pb))
        if KEEP_R[ref] == 0.0:
            # without vias the far-side copper pad of the thermal pad is an island: drop it too
            side = re.search(r'\(layer "([FB])\.Cu"\)', fp).group(1)
            far = {"F": "B", "B": "F"}[side]
            for pa, pb in blocks(fp, r'\(pad "[^"]*" smd'):
                if re.search(r'\(layers "%s\.Cu"\)' % far, fp[pa:pb]):
                    cuts.append((pa, pb))
            cuts.sort()
        if not cuts:
            continue
        new, p = [], 0
        for pa, pb in cuts:
            # drop the pad and the whitespace before it
            ws = pa
            while ws > 0 and fp[ws - 1] in " \t\n":
                ws -= 1
            new.append(fp[p:ws])
            p = pb
        new.append(fp[p:])
        out.append(text[last:a])
        out.append("".join(new))
        last = b
        removed += len(cuts)
    out.append(text[last:])
    return "".join(out), removed


def main(path):
    with open(path, encoding="utf-8") as f:
        text = f.read()
    text, n = trim(text)
    with open(path, "w", encoding="utf-8") as f:
        f.write(text)
    print("trim: %d thermal vias removed (U2 outer ring, U4 all)" % n)


if __name__ == "__main__":
    main(sys.argv[1])
