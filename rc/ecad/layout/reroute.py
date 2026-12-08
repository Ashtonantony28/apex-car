#!/usr/bin/env python3
"""Local rip-up and re-route of the maze router's stragglers (host Python).

    python3 layout/reroute.py split <pre.json> <auto.json> <out_pre.json> <kept.json> <spec>
    python3 layout/reroute.py merge <kept.json> <strag.json> <out_auto.json>

split: takes the router result <auto.json> apart. Whole nets named in spec["nets"] lose all their routed
copper; inside each box of spec["boxes"] ([x0, y0, x1, y1], mm, board centre) every routed net except
GND loses all its routed copper too (VBAT, a plane net with long spurs, loses only the segments and vias in
the box). What is kept is added to the scripted copper of <pre.json> as fixed copper, so autoroute.py run
on <out_pre.json> routes only what was taken out (AUTOROUTE_FIRST puts the stragglers first).
merge: kept + the new routes -> one result for route.py apply.

Used by layout/run.sh reroute, with the spec in layout/reroute.json (the stragglers of the last full run).
"""
import json
import sys

PARTIAL = ("VBAT",)


def touches(item, box):
    pts = [item["at"]] if "at" in item else [item["start"], item["end"]]
    return any(box[0] <= p[0] <= box[2] and box[1] <= p[1] <= box[3] for p in pts)


def split(pre_path, auto_path, out_pre, kept_path, spec_path):
    pre, auto, spec = json.load(open(pre_path)), json.load(open(auto_path)), json.load(open(spec_path))
    items = auto["tracks"] + auto["vias"]
    rip = set(spec["nets"])
    for box in spec["boxes"]:
        rip |= {i["net"] for i in items if i["net"] not in PARTIAL and i["net"] != "GND" and touches(i, box)}

    def keep(i):
        if i["net"] in rip:
            return False
        if i["net"] in PARTIAL and any(touches(i, b) for b in spec["boxes"]):
            return False
        return True
    kept = {"tracks": [t for t in auto["tracks"] if keep(t)], "vias": [v for v in auto["vias"] if keep(v)]}
    pre["tracks"] = pre["tracks"] + kept["tracks"]
    pre["vias"] = pre["vias"] + kept["vias"]
    json.dump(pre, open(out_pre, "w"))
    json.dump(kept, open(kept_path, "w"), indent=0)
    print("reroute: %d tracks and %d vias taken out of %d nets: %s" % (
        len(auto["tracks"]) - len(kept["tracks"]), len(auto["vias"]) - len(kept["vias"]), len(rip), ",".join(sorted(rip))))
    print(",".join(spec["nets"]))


def merge(kept_path, strag_path, out_path):
    a, b = json.load(open(kept_path)), json.load(open(strag_path))
    json.dump({"tracks": a["tracks"] + b["tracks"], "vias": a["vias"] + b["vias"]}, open(out_path, "w"), indent=0)
    print("reroute: %d tracks, %d vias merged" % (len(a["tracks"]) + len(b["tracks"]), len(a["vias"]) + len(b["vias"])))


if __name__ == "__main__":
    {"split": split, "merge": merge}[sys.argv[1]](*sys.argv[2:])
