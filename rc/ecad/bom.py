#!/usr/bin/env python3
"""Bill of materials for the Apex RC main board from the KiCad board file (host Python, no pcbnew).

    python bom.py fab/bom.csv          (layout/run.sh fab calls it)

Groups footprints by (footprint, value, MPN) and prices each line from PRICES below. PRICES are
ESTIMATES in USD per piece at a 10-board build quantity, recalled from distributor (LCSC / Digi-Key)
price breaks, not quoted: every one is VERIFY before ordering. Generic 1 % resistors and X7R/C0G
MLCCs carry no MPN in the design (any JLC basic part of that value and package fits) and are priced
by package. Mounting holes, test points and wire pads are board features (price 0).
"""
import collections
import csv
import os
import re
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
BOARD = os.path.join(HERE, "boards", "apex_rc", "layout", "apex_rc", "apex_rc.kicad_pcb")

PRICES = {                       # MPN -> USD each (estimate, qty 10, VERIFY)
    "ESP32-S3-WROOM-1-N8R2": 3.60,
    "DRV8701PRGER": 2.90,
    "CSD17573Q5B": 1.15,
    "LMR33630ADDAR": 1.60,
    "ICM-42688-P": 3.20,
    "WSLP2512R0010FEA": 0.90,
    "16SVPF560M": 0.95,
    "SRP7028A-6R8M": 0.45,
    "SMBJ10A-E3/52": 0.12,
    "B5819W": 0.03,
    "CLV1A-FKB-CK1N1G1BB7R4S3": 0.25,
    "61300211121": 0.12,
    "61300311121": 0.16,
    "61300511121": 0.25,
    "NCP18XH103F03RB": 0.04,
    "AO3400A": 0.04,
    "USBLC6-2SC6": 0.12,
    "TS-1088-AR02016": 0.05,
    "TYPE-C-31-M-12": 0.20,
}
GENERIC = {                      # footprint prefix -> USD each for MPN-less passives (estimate, VERIFY)
    "R_0603": 0.002, "R_0805": 0.003,
    "C_0603": 0.006, "C_1206": 0.05,
}
FEATURES = ("MountingHole", "TestPoint", "SolderWire")


def parts(board=BOARD):
    s = open(board, encoding="utf-8").read()
    out = []
    for b in re.split(r"\n\t\(footprint ", s)[1:]:
        lib = b.split('"')[1].split(":")[-1]
        props = dict(re.findall(r'\(property "([^"]+)" "([^"]*)"', b))
        dnp = "(dnp" in b.split("(pad", 1)[0]
        out.append({"ref": props.get("Reference", "?"), "footprint": lib, "value": props.get("Value", ""),
                    "mpn": props.get("Mpn", ""), "manufacturer": props.get("Manufacturer", ""), "dnp": dnp})
    return out


def unit_price(p):
    if p["footprint"].startswith(FEATURES):
        return 0.0, "board feature"
    if p["mpn"]:
        if p["mpn"] not in PRICES:
            raise KeyError("no price for %s (%s)" % (p["mpn"], p["ref"]))
        return PRICES[p["mpn"]], "estimate qty 10, VERIFY"
    for k, v in GENERIC.items():
        if p["footprint"].startswith(k):
            return v, "generic %s estimate, VERIFY" % k
    raise KeyError("no price for %s %s (%s)" % (p["footprint"], p["value"], p["ref"]))


def natural(ref):
    m = re.match(r"([A-Za-z]+)(\d+)", ref)
    return (m.group(1), int(m.group(2))) if m else (ref, 0)


def bom(board=BOARD):
    groups = collections.OrderedDict()
    for p in sorted(parts(board), key=lambda p: natural(p["ref"])):
        if p["dnp"]:
            continue
        groups.setdefault((p["footprint"], p["value"], p["mpn"]), []).append(p)
    rows = []
    for (fp, val, mpn), ps in groups.items():
        u, basis = unit_price(ps[0])
        rows.append({"refs": " ".join(p["ref"] for p in ps), "qty": len(ps), "value": val, "footprint": fp,
                     "manufacturer": ps[0]["manufacturer"], "mpn": mpn, "unit_usd": round(u, 3),
                     "ext_usd": round(u * len(ps), 3), "price_basis": basis})
    return rows


def main(dst):
    rows = bom()
    total = sum(r["ext_usd"] for r in rows)
    with open(dst, "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
        w.writerow({"refs": "TOTAL", "qty": sum(r["qty"] for r in rows), "ext_usd": round(total, 2),
                    "price_basis": "components only, per board, estimates (VERIFY); PCB and assembly not included"})
    print("bom: %d lines, %d parts, %.2f USD per board (estimate)" % (len(rows), sum(r["qty"] for r in rows), total))


if __name__ == "__main__":
    main(sys.argv[1] if len(sys.argv) > 1 else os.path.join(HERE, "fab", "bom.csv"))
