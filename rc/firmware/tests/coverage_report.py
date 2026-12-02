"""Summarise gcov line coverage of the firmware core: python coverage_report.py <gcov_dir> <core_dir> <min_pct>.
Merges the per-translation-unit .gcov files (gcov -l), a line counts as covered if any unit executed it.
Writes <gcov_dir>/coverage.json and exits 1 below the minimum."""
import json
import sys
from pathlib import Path

gdir, core, min_pct = Path(sys.argv[1]), Path(sys.argv[2]).resolve(), float(sys.argv[3])
cover: dict[str, dict[int, bool]] = {}
for g in sorted(gdir.glob("*.gcov")):
    lines = g.read_text().splitlines()
    src = next((ln.split("Source:", 1)[1].strip() for ln in lines[:5] if "Source:" in ln), "")
    if not src:
        continue
    p = Path(src) if Path(src).is_absolute() else (gdir / src)
    p = p.resolve()
    if p.parent != core:
        continue
    d = cover.setdefault(p.name, {})
    for ln in lines:
        parts = ln.split(":", 2)
        if len(parts) < 3:
            continue
        cnt, no = parts[0].strip(), parts[1].strip()
        if cnt == "-" or not no.isdigit() or no == "0":
            continue
        hit = not (cnt.startswith("#####") or cnt.startswith("====="))
        d[int(no)] = d.get(int(no), False) or hit
files = {}
for name, d in sorted(cover.items()):
    total, hit = len(d), sum(d.values())
    missed = sorted(k for k, v in d.items() if not v)
    files[name] = {"total": total, "hit": hit, "missed_lines": missed}
    print(f"   {name:24s} {100.0 * hit / max(total, 1):6.1f} %  ({hit}/{total})" + (f"  missed {missed}" if missed else ""))
T = sum(f["total"] for f in files.values())
H = sum(f["hit"] for f in files.values())
pct = 100.0 * H / T if T else 0.0
print(f"   core line coverage: {pct:.1f} % ({H}/{T} lines), minimum {min_pct:.0f} %")
(gdir / "coverage.json").write_text(json.dumps({"line_pct": round(pct, 2), "hit": H, "total": T, "files": files},
                                               indent=1))
sys.exit(0 if pct >= min_pct and T > 0 else 1)
