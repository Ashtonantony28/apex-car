#!/bin/sh
# Layout pipeline for apex_rc (adapted from redline-engine ecad/layout/run.sh; 4 copper layers).
# Run from anywhere; works in rc/ecad/.  Usage: layout/run.sh <step>...
#   place   placement.py -> place.py (KiCad): outline, parts, scripted pours, ground pours, keep-outs
#   preview host-side overlap / edge / hole check of placement.py   -> layout/build/preview_{F,B}.png
#   dump    geometry JSON for plot.py / check_layout.py           -> layout/build/board.json
#   plot    review pictures                                       -> layout/build/view_{top,bottom}.png
#   pre     scripted copper: ground vias, pour via arrays, Kelvin SP track (preroute.py)
#   auto    maze router for everything else (autoroute.py, host Python + numpy)
#   reroute local rip-up of the stragglers in layout/reroute.json (reroute.py + autoroute.py) over the last full result
#   apply   the committed route layout/routes.json onto the prerouted board (reproduces the released layout)
#   finish  dangling vias and track stubs out (prune.py), silk clean-up, refill
#   drc     kicad-cli DRC                                         -> layout/build/drc.json (+ summary)
#   fab     gerbers, drill, pick-and-place, STEP, renders          -> fab/
#   all     place pre auto finish dump drc plot
# KiCad 10 runs from the kicad/kicad:10.0.8 image; set KICAD_RUN to another wrapper
# (or to "env" when KiCad 10 is installed on this machine). Host Python: $PYTHON (needs numpy,
# matplotlib, Pillow, PyYAML; the project venv has them).
set -e
cd "$(dirname "$0")/.."
BOARD=boards/apex_rc/layout/apex_rc/apex_rc.kicad_pcb
OUT=layout/build
PY=${PYTHON:-python3}
mkdir -p "$OUT"
kicad() {
    if [ -n "$KICAD_RUN" ]; then $KICAD_RUN "$@"; else
        docker run --rm -u 0 -e HOME=/root -v /root:/root -v /home/user:/home/user -w "$PWD" kicad/kicad:10.0.8 "$@"
    fi
}
steps="$*"
[ "$steps" = all ] && steps="place pre auto finish dump drc plot"
for step in $steps; do
    case "$step" in
    place) rm -f "$OUT/drc.json"
        kicad python3 layout/place.py "$BOARD" && $PY layout/trim.py "$BOARD" ;;
    preview) kicad python3 layout/dump.py "$BOARD" "$OUT/raw.json" && $PY layout/preview.py "$OUT/raw.json" "$OUT/preview" ;;
    dump) kicad python3 layout/dump.py "$BOARD" "$OUT/board.json" ;;
    plot) $PY layout/plot.py "$OUT/board.json" "$OUT/view" $( [ -f "$OUT/drc.json" ] && echo "$OUT/drc.json" ) ;;
    pre) kicad python3 layout/dump.py "$BOARD" "$OUT/placed.json" &&
        $PY layout/preroute.py "$OUT/placed.json" "$OUT/preroute.json" &&
        kicad python3 layout/route.py apply "$BOARD" "$OUT/preroute.json" locked &&
        kicad python3 layout/dump.py "$BOARD" "$OUT/pre.json" && cp "$BOARD" "$OUT/prerouted.kicad_pcb" ;;
    auto) $PY layout/autoroute.py "$OUT/pre.json" "$OUT/autoroute.json" && cp "$OUT/autoroute.json" "$OUT/full.json" && cp "$OUT/prerouted.kicad_pcb" "$BOARD" &&
        kicad python3 layout/route.py apply "$BOARD" "$OUT/autoroute.json" unlocked ;;
    reroute) $PY layout/reroute.py split "$OUT/pre.json" "$OUT/full.json" "$OUT/pre_local.json" "$OUT/kept.json" layout/reroute.json &&
        env $($PY -c "import json; s=json.load(open('layout/reroute.json')); print(' '.join('%s=%s' % kv for kv in s.get('env', {}).items()))") \
            AUTOROUTE_FIRST=$($PY -c "import json; print(','.join(json.load(open('layout/reroute.json'))['nets']))") \
            AUTOROUTE_SEED=${AUTOROUTE_SEED:-1} AUTOROUTE_ITERATIONS=60 AUTOROUTE_RIPUP=2 AUTOROUTE_PRES_MAX=3000 \
            $PY layout/autoroute.py "$OUT/pre_local.json" "$OUT/local.json" &&
        $PY layout/reroute.py merge "$OUT/kept.json" "$OUT/local.json" "$OUT/autoroute.json" && cp "$OUT/prerouted.kicad_pcb" "$BOARD" &&
        kicad python3 layout/route.py apply "$BOARD" "$OUT/autoroute.json" unlocked ;;
    apply) cp "$OUT/prerouted.kicad_pcb" "$BOARD" && kicad python3 layout/route.py apply "$BOARD" layout/routes.json unlocked ;;
    finish) kicad python3 layout/route.py finish "$BOARD" && kicad python3 layout/dump.py "$BOARD" "$OUT/finish.json" &&
        $PY layout/prune.py "$BOARD" "$OUT/finish.json" && kicad python3 layout/route.py finish "$BOARD" ;;
    drc) kicad kicad-cli pcb drc --format json --severity-all --units mm -o "$OUT/drc.json" "$BOARD" >/dev/null &&
        $PY layout/drc_summary.py "$OUT/drc.json" ;;
    fab) FAB=fab; rm -rf "$FAB/gerbers" "$FAB"/*.csv "$FAB"/*.step "$FAB"/*.png; mkdir -p "$FAB/gerbers"
        kicad kicad-cli pcb export gerbers -o "$FAB/gerbers/" --no-protel-ext --subtract-soldermask \
            --layers F.Cu,In1.Cu,In2.Cu,B.Cu,F.Paste,B.Paste,F.SilkS,B.SilkS,F.Mask,B.Mask,Edge.Cuts "$BOARD"
        kicad kicad-cli pcb export drill -o "$FAB/gerbers/" --format excellon --excellon-units mm --excellon-separate-th \
            --generate-map --map-format gerberx2 "$BOARD"
        kicad kicad-cli pcb export pos -o "$FAB/apex_rc-pos.csv" --format csv --units mm --side both --exclude-dnp "$BOARD"
        kicad kicad-cli pcb export step -o "$FAB/apex_rc.step" --force --subst-models --no-dnp "$BOARD"
        kicad kicad-cli pcb render -o "$FAB/render_top.png" --side top --width 1600 --height 1200 --quality basic "$BOARD"
        kicad kicad-cli pcb render -o "$FAB/render_bottom.png" --side bottom --width 1600 --height 1200 --quality basic "$BOARD"
        $PY bom.py "$FAB/bom.csv" ;;
    *) echo "unknown step $step" >&2; exit 2 ;;
    esac
done
