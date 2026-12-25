#!/usr/bin/env bash
# Quick local synthesis of the PEMU design (or any module) against the IHP
# SG13CMOS5L standard-cell library, approximating LibreLane's Yosys.Synthesis
# step (flatten, PDK latch map, dfflibmap, abc with the clock period, tie
# cells). Reports cell count and total cell area vs the 8x4 tile budget.
#
# Usage:
#   synth/synth.sh                       # top + sources from info.yaml
#   synth/synth.sh -t TOP f1.v f2.v ...  # explicit top and files
#   options: -p PERIOD_NS (default 20)  -c CORNER (typ|slow|fast, default typ)
#            -o OUTDIR (default synth/out)  -D DEFINE (repeatable)
#            -m LIB (extra liberty, e.g. SRAM macro .lib; repeatable)
#            -k (keep hierarchy: per-module area report, no flatten)
#            -n (plain `abc -D`, no fanout buffering: smallest area, but STA on
#               the netlist is meaningless because of unbuffered high-fanout nets)
#
# Env: PDK_ROOT (default ~/pdk/ihp-open-pdk), YOSYS (default: oss-cad-suite
#      yosys if present, else yosys on PATH).
#
# Outputs in OUTDIR: <top>.netlist.v, stat.txt (yosys stat), summary.txt.
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT="$(cd "$HERE/.." && pwd)"
PDK_ROOT="${PDK_ROOT:-$HOME/pdk/ihp-open-pdk}"
PDK=ihp-sg13cmos5l
if [ -z "${YOSYS:-}" ]; then
  if [ -x "$HOME/tools/oss-cad-suite/bin/yosys" ]; then YOSYS="$HOME/tools/oss-cad-suite/bin/yosys"; else YOSYS=yosys; fi
fi

PERIOD=20; CORNER=typ; OUT="$HERE/out"; TOP=""; DEFINES=(); EXTRA_LIBS=(); KEEP=0; BUF=1
while getopts "t:p:c:o:D:m:knh" opt; do
  case $opt in
    t) TOP=$OPTARG;; p) PERIOD=$OPTARG;; c) CORNER=$OPTARG;; o) OUT=$OPTARG;;
    D) DEFINES+=("-D$OPTARG");; m) EXTRA_LIBS+=("$OPTARG");; k) KEEP=1;; n) BUF=0;;
    h|*) sed -n 2,20p "$0"; exit 0;;
  esac
done
shift $((OPTIND-1))
mkdir -p "$OUT"; OUT="$(cd "$OUT" && pwd)"
FILES=("$@")

if [ -z "$TOP" ]; then
  TOP=$(awk -F'"' '/^ *top_module:/ {print $2}' "$ROOT/info.yaml")
fi
if [ ${#FILES[@]} -eq 0 ]; then
  while read -r f; do FILES+=("$ROOT/src/$f"); done < <(
    awk '/^ *source_files:/ {s=1; next} s && /^ *- / {gsub(/[" ]/,"",$2); print $2; next} s && !/^ *#/ {s=0}' "$ROOT/info.yaml")
fi

SCL="$PDK_ROOT/$PDK/libs.ref/sg13cmos5l_stdcell"
LLDIR="$PDK_ROOT/$PDK/libs.tech/librelane/sg13cmos5l_stdcell"
case $CORNER in
  typ)  LIB="$SCL/lib/sg13cmos5l_stdcell_typ_1p20V_25C.lib";;
  slow) LIB="$SCL/lib/sg13cmos5l_stdcell_slow_1p08V_125C.lib";;
  fast) LIB="$SCL/lib/sg13cmos5l_stdcell_fast_1p32V_m40C.lib";;
  *) echo "bad corner $CORNER"; exit 1;;
esac
[ -f "$LIB" ] || { echo "Liberty not found: $LIB (set PDK_ROOT; see synth/README.md)"; exit 1; }

mkdir -p "$OUT"
DONT_USE=""
while read -r c; do [ -n "$c" ] && DONT_USE+=" -dont_use $c"; done < <(grep -v '^#' "$LLDIR/synth_exclude.cells")
# fill/decap/tie/antenna cells are never useful as logic
DONT_USE+=" -dont_use *fill* -dont_use *decap* -dont_use *antenna* -dont_use *tie* -dont_use *sighold*"

READ_EXTRA=""; STAT_EXTRA=""
for l in "${EXTRA_LIBS[@]+"${EXTRA_LIBS[@]}"}"; do READ_EXTRA+="read_liberty -lib -ignore_miss_dir -setattr blackbox $l
"; STAT_EXTRA+=" -liberty $l"; done

PERIOD_PS=$(awk -v p="$PERIOD" 'BEGIN{printf "%d", p*1000}')
if [ $KEEP -eq 1 ]; then FLAT=""; else FLAT="-flatten"; fi
if [ $BUF -eq 1 ]; then
  # Default: delay-aware map + fanout buffering (max fanout 10, like LibreLane's
  # MAX_FANOUT_CONSTRAINT) so pre-layout STA is representative. The OpenROAD
  # resizer does the real buffering/sizing during P&R.
  ABC_CMD="abc -D $PERIOD_PS -liberty $LIB $DONT_USE -script +strash;dch,-f;map,-a;topo;buffer,-N,10;stime,-p"
else
  ABC_CMD="abc -D $PERIOD_PS -liberty $LIB $DONT_USE"
fi

cat > "$OUT/synth.ys" <<EOF
read_liberty -lib -ignore_miss_dir -setattr blackbox $LIB
$READ_EXTRA
read_verilog -sv -DSYNTHESIS -DSCL_sg13cmos5l_stdcell ${DEFINES[*]+${DEFINES[*]}} ${FILES[*]}
hierarchy -check -top $TOP
synth $FLAT -top $TOP
# LibreLane-style mapping (PDK maps for latches / muxes / tristates)
techmap -map $LLDIR/latch_map.v
opt_clean -purge
dfflibmap -liberty $LIB $DONT_USE
opt_clean
$ABC_CMD
setundef -zero
hilomap -singleton -hicell sg13cmos5l_tiehi L_HI -locell sg13cmos5l_tielo L_LO
splitnets
opt_clean -purge
tee -o $OUT/stat.txt stat -liberty $LIB $STAT_EXTRA
write_verilog -noattr -noexpr -nohex -nodec $OUT/$TOP.netlist.v
EOF

echo "[synth] yosys=$YOSYS top=$TOP corner=$CORNER period=${PERIOD}ns files=${#FILES[@]}"
"$YOSYS" -q -l "$OUT/yosys.log" "$OUT/synth.ys" >/dev/null || { echo "yosys failed, see $OUT/yosys.log"; tail -20 "$OUT/yosys.log"; exit 1; }

# --- summary ---------------------------------------------------------------
# 8x4 IHP CMOS5L tile: die 1724.16 x 710.64 um; placeable core = 186 rows x
# 3580 sites x (0.48 x 3.78 um) = 1,208,173 um^2 (from tt_block_8x4_pgvdd.def).
python3 -I - "$OUT/stat.txt" "$TOP" <<'PY' | tee "$OUT/summary.txt"
import re, sys
txt = open(sys.argv[1]).read()
top = sys.argv[2]
# take the last (top-level / design) block of the stat output
area = re.findall(r'Chip area for (?:top )?module.*?:\s*([0-9.]+)', txt)
area = float(area[-1]) if area else float('nan')
cells = re.findall(r'^\s*(?:Number of cells:\s*(\d+)|(\d+)\s+[0-9.E+-]*\s*cells$)', txt, re.M)
ncells = None
for a, b in cells:
    ncells = int(a or b)
# per-type breakdown (last block)
types = {}
for m in re.finditer(r'^\s+(?:(\d+)\s+(?:[0-9.E+-]+\s+)?(sg13cmos5l_\w+|RM_IHP\w+)|(sg13cmos5l_\w+|RM_IHP\w+)\s+(\d+))\s*$', txt, re.M):
    n = int(m.group(1) or m.group(4)); t = m.group(2) or m.group(3)
    types[t] = n
CORE = 186 * 3580 * 0.48 * 3.78
cat = {'flop': 0, 'latch': 0, 'mux': 0, 'other': 0}
for t, n in types.items():
    k = 'flop' if re.search(r'_s?df', t) else 'latch' if '_dl' in t and 'dly' not in t else 'mux' if '_mux' in t else 'other'
    cat[k] += n
print(f"top               : {top}")
print(f"cells             : {ncells}")
print(f"  flops/latches/mux/other: {cat['flop']}/{cat['latch']}/{cat['mux']}/{cat['other']}")
print(f"cell area         : {area:,.0f} um^2")
print(f"8x4 core area     : {CORE:,.0f} um^2  -> utilisation {100*area/CORE:.1f}%")
print(f"  at PL_TARGET_DENSITY 60%: budget {0.60*CORE:,.0f} um^2 ({100*area/(0.60*CORE):.0f}% used)")
print(f"  at 70%                  : budget {0.70*CORE:,.0f} um^2 ({100*area/(0.70*CORE):.0f}% used)")
print("note: pre-CTS/pre-resizer; P&R adds ~10-25% (buffers, hold fixing, CTS).")
PY
echo "[synth] netlist: $OUT/$TOP.netlist.v  log: $OUT/yosys.log"
