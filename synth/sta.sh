#!/usr/bin/env bash
# Pre-layout static timing analysis of the synth/synth.sh netlist with OpenSTA.
# No wire parasitics and an ideal clock: treat the result as optimistic; the
# real numbers come from the LibreLane run (runs/wokwi/*-openroad-stapostpnr).
#
# Usage: synth/sta.sh [-t TOP] [-o OUTDIR] [-p PERIOD_NS] [-c typ|slow|fast] [-m extra.lib ...]
#   Defaults: TOP from info.yaml, OUTDIR synth/out, period 20, corner slow
#   (slow_1p08V_125C is the pessimistic signoff corner; TT checks violations at typ).
# Env: STA (default ~/tools/opensta/bin/sta, else `sta` on PATH), PDK_ROOT.
#
# Constraints mirror LibreLane's defaults in the IHP config: clock `clk`,
# uncertainty 0.25 ns, IO delay 20 % of the period, driving cell buf_4,
# output load 6 fF, max fanout 10.
set -euo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT="$(cd "$HERE/.." && pwd)"
PDK_ROOT="${PDK_ROOT:-$HOME/pdk/ihp-open-pdk}"
SCL="$PDK_ROOT/ihp-sg13cmos5l/libs.ref/sg13cmos5l_stdcell/lib"
if [ -z "${STA:-}" ]; then
  if [ -x "$HOME/tools/opensta/bin/sta" ]; then STA="$HOME/tools/opensta/bin/sta"
  elif command -v sta >/dev/null; then STA=sta
  else echo "[sta] OpenSTA not found (see synth/README.md) - skipping"; exit 0; fi
fi
TOP=""; OUT="$HERE/out"; PERIOD=20; CORNER=slow; EXTRA=()
while getopts "t:o:p:c:m:h" opt; do
  case $opt in t) TOP=$OPTARG;; o) OUT=$OPTARG;; p) PERIOD=$OPTARG;; c) CORNER=$OPTARG;;
    m) EXTRA+=("$OPTARG");; *) sed -n 2,13p "$0"; exit 0;; esac
done
mkdir -p "$OUT"; OUT="$(cd "$OUT" && pwd)"
[ -n "$TOP" ] || TOP=$(awk -F'"' '/^ *top_module:/ {print $2}' "$ROOT/info.yaml")
case $CORNER in
  typ) LIB=$SCL/sg13cmos5l_stdcell_typ_1p20V_25C.lib;;
  slow) LIB=$SCL/sg13cmos5l_stdcell_slow_1p08V_125C.lib;;
  fast) LIB=$SCL/sg13cmos5l_stdcell_fast_1p32V_m40C.lib;;
esac
NET="$OUT/$TOP.netlist.v"
[ -f "$NET" ] || { echo "[sta] $NET missing: run synth/synth.sh first"; exit 1; }

cat > "$OUT/sta.tcl" <<EOF
read_liberty $LIB
$(for l in "${EXTRA[@]+"${EXTRA[@]}"}"; do echo "read_liberty $l"; done)
read_verilog $NET
link_design $TOP
set period $PERIOD
if {[llength [get_ports -quiet clk]]} {
  create_clock -name clk -period \$period [get_ports clk]
} else {
  create_clock -name clk -period \$period
}
set_clock_uncertainty 0.25 [get_clocks clk]
set io [expr 0.2 * \$period]
set ins [lsearch -all -inline -not [all_inputs] [get_ports -quiet clk]]
if {[llength \$ins]} {
  set_input_delay \$io -clock clk \$ins
  set_driving_cell -lib_cell sg13cmos5l_buf_4 -pin X \$ins
}
set_output_delay \$io -clock clk [all_outputs]
set_load 0.006 [all_outputs]
set_max_fanout 10 [current_design]
puts "=== setup (max) ==="
report_checks -path_delay max -fields {slew cap fanout} -digits 3 -group_path_count 3
puts "=== hold (min) ==="
report_checks -path_delay min -digits 3
puts "=== reg2reg (worst endpoints) ==="
report_checks -from [all_registers -clock_pins] -to [all_registers -data_pins] -digits 3 -format end -group_path_count 5
puts "=== in2reg (worst endpoints) ==="
report_checks -from [all_inputs] -to [all_registers -data_pins] -digits 3 -format end -group_path_count 5
puts "=== summary ==="
report_wns
report_tns
report_worst_slack -max
report_worst_slack -min
EOF
echo "[sta] $STA  corner=$CORNER period=${PERIOD}ns"
"$STA" -no_splash -exit "$OUT/sta.tcl" > "$OUT/sta_$CORNER.rpt" 2>&1 || { tail -30 "$OUT/sta_$CORNER.rpt"; exit 1; }
sed -n '/=== reg2reg/,$p' "$OUT/sta_$CORNER.rpt" | grep -v '^$'
echo "[sta] full report: $OUT/sta_$CORNER.rpt"
