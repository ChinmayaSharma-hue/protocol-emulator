#!/usr/bin/env bash
# Mutation sanity check for the formal property sets: inject known bugs into a scratch copy of
# src/ and check that the matching job no longer passes ("killed").  A surviving mutant means
# the properties are too weak.  Usage: formal/mutate.sh
set -uo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT="$(dirname "$HERE")"
OSS="${OSS_CAD_SUITE:-$HOME/tools/oss-cad-suite}"
if [ -d "$OSS/bin" ]; then export PATH="$OSS/bin:$PATH"; fi
WORK="$(mktemp -d "${TMPDIR:-/tmp}/pemu_mut.XXXXXX")"
trap 'rm -rf "$WORK"' EXIT

# file @ job/task @ sed expression @ description
MUTANTS=(
'pemu_fifo.v@fifo/fifo.sby prove@s/wire do_push = push \& ~full;/wire do_push = push \& (~full | pop);/@push into full FIFO accepted when popping'
'pemu_fifo.v@fifo/fifo.sby prove@s/mem\[{wp, 4.b0000} +: 16\] <= wdata/mem[{rp, 4'"'"'b0000} +: 16] <= wdata/@write at read pointer'
'pemu_pinmux.v@pinmux/pinmux.sby prove@s/pad_oe\[2\*k+1\]  = own_oe\[2\*k\];/pad_oe[2*k+1] = own_oe[2*k+1];/@diff pair oe from wrong leg'
'pemu_pinmux.v@pinmux/pinmux.sby prove@s/if (owner\[2\*k +: 2\] == cc\[1:0\]) begin/if (owner[2*k +: 2] == cc[1:0] \|\| cc == 3) begin/@core 3 always reaches pads'
'pemu_core.v@core/core.sby timing@s/4.h8: dly_n = {4.b0, ins\[11:0\]};/4'"'"'h8: dly_n = {4'"'"'b0, ins[11:0]} + 16'"'"'d1;/@DELAY one tick too long'
'pemu_core.v@core/core.sby timing@s/        div_cnt <= div_eff - 16.d1 + {15.b0, acc_sum\[8\]};/        div_cnt <= div_eff - 16'"'"'d1;/@fractional divider carry lost'
'pemu_core.v@core/core.sby shift@s/wire        stuff_tx_now = stuff_tx \& (run == stuff_n);/wire        stuff_tx_now = stuff_tx \& (run == stuff_n + 4'"'"'d1);/@stuff bit one late'
'pemu_core.v@core/core.sby shift@s/                if (rxf_full) stall = 1.b1;/                if (rxf_full \& icnt[0]) stall = 1'"'"'b1;/@autopush ignores full FIFO'
'project.v@top_arb/top_arb.sby prove@s/assign chain_ack\[SRC\] = ~txf_full\[c\] \& ~host_tx;/assign chain_ack[SRC] = ~txf_full[c];/@chain acked while host pushes'
'pemu_host_spi.v@host_spi/host_spi.sby prove@s/8.h05: txf_push = ge3 \& odd;/8'"'"'h05: txf_push = ge3 \& ~odd;/@TX push on the high byte'
'pemu_host_spi.v@host_spi/host_spi.sby prove@s/        8.h06: rxf_pop  = ge3 \& odd \& rx_valid;/        8'"'"'h06: rxf_pop  = ge3 \& odd;/@RX pop of an empty FIFO'
'pemu_core.v@core/core.sby spec@s/wire        tick     = ~freeze \& ~restart \& (en ? div_fire : step_pend);/wire        tick     = ~freeze \& (en ? div_fire : step_pend);/@original bug 1: RESTART cycle ticks'
'pemu_core.v@core/core.sby spec@s/      if (g_clr_en)   en <= 1.b0;/      if (g_clr_en \& ~g_set_en) en <= 1'"'"'b0;/@original bug 2: GCTRL set beats clear'
)

killed=0; survived=0
for m in "${MUTANTS[@]}"; do
  IFS='@' read -r file job expr desc <<< "$m"
  rm -rf "$WORK/src" "$WORK/formal"; cp -R "$ROOT/src" "$WORK/src"; mkdir -p "$WORK/formal"
  jdir="$(dirname "${job%% *}")"; cp -R "$HERE/$jdir" "$WORK/formal/$jdir"
  if ! sed -e "$expr" "$ROOT/src/$file" > "$WORK/src/$file"; then echo "?? bad sed: $desc"; survived=$((survived+1)); continue; fi
  if cmp -s "$WORK/src/$file" "$ROOT/src/$file"; then echo "?? not applied: $desc"; survived=$((survived+1)); continue; fi
  sbyf="$(basename "${job%% *}")"; task="${job#* }"
  if ( cd "$WORK/formal/$jdir" && sby -f "$sbyf" $task >/dev/null 2>&1 ); then
    echo "SURVIVED  $desc"; survived=$((survived+1))
  else
    echo "killed    $desc"; killed=$((killed+1))
  fi
done
echo "mutants killed: $killed, survived: $survived"
[ "$survived" -eq 0 ]
