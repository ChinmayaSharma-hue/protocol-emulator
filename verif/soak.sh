#!/bin/sh
# Long differential soak: JOBS parallel lock-step runs (RTL vs model), each with its own
# seed, build directory and coverage file; then merges coverage.
#   verif/soak.sh [JOBS] [SCENARIOS_PER_JOB] [CYCLES_PER_SCENARIO] [FIRST_SEED]
set -u
ROOT=$(cd "$(dirname "$0")/.." && pwd)
JOBS=${1:-4}; SCEN=${2:-50}; CYC=${3:-20000}; SEED0=${4:-$(date +%s)}
OUT="$ROOT/verif/soak_out"
mkdir -p "$OUT"
export PATH="$ROOT/.venv/bin:$PATH"
cd "$ROOT/test" || exit 1
pids=""
j=0
while [ $j -lt "$JOBS" ]; do
  s=$((SEED0 + j))
  ( PEMU_SEED=$s PEMU_SCENARIOS=$SCEN PEMU_CYCLES=$CYC PEMU_COV_OUT="$OUT/cov_$s.json" \
    PEMU_MISMATCH_LOG="$OUT/mismatch_$s.log" \
    make COCOTB_TEST_MODULES=test_diff COCOTB_PLUSARGS=+nodump \
         SIM_BUILD=sim_build/soak_$j COCOTB_RESULTS_FILE="$OUT/results_$s.xml" \
         > "$OUT/log_$s.txt" 2>&1
    if grep -q "FAIL=0" "$OUT/log_$s.txt"; then echo "seed $s: PASS"; else echo "seed $s: FAIL (see $OUT/log_$s.txt)"; fi
  ) &
  pids="$pids $!"
  j=$((j + 1))
done
wait $pids
python "$ROOT/verif/cov_merge.py" "$OUT"/cov_*.json
grep -h "PASS:" "$OUT"/log_*.txt | sed 's/.*PASS:/PASS:/' 
