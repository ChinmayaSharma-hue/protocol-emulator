#!/usr/bin/env bash
# Run SymbiYosys jobs with the local oss-cad-suite toolchain.
# Usage: formal/run.sh <job.sby relative to formal/> [task ...]
#        formal/run.sh all        # every formal/<job>/<job>.sby
set -euo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
OSS="${OSS_CAD_SUITE:-$HOME/tools/oss-cad-suite}"
if [ -d "$OSS/bin" ]; then export PATH="$OSS/bin:$PATH"; fi
command -v sby >/dev/null || { echo "sby not found; see formal/README.md"; exit 1; }
cd "$HERE"
if [ "${1:-}" = "all" ]; then
  rc=0
  while IFS= read -r j; do
    echo "=== $j"; ( cd "$(dirname "$j")" && sby -f "$(basename "$j")" ) || rc=1
  done < <(find . -mindepth 2 -maxdepth 2 -name '*.sby' | sort)   # job files only, not <job>_<task>/config.sby
  exit $rc
fi
job="$1"; shift
cd "$(dirname "$job")" && sby -f "$(basename "$job")" "$@"
