#!/bin/bash
# Runs both programs, keeps their CSV output in $OUT and evaluates it.
# MAX_N: largest data set (1000000 adds the comparison with Table II).
set -eo pipefail
load() { cut -d' ' -f1-3 /proc/loadavg; }
start=$SECONDS
echo "[demo] exhaustive search up to N = $MAX_N, load: $(load)"
verify_exact "$MAX_N" "$REPS" > "$OUT/exact.csv"
echo "[demo] incremental index under churn, load: $(load)"
verify_incremental > "$OUT/churn.csv" || echo "[demo] verify_incremental reports an error"
echo "[demo] done in $((SECONDS - start)) s, load: $(load)"
python3 "$(dirname "$0")/check_results.py" "$OUT"
