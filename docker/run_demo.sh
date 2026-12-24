#!/bin/bash
# TURTLMap on the public logs in real time, then the ATE against motion capture.
# Environment: RUNS (1) per log, LOGS ("1 2"), OUT (/out if writable, else a temporary folder); MAPPING=true also builds
# the Voxblox maps (<out>/log<N>/run<M>/mesh.ply, needs the logN_zed.bag files); see also run_log.sh
set -eo pipefail
here=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
data=${DATA:-/data}
if [ -z "${OUT:-}" ]; then if [ -w /out ]; then OUT=/out; else OUT=$(mktemp -d); fi; fi
for log in ${LOGS:-1 2}; do
    if [ ! -s "$data/log$log/log$log.bag" ]; then
        echo "[demo] $data/log$log/log$log.bag not found: run docker/fetch_data.sh first"
        echo "[demo] RESULT: FAIL"
        exit 1
    fi
done
for run in $(seq 1 "${RUNS:-1}"); do
    for log in ${LOGS:-1 2}; do bash "$here/run_log.sh" "$log" "$OUT/log$log/run$run" || true; done
done
if [ "${MAPPING:-false}" = true ]; then
    for log in ${LOGS:-1 2}; do python3 "$here/evaluate_map.py" "$data" "$OUT/log$log/run1" "$log" || true; done
fi
python3 "$here/evaluate.py" "$data" "$OUT"
