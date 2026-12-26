#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
run="reproduced-$(date +%Y%m%d-%H%M%S)"
mkdir "$run"
python3 -B verify.py
bash build_foam.sh
python3 -B cfd.py "$run/fixed-input" --duration 4
bash run_cfd.sh "$run/fixed-input" "$run/fixed-result"
python3 -B inspect_cfd.py "$run/fixed-result" --out "$run/evidence"
python3 -B overset.py "$run/one-input" --coupled --duration .105
bash run_overset.sh "$run/one-input" "$run/one-result"
python3 -B study.py "$run/integration" --integration
bash verify_ros.sh
echo "V0.2 output: $run"
