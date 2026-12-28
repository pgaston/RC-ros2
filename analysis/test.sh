#!/bin/bash
# Checks the whole chain on two simulated drives whose true answers are known, with
# this checkout's URDF, in a temporary folder. About three minutes, in the desktop container.
set -euo pipefail
here="$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")"
RCCAR_DATA="$(mktemp -d)/data"; export RCCAR_DATA
trap 'rm -rf "$(dirname "$RCCAR_DATA")"' EXIT
lab="$here/lab"
set +u; source "$here/../install/setup.bash"; set -u
export PYTHONPATH="$here:$PYTHONPATH"
echo "== simulating two drives";  python3 "$here/tests/simulate.py" "$RCCAR_DATA"
"$lab" index
echo "== odometry, in real time"; "$lab" odom sim_a sim_b
"$lab" calib-import HEAD "$RCCAR_DATA/truth.json"
echo "== map and pairs";          "$lab" map sim_a sim_b;  "$lab" pairs sim_a sim_b
echo "== against the truth";      python3 "$here/tests/check.py" "$RCCAR_DATA"
if python3 -c 'import torch, transformers' 2>/dev/null; then
    echo "== training, on a tiny model"
    python3 "$here/tests/tiny_model.py" "$RCCAR_DATA/tiny" 2>/dev/null
    "$lab" train --name test --train sim_a --val sim_b --base "$RCCAR_DATA/tiny" --epochs 6 --width 252 --lr 2e-3 --unfreeze --workers 2
    "$lab" predict sim_b --name test --count 3
    echo "== export for the car"
    "$lab" export --name test
    "$lab" export --name stock --base "$RCCAR_DATA/tiny" --width 252
else echo "== no torch here: training not tested"; fi
if python3 -c 'import rerun' 2>/dev/null; then "$lab" view sim_a --save "$RCCAR_DATA/a.rrd"; fi
"$lab" list
echo "Everything that could be tested here works."
