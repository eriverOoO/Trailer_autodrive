#!/usr/bin/env bash
# Regenerate Phase 2 end to end: survey sims -> Cartographer (both heights) -> YOLO / MoGe.
# Usage (from experiments/fusion):  bash phase2/run_all.sh        SKIP_SIMS=1 reuses sensors.
set -eo pipefail          # no -u: /opt/ros/humble/setup.bash reads unset variables
cd "$(dirname "$0")/.."
source ./env.sh
SCEN=${SCEN:-"tall low_car cones corridor lobby lighting occlusion reflective"}
SEEDS="101 202 303"
# artifacts/ is git-ignored, so worktrees lack the ONNX; fall back to the main checkout (read-only).
M=${RIDE_ON_ONNX:-$(cd ../.. && pwd)/artifacts/ride_on_detector/ride_on_yolo11n.onnx}
[ -f "$M" ] || M=$MAIN_CHECKOUT/artifacts/ride_on_detector/ride_on_yolo11n.onnx

if [ "${SKIP_SIMS:-0}" != 1 ]; then
  for s in $SCEN; do for seed in $SEEDS; do echo "$s $seed"; done; done |
    xargs -P 6 -n 2 sh -c '$FUSION_PY -m phase2.simulate $0 $1 runs/phase2/$0_$1 > runs/phase2/$0_$1.log 2>&1'
fi
echo "sims done $(date +%T)"

# Cartographer uses the ROS 2 system interpreter; keep the overlay PYTHONPATH out of it.
( unset PYTHONPATH; source /opt/ros/humble/setup.bash
  i=0; for d in $(for s in $SCEN; do ls -d runs/phase2/${s}_[0-9][0-9][0-9]; done); do for w in 687 30; do i=$((i+1)); echo "$d $w $((182+i))"; done; done |
    xargs -P 6 -n 3 sh -c 'python3 phase2/carto.py $0 --which $1 --domain $2 2>&1 | tail -1' > runs/phase2/carto_all.log ) &
CARTO=$!

for d in $(for s in $SCEN; do ls -d runs/phase2/${s}_[0-9][0-9][0-9]; done); do
  $FUSION_PY phase1/infer.py yolo $d/sensors --model "$M" --confidence .25 > /dev/null
  $FUSION_PY phase1/infer.py moge $d/sensors --tag vits --fov-x 56 > /dev/null
  $FUSION_PY phase1/infer.py moge $d/sensors --checkpoint $FUSION_CACHE/moge2-vitl.pt --tag vitl --fov-x 56 > /dev/null
done
echo "inference done $(date +%T)"
wait $CARTO
echo "carto done $(date +%T)"
