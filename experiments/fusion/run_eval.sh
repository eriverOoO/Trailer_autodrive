#!/usr/bin/env bash
# Phase 2 arms (both modes) -> YOLO gate -> Phase 4 VO -> Phase 3 closed loop -> aggregation.
# Assumes phase2/run_all.sh has produced sensors, Cartographer output and model inference.
set -eo pipefail
cd "$(dirname "$0")"
source ./env.sh
R=$(ls -d runs/phase2/*_[0-9][0-9][0-9])
rm -f runs/phase2/*/arm_*.npz runs/phase2/*/arm_*.trace.npy
mkdir -p runs/phase2/results runs/phase3 runs/phase4
$FUSION_PY -m phase2.yolo_gate runs/phase2/yolo_gate.csv --runs $R > runs/phase2/yolo_gate.log 2>&1
$FUSION_PY -m phase2.arms runs/phase2/results --runs $R --thr .65 > runs/phase2/results/field.log 2>&1 &
$FUSION_PY -m phase2.arms runs/phase2/results --runs $R --thr .65 --no-camera-gate > runs/phase2/results/geometry.log 2>&1 &
$FUSION_PY -m phase2.arms runs/phase2/results --runs $R --thr .65 --arms D --moge vitl > runs/phase2/results/field_vitl.log 2>&1 &
$FUSION_PY -m phase2.arms runs/phase2/results --runs $R --thr .65 --arms D --moge vitl --no-camera-gate > runs/phase2/results/geometry_vitl.log 2>&1 &
$FUSION_PY -m phase4.visual_odometry runs/phase4/sim_vo.csv --runs $R > runs/phase4/sim_vo.log 2>&1 &
wait
echo "arms + vo done $(date +%T)"
( unset PYTHONPATH; source /opt/ros/humble/setup.bash
  export AMENT_PREFIX_PATH=$MAIN_CHECKOUT/mvsim_slam_real/install/real_parking:$AMENT_PREFIX_PATH
  rm -f runs/phase3/closed_loop.jsonl
  ls runs/phase2/*/arm_*_thr0.65.npz | xargs -P 8 -n 1 python3 phase3/closed_loop.py --timeout 90 2>/dev/null | grep '^{' >> runs/phase3/closed_loop.jsonl
  python3 reporting/aggregate.py )
echo "phase3 + aggregate done $(date +%T)"
