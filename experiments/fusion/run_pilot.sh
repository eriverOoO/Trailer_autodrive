#!/usr/bin/env bash
set -e -o pipefail
tool_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
repository="$(cd "$tool_dir/../.." && pwd)"
cd "$repository"
: "${FUSION_PY:?Set FUSION_PY to the CPU experiment Python interpreter}"
: "${MOGE_PY:?Set MOGE_PY to the PyTorch CUDA interpreter}"
: "${MOGE_PYTHONPATH:?Set MOGE_PYTHONPATH to the pinned MoGe checkout and dependency directories}"
: "${MOGE_WEIGHTS:?Set MOGE_WEIGHTS to MoGe-2 ViT-S weights}"
: "${YOLO_WEIGHTS:?Set YOLO_WEIGHTS to the original ride-on detector ONNX}"
: "${ROS_WS:?Set ROS_WS to the built mvsim_slam_real workspace}"
run_dir="${1:-$tool_dir/runs/reproduction}"
mkdir -p "$run_dir"
run_dir="$(realpath "$run_dir")"
export OPENBLAS_NUM_THREADS=2 OMP_NUM_THREADS=4
source "$ROS_WS/tools/g6_env.bash"
export ROS_LOCALHOST_ONLY=1
python_args=()
if [ -n "${POINTDIT_OUTPUT:-}" ]; then
  python_args+=(--pointdit "$POINTDIT_OUTPUT")
fi
"$FUSION_PY" -u "$tool_dir/scene.py" "$run_dir" |& tee "$run_dir/scene.log"
PYTHONPATH="$MOGE_PYTHONPATH" "$MOGE_PY" -u "$tool_dir/moge_infer.py" \
  "$run_dir/sensors" "$run_dir/moge" "$MOGE_WEIGHTS" --fov 65 --tokens 600 |& tee "$run_dir/moge.log"
"$FUSION_PY" -u "$tool_dir/check_calibration.py" "$run_dir/sensors" "$run_dir/calibration_verification.json" \
  |& tee "$run_dir/calibration.log"
"$FUSION_PY" -u "$tool_dir/offline.py" "$run_dir" "$run_dir/result" \
  --yolo "$YOLO_WEIGHTS" --moge "$run_dir/moge" "${python_args[@]}" |& tee "$run_dir/offline.log"
"$FUSION_PY" -u "$tool_dir/closed_loop.py" "$run_dir" "$run_dir/result" |& tee "$run_dir/closed_loop.log"
"$FUSION_PY" "$tool_dir/report.py" "$run_dir" "$run_dir/result" "$run_dir/report" |& tee "$run_dir/report.log"
