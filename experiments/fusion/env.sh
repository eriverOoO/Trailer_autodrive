# Source this file before running the fusion experiment scripts.
# Extra packages live in overlay directories so existing virtualenvs stay unchanged.
# Override FUSION_CACHE / FUSION_PY when the cache or interpreter lives elsewhere.
export FUSION_CACHE="${FUSION_CACHE:-$HOME/fusion_model_cache}"
export FUSION_PY="${FUSION_PY:-python3}"   # set to an interpreter with CUDA torch (>= 2.x)
export BLENDER="${BLENDER:-$FUSION_CACHE/blender/blender-4.2.3-linux-x64/blender}"
FUSION_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
FUSION_WS="$(cd "$FUSION_DIR/../.." && pwd)/mvsim_slam_real/src"
export FUSION_DIR FUSION_WS
# Main checkout that holds the git-ignored artifacts/ and the built install/ (worktrees lack both).
export MAIN_CHECKOUT="${MAIN_CHECKOUT:-$(cd "$FUSION_DIR/../.." && pwd)}"
export PYTHONPATH="$FUSION_DIR:$FUSION_CACHE/fusion_deps:$FUSION_CACHE/MoGe:$FUSION_CACHE/hf_deps:$FUSION_CACHE/deps:$FUSION_CACHE/ml_deps:$FUSION_WS/camera_perception_pkg:$FUSION_WS/real_parking:$FUSION_WS/real_parking/real_parking/vendor${PYTHONPATH:+:$PYTHONPATH}"
export MOGE_CHECKPOINT="${MOGE_CHECKPOINT:-$FUSION_CACHE/moge2-vits.pt}"
export POINTDIT_REPO="${POINTDIT_REPO:-$FUSION_CACHE/pointdit}"
export DINOV3_WEIGHTS_DIR="${DINOV3_WEIGHTS_DIR:-$FUSION_CACHE/pointdit/pretrained/dinov3}"
