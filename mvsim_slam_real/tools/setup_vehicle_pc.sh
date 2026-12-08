#!/usr/bin/env bash
# Vehicle PC setup after `git pull`: build the workspace and check the parts that broke before.
# Safe to run again. Opens no device, starts no motor and changes no git state.
#
#   bash mvsim_slam_real/tools/setup_vehicle_pc.sh            # build + checks
#   bash mvsim_slam_real/tools/setup_vehicle_pc.sh --deps     # also rosdep install (needs sudo)
#   bash mvsim_slam_real/tools/setup_vehicle_pc.sh --camera   # also prepare the camera-aid detector
#                                                             # (uv, internet, several GB)
set -euo pipefail
WS="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
deps=false; camera=false
for arg in "$@"; do
  case "$arg" in
    --deps) deps=true ;;
    --camera) camera=true ;;
    *) echo "unknown option: $arg" >&2; exit 2 ;;
  esac
done
step() { printf '\n== %s\n' "$*"; }
cd "$WS"

step "ROS 2 Humble"
[ -f /opt/ros/humble/setup.bash ] || { echo 'ROS 2 Humble is not installed (/opt/ros/humble).' >&2; exit 1; }
set +u; source /opt/ros/humble/setup.bash; set -u
command -v colcon >/dev/null || { echo 'colcon is missing (sudo apt install python3-colcon-common-extensions).' >&2; exit 1; }

if $deps; then
  step "rosdep"
  rosdep install --from-paths src --ignore-src --rosdistro humble -r -y
fi

step "YDLidar SDK"
if [ -d third_party/ydlidar_sdk_install ]; then
  echo 'already installed'
else
  cmake -S third_party/YDLidar-SDK -B third_party/YDLidar-SDK/build \
    -DCMAKE_BUILD_TYPE=Release -DBUILD_EXAMPLES=OFF \
    -DCMAKE_INSTALL_PREFIX="$WS/third_party/ydlidar_sdk_install"
  cmake --build third_party/YDLidar-SDK/build --parallel
  cmake --install third_party/YDLidar-SDK/build
fi

step "colcon build"
# A pytest run leaves launch/__pycache__, which the bringup package refuses to install.
rm -rf src/mvsim_slam_real_bringup/launch/__pycache__
set +u; source tools/g6_env.bash; set -u
colcon build --base-paths src --symlink-install
set +u; source install/setup.bash; set -u

step "planner/controller native library"
# A libnative.so without steering_rollout_native makes auto parking fail at start.
# The nodes load the installed copy; a hand-built copy in src is used only by tests run from src.
stale=0
while IFS= read -r lib; do
  if nm -D "$lib" 2>/dev/null | grep -q steering_rollout_native; then
    echo "OK   $lib"
  elif [[ "$lib" == "$WS/src/"* ]]; then
    echo "OLD  $lib (used only by tests from src; rebuild it or remove it by hand)"
  else
    echo "OLD  $lib"; stale=1
  fi
done < <(find "$WS/src" "$WS/install" -name libnative.so 2>/dev/null)
[ "$stale" = 0 ] || { echo 'An installed libnative.so is out of date; rebuild real_parking.' >&2; exit 1; }
step "system Python modules (nodes and GUI run on /usr/bin/python3)"
missing=$(PYTHONNOUSERSITE=1 /usr/bin/python3 - <<'PY'
import importlib
needed = {'numpy': 'python3-numpy', 'scipy': 'python3-scipy', 'yaml': 'python3-yaml',
          'cv2': 'python3-opencv', 'tkinter': 'python3-tk', 'serial': 'python3-serial'}
missing = []
for module, package in needed.items():
    try:
        importlib.import_module(module)
    except ImportError:
        missing.append(package)
print(' '.join(missing))
PY
)
if [ -n "$missing" ]; then
  echo "missing: $missing" >&2
  echo "install with: sudo apt install $missing fonts-noto-cjk" >&2
  exit 1
fi
echo 'OK'

# Load the native library the way the nodes do (installed real_parking, bootstrap paths).
PYTHONNOUSERSITE=1 /usr/bin/python3 - <<'PY'
from real_parking import bootstrap
bootstrap.load()
import native
native.LIB.steering_rollout_native
print('native library loads:', native._library)
PY

step "launch files"
for launch in two_structure_parking_test.launch.py real_parking.launch.py; do
  ros2 launch mvsim_slam_real_bringup "$launch" --show-args >/dev/null && echo "OK   $launch"
done

if $camera; then
  step "camera-aid detector"
  bash tools/prepare_ride_on_runtime.sh
fi

step "done"
cat <<'TODO'
Not done by this script (do these by hand):
- Arduino: upload src/control/driving/driving.ino from this checkout (300 ms command timeout).
- First motor run: wheels up, 실차 출력 허용 off first, record /tf.
- GUI: bash tools/run_two_structure_gui.sh (or tools/install_two_structure_gui_shortcut.sh once).
TODO
