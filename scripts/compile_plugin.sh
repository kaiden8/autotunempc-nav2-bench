#!/usr/bin/env bash
# Compile the vendored v1.5.0 autotunempc_cpp_controller Nav2 plugin and
# Apache-2.0 lidar_obstacle_tracker_cpp node into a colcon overlay workspace.
#
# Standalone usage (inside autotunempc-nav2-bench:jazzy-barn container):
#   bash scripts/compile_plugin.sh
#   bash scripts/compile_plugin.sh [exported_pkg_parent] [ws_dir]
set -euo pipefail

BENCH_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
PKG_PARENT="${1:-${BENCH_ROOT}/vendor/barn_jackal_v1.5.0}"
WS="${2:-${BENCH_ROOT}/ws/jazzy}"

SRC_PKG="${PKG_PARENT}/autotunempc_cpp_controller"
if [[ ! -d "${SRC_PKG}" ]]; then
  SRC_PKG="${PKG_PARENT}"
fi
if [[ ! -f "${SRC_PKG}/CMakeLists.txt" ]]; then
  echo "missing CMakeLists.txt under ${PKG_PARENT}" >&2
  exit 1
fi

TRACKER_PKG="${BENCH_ROOT}/src/lidar_obstacle_tracker_cpp"
if [[ ! -f "${TRACKER_PKG}/CMakeLists.txt" ]]; then
  echo "missing CMakeLists.txt under ${TRACKER_PKG}" >&2
  exit 1
fi

mkdir -p "${WS}/src"
rm -rf "${WS}/src/autotunempc_cpp_controller" "${WS}/src/lidar_obstacle_tracker_cpp"
cp -a "${SRC_PKG}" "${WS}/src/autotunempc_cpp_controller"
cp -a "${TRACKER_PKG}" "${WS}/src/lidar_obstacle_tracker_cpp"

# ROS setup.bash references optional unset vars; keep nounset off while sourcing.
set +u
# shellcheck disable=SC1091
source "/opt/ros/${ROS_DISTRO:-jazzy}/setup.bash"
set -u

cd "${WS}"
colcon build --packages-select autotunempc_cpp_controller lidar_obstacle_tracker_cpp \
  --cmake-args \
    -DCMAKE_BUILD_TYPE=Release \
    -DAUTOTUNEMPC_USE_ACADOS=ON \
    -DAUTOTUNEMPC_BUILD_NAV2_PLUGIN=ON \
    -DCMAKE_CXX_FLAGS="-Wall -Wextra -Werror" \
    -DCMAKE_C_FLAGS="-Wall -Wextra"
echo "compiled autotunempc_cpp_controller and lidar_obstacle_tracker_cpp in ${WS}"
