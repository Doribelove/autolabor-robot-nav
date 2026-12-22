#!/usr/bin/env bash
# Isolated build only: no ROS master, production deployment or vehicle access.
set -euo pipefail
hybrid_ws="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd -P)"
mkdir -p "$hybrid_ws/runtime/global_hybrid_tmp"
exec bwrap --die-with-parent --unshare-net --unshare-pid --ro-bind / / \
  --bind "$hybrid_ws" "$hybrid_ws" --bind "$hybrid_ws/runtime/global_hybrid_tmp" /tmp \
  --dev /dev --proc /proc --chdir "$hybrid_ws" --setenv ROBOT_OPTIMIZED_SANDBOX 1 bash -c '
    set -e
    source scripts/setup_env.sh
    export CMAKE_PREFIX_PATH="$PWD/devel:$PWD/../robot_j6m_ws_navigation_20260907/devel:$CMAKE_PREFIX_PATH"
    exec catkin_make --build runtime/global_hybrid_build -DCATKIN_DEVEL_PREFIX="$PWD/runtime/global_hybrid_devel" \
      -DCATKIN_WHITELIST_PACKAGES=autolabor_coverage -DCATKIN_ENABLE_TESTING=ON \
      -DCMAKE_BUILD_TYPE=Release -j2 -l2
  '
