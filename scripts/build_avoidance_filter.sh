#!/usr/bin/env bash
set -euo pipefail
avoidance_ws="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd -P)"
exec bwrap --die-with-parent --unshare-net --unshare-pid \
  --ro-bind / / --bind "$avoidance_ws" "$avoidance_ws" --tmpfs /tmp --dev /dev --proc /proc \
  --chdir "$avoidance_ws" --setenv ROBOT_OPTIMIZED_SANDBOX 1 bash -c '
    set -e
    source scripts/setup_env.sh
    cmake -S scripts/avoidance_filter -B runtime/avoidance_filter_build -DCMAKE_BUILD_TYPE=Release
    cmake --build runtime/avoidance_filter_build --target livox_custom_to_pointcloud -j2
  '
