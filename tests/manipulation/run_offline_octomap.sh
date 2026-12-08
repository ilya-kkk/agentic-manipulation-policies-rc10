#!/usr/bin/env bash
# Run from anywhere with the existing RC10 image/install volume. Network
# disabled, source/install read-only, build and service confined to /tmp.
set -euo pipefail
repo=$(git -C "$(dirname "$0")" rev-parse --show-toplevel)
docker run --rm --network none --volumes-from "${RC10_BRIDGE_CONTAINER:-rc10_amp-amp-bridge-1}:ro" \
  -v "$repo/src:/ws/src:ro" -v "$repo/tests:/review/tests:ro" \
  --entrypoint bash "${RC10_IMAGE:-rc10_amp-rc10}" -ec '
    source /ws/install/setup.bash
    cd /tmp
    colcon build --base-paths /ws/src/rc10_collision_snapshot --packages-select rc10_collision_snapshot
    source /tmp/install/setup.bash
    export PYTHONPATH=/ws/src/amp_ros_bridge:/ws/src/rc10_examples:$PYTHONPATH
    python3 /review/tests/manipulation/offline_octomap_home.py'
