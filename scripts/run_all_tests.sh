#!/usr/bin/env bash
set -euo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
set +u
source /opt/ros/jazzy/setup.bash
set -u

cd "${REPO_ROOT}/ros2_ws"
colcon build --symlink-install

if [ -d "${REPO_ROOT}/ros2_ws/install" ] && [ -f "${REPO_ROOT}/ros2_ws/install/setup.bash" ]; then
  set +u
  source "${REPO_ROOT}/ros2_ws/install/setup.bash"
  set -u
fi

if ls -d "${REPO_ROOT}/ros2_ws/src"/*/ >/dev/null 2>&1; then
  colcon test --event-handlers console_direct+
  colcon test-result --verbose
else
  echo "No packages in ros2_ws/src yet; colcon build succeeded."
fi
