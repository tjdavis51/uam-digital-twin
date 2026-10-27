#!/usr/bin/env bash
set -euo pipefail

# locate the repository relative to this script, not the terminal directory
SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd -- "$SCRIPT_DIR/.." && pwd)"
# shellcheck source=../config/versions.env
source "$REPO_ROOT/config/versions.env"

# the ROS packages require Ubuntu with the configured ROS distribution
if [[ ! -f "/opt/ros/${UAM_ROS_DISTRO}/setup.bash" ]]; then
  printf 'ROS %s is required. For the standalone core use scripts/test_workbench.sh.\n' "$UAM_ROS_DISTRO" >&2
  exit 1
fi

# ros setup scripts may reference unset variables, so temporarily relax that check
set +u

# load ROS first, then the pinned PX4 message support overlay
source "/opt/ros/${UAM_ROS_DISTRO}/setup.bash"
# the PX4 adapters need px4_msgs from our pinned support workspace
if [[ -f "$UAM_ROS_WS/install/setup.bash" ]]; then
  source "$UAM_ROS_WS/install/setup.bash"
fi

# restore strict shell behavior for our own commands
set -u
cd "$REPO_ROOT"

# keep project build products separate from the third-party support workspace
colcon --log-base log/project build --base-paths src   --build-base build/project --install-base install/project   --cmake-args -DCMAKE_BUILD_TYPE=Debug -DBUILD_TESTING=ON
