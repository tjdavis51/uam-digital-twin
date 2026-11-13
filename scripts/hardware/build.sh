#!/usr/bin/env bash
set -eo pipefail
# use a fresh terminal so the simulator's message overlay cannot leak into this build
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
support="$HOME/uam_px4_116_ws"
# verify the dependency identity rather than relying on its folder name
expected=392e831c1f659429ca83902e66820d7094591410
if [[ "$(git -C "$support/src/px4_msgs" rev-parse HEAD)" != "$expected" ]]; then
  echo 'unexpected hardware px4_msgs revision'; exit 1
fi
if [[ ! -s "$support/install/px4_msgs/lib/libpx4_msgs__rosidl_typesupport_introspection_cpp.so" ]]; then
  echo 'PX4 C++ type support is missing or empty; rebuild uam_px4_116_ws first'; exit 1
fi
source /opt/ros/jazzy/setup.bash
source "$support/install/setup.bash"
if [[ "$(ros2 pkg prefix px4_msgs)" != "$support/install/px4_msgs" ]]; then
  echo 'unexpected px4_msgs overlay'; exit 1
fi
cd "$root"
colcon --log-base log/hardware build --base-paths src --build-base build/hardware --install-base install/hardware --cmake-args -DCMAKE_BUILD_TYPE=Debug -DBUILD_TESTING=ON
