#!/usr/bin/env bash
set -euo pipefail
dest="${1:?destination required}"
git clone https://github.com/BehaviorTree/BehaviorTree.ROS2.git "$dest"
git -C "$dest" checkout 6c6aa078ee7bc52fec98984bed4964556abf5beb
test "$(git -C "$dest" rev-parse HEAD)" = 6c6aa078ee7bc52fec98984bed4964556abf5beb
git -C "$dest" apply "$(dirname "$0")/patches/bt-lifecycle.patch"
# Build only the upstream library/interfaces, not its unrelated demonstrations.
touch "$dest/btcpp_ros2_samples/COLCON_IGNORE"
