#!/usr/bin/env bash
set -euo pipefail
version="$(dpkg-query -W -f='${Version}' ros-jazzy-behaviortree-cpp)"
if [[ ! "$version" =~ ^4\.(10|11)\. ]]; then
  echo "Unsupported ros-jazzy-behaviortree-cpp version '$version' (expected 4.10.* or 4.11.*)" >&2
  exit 1
fi
echo "Verified ros-jazzy-behaviortree-cpp=$version"
