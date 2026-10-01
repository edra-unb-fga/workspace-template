#!/usr/bin/env bash
set -eo pipefail
source /opt/ros/jazzy/setup.bash
source /opt/reference/install/setup.bash
set -u
export GZ_CONFIG_PATH="${GZ_CONFIG_PATH:-}:/usr/share/gz"
export LD_LIBRARY_PATH="${LD_LIBRARY_PATH:-}:/usr/local/lib"
exec "$@"
