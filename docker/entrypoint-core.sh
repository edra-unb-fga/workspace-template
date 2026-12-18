#!/usr/bin/env bash
set -eo pipefail
source /opt/ros/lyrical/setup.bash
source /opt/reference/vendor-install/setup.bash
source /opt/reference/install/setup.bash
root="${REFERENCE_ROOT:-/opt/reference}"
if [[ "$root" != /opt/reference ]]; then
  overlay="${REFERENCE_OVERLAY:-$root/install-core}"
  test -r "$overlay/setup.bash" || { echo 'Run tools/demo dev-build before starting --dev' >&2; exit 2; }
  source "$overlay/setup.bash"
fi
set -u
export LD_LIBRARY_PATH="${LD_LIBRARY_PATH:-}:/usr/local/lib"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"
mkdir -p "${HOME:-/tmp/reference-home}"
scenario_file=/run/reference/scenario.json
test -r "$scenario_file"
readarray -t launch_selection < <(python3 - "$scenario_file" <<'PYLAUNCH'
import json, sys
d = json.load(open(sys.argv[1]))
print(d['launch']['package'])
print(d['launch']['file'])
PYLAUNCH
)
exec ros2 launch "${launch_selection[0]}" "${launch_selection[1]}"
