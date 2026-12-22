#!/usr/bin/env bash
set -eo pipefail
# shellcheck disable=SC1091
source "${REFERENCE_PLATFORM_ROOT:-/opt/reference}/docker/env.sh"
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
