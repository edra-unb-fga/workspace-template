#!/usr/bin/env bash
set -eo pipefail
# shellcheck disable=SC1091
source "${REFERENCE_PLATFORM_ROOT:-/opt/reference}/docker/env.sh"
set -u
export LD_LIBRARY_PATH="${LD_LIBRARY_PATH:-}:/usr/local/lib"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"
mkdir -p "${HOME:-/tmp/reference-home}"
scenario_file=/run/reference/scenario.json
# On a drone nothing prepares the run record beforehand, and there is no simulator to give the time.
if [[ -n "${EDRA_DRONE_SCENARIO:-}" ]]; then
  mkdir -p "$(dirname "$scenario_file")"
  python3 "${REFERENCE_PLATFORM_ROOT:-/opt/reference}/tools/scenario.py" "$EDRA_DRONE_SCENARIO" --drone \
    ${EDRA_DRONE_VEHICLE:+--vehicle "$EDRA_DRONE_VEHICLE"} > "$scenario_file.new"
  mv "$scenario_file.new" "$scenario_file" # whole or not there: a mission command reads it at any time
fi
test -r "$scenario_file"
readarray -t launch_selection < <(python3 - "$scenario_file" <<'PYLAUNCH'
import json, sys
d = json.load(open(sys.argv[1]))
print(d['launch']['package'])
print(d['launch']['file'])
if not d.get('use_sim_time', True):
    print('use_sim_time:=false')
PYLAUNCH
)
exec ros2 launch "${launch_selection[@]}"
