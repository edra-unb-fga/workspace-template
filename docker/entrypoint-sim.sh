#!/usr/bin/env bash
set -eo pipefail
# An earlier start in this container must not count as this one being ready.
rm -f /tmp/reference-sim-ready
fail() { # <message> [exit code]. tools/demo shows the lines with this label when startup fails.
  echo "edra-startup-error: $1" >&2
  exit "${2:-1}"
}
# shellcheck disable=SC1091
source "${REFERENCE_PLATFORM_ROOT:-/opt/reference}/docker/env.sh"
set -u
root="${REFERENCE_PLATFORM_ROOT:-/opt/reference}"
if [[ -f /opt/reference/platform-meta.json ]]; then
  expected_px4=$(python3 -I -c 'import json; print(json.load(open("/opt/reference/platform-meta.json")).get("px4_binary_sha256", ""))') || exit 2
  if [[ -n "$expected_px4" ]]; then
    actual_px4=$(sha256sum /opt/px4/build/px4_sitl_default/bin/px4) || exit 2
    if [[ "${actual_px4%% *}" != "$expected_px4" ]]; then
      fail "PX4 binary SHA256 mismatch: expected $expected_px4, actual ${actual_px4%% *}" 2
    fi
  fi
fi
rm -rf /tmp/reference-bridge.yaml /tmp/reference-px4 /tmp/reference-assets
_gz_bin_dir="${root}/tools/bin"
export PATH="${_gz_bin_dir}:${PATH}"
export GZ_CONFIG_PATH="${GZ_CONFIG_PATH:-}:/usr/share/gz"
export LD_LIBRARY_PATH="${LD_LIBRARY_PATH:-}:/usr/local/lib"
scenario_file=/run/reference/scenario.json
test -r "$scenario_file"
readarray -t settings < <(python3 - "$scenario_file" <<'PY'
import json, sys
from ament_index_python.packages import get_package_share_directory
d = json.load(open(sys.argv[1]))
vehicle = d['vehicle']
sim = vehicle['simulation']
print(sim['model'])
print(sim['airframe'])
print(d['world'])
print(d.get('max_rtf', 1.0))
print(bool(d.get('evaluation', {}).get('ground_truth', False)))
print(bool(d['graphics']['rviz']))
print(get_package_share_directory('reference_sim'))
# Every ROS topic of the vehicle's cameras.
print(*(value for camera in vehicle['cameras'].values() for key, value in camera.items() if key.endswith('_topic')))
print(any('equidistant_hfov_rad' in camera for camera in vehicle['cameras'].values()))
PY
)
export PX4_SIM_MODEL="gz_${settings[0]}"
export PX4_SYS_AUTOSTART="${settings[1]}"
export PX4_GZ_WORLD="${settings[2]}"
max_rtf="${settings[3]}" ground_truth="${settings[4]}" rviz="${settings[5]}" reference_sim="${settings[6]}"
read -ra camera_topics <<< "${settings[7]}"
# PX4's startup script writes PX4_PARAM_* before it starts any flight code. Ours are checked later, others would not be.
if [[ -n "${!PX4_PARAM_*}" ]]; then
  echo "Ignored PX4 settings from the environment: ${!PX4_PARAM_*}"
  unset "${!PX4_PARAM_@}"
fi
px4_settings=$(python3 "$root/tools/px4_settings.py" env "$scenario_file")
while read -r setting; do export "${setting?}"; done <<< "$px4_settings"
# PX4's startup script also takes its ROS domain from here.
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"
export GZ_SIM_RESOURCE_PATH="$reference_sim/gz/worlds:$reference_sim/gz/models:/opt/px4/Tools/simulation/gz/models:/opt/px4/Tools/simulation/gz/worlds:${GZ_SIM_RESOURCE_PATH:-}"
# Start Gazebo ourselves using the configured assets; PX4 attaches through its
# supported standalone simulator mode and still spawns the vehicle.
export PX4_GZ_STANDALONE=1
export GZ_SIM_SERVER_CONFIG_PATH=/opt/px4/Tools/simulation/gz/server.config
export GZ_SIM_SYSTEM_PLUGIN_PATH="/opt/px4/build/px4_sitl_default/src/modules/simulation/gz_plugins:${GZ_SIM_SYSTEM_PLUGIN_PATH:-}"
export PX4_GZ_MODELS=/opt/px4/Tools/simulation/gz/models
world_file=$(python3 "$root/tools/prepare_sim.py" "$scenario_file")
resource_paths=$(python3 -c 'import json; print(":".join(json.load(open("/tmp/reference-assets/resolved.json"))["resource_paths"]))')
export PX4_GZ_MODELS=/tmp/reference-assets/models
export GZ_SIM_RESOURCE_PATH="/tmp/reference-assets/models:/tmp/reference-assets/worlds:${resource_paths:+$resource_paths:}$GZ_SIM_RESOURCE_PATH"
PX4_GZ_MODEL_POSE="$(python3 - "$scenario_file" <<'PYPOSE'
import json, sys
print(','.join(map(str, json.load(open(sys.argv[1])).get('spawn_pose_enu', [0, 0, 0, 0, 0, 0]))))
PYPOSE
)"
export PX4_GZ_MODEL_POSE
test -r "$world_file"
export PX4_GZ_SIM_RENDER_ENGINE=ogre2
if [[ "${REFERENCE_HEADLESS:-1}" == 1 ]]; then
  export HEADLESS=1 GZ_SIM_HEADLESS_RENDERING=1
else
  unset HEADLESS GZ_SIM_HEADLESS_RENDERING
fi
pids=()
names=()
started() { pids+=("$!"); names+=("$1"); } # call it right after a command that ends in &
stopped_part() { # says which part stopped, or fails if all are running
  local i
  for i in "${!pids[@]}"; do
    if ! kill -0 "${pids[i]}" 2>/dev/null; then echo "${names[i]} stopped. tools/demo logs shows its output"; return; fi
  done
  return 1
}
cleanup_done=0
stop_all() {
  if (( cleanup_done )); then return; fi
  cleanup_done=1
  rm -f /tmp/reference-sim-ready /tmp/reference-bridge.yaml
  for pid in "${pids[@]}"; do
    pkill -TERM -P "$pid" 2>/dev/null || true
    kill -TERM "$pid" 2>/dev/null || true
  done
  local deadline=$((SECONDS + 8))
  while (( SECONDS < deadline )); do
    local alive=0
    for pid in "${pids[@]}"; do
      if kill -0 "$pid" 2>/dev/null; then
        alive=1
        break
      fi
    done
    if (( ! alive )); then break; fi
    sleep 0.2
  done
  for pid in "${pids[@]}"; do
    pkill -KILL -P "$pid" 2>/dev/null || true
    kill -KILL "$pid" 2>/dev/null || true
  done
  wait 2>/dev/null || true
}
on_signal() {
  stop_all
  exit 143
}
trap stop_all EXIT
trap on_signal INT TERM
mkdir -p "${HOME:-/tmp/reference-home}"
gz_args=(--render-engine ogre2 -r -s)
if [[ "${REFERENCE_HEADLESS:-1}" == 1 ]]; then gz_args+=(--headless-rendering); fi
gz sim "${gz_args[@]}" "$world_file" & started Gazebo
if [[ "${REFERENCE_HEADLESS:-1}" == 0 ]]; then
  gz sim -g --gui-config /tmp/reference-assets/gui.config & started 'The Gazebo window'
fi
# A fresh writable PX4 state also works for the unprivileged development UID.
mkdir -p /tmp/reference-px4
cp -a /opt/px4/build/px4_sitl_default/rootfs/. /tmp/reference-px4/
cd /tmp/reference-px4
# Write ULog directly to the mount. Neither landing nor shutdown waits for a copy.
python3 "$root/tools/bin/px4_logs.py" /artifacts || echo "PX4 log setup failed" >&2
px4_bin=/opt/px4/build/px4_sitl_default/bin
# umask: the checkout's owner must be able to delete the log folders that PX4 makes as root.
(umask 0; exec "$_gz_bin_dir/gz-env" "$px4_bin/px4" -d -w /tmp/reference-px4 /opt/px4/build/px4_sitl_default/etc) & started PX4
px4_pid=$!
wait_for() { # <check> <message when it never passes>
  local part
  for _ in {1..180}; do
    if part=$(stopped_part); then fail "$part"; fi
    if "$1"; then return; fi
    sleep 0.5
  done
  fail "$2"
}
px4_started() { # The startup script is PX4's only child process. It starts the position controller.
  local found=0
  pgrep -P "$px4_pid" >/dev/null || found=$?
  # 1 means that there is none. Anything else above 0 is a broken pgrep.
  ((found == 1)) && "$_gz_bin_dir/gz-env" "$px4_bin/px4-mc_pos_control" status >/dev/null 2>&1
}
px4_connected() {
  "$_gz_bin_dir/gz-env" "$px4_bin/px4-uxrce_dds_client" status 2>/dev/null | grep -q 'Running, connected'
}
wait_for px4_started 'PX4 did not finish its startup script'
"$_gz_bin_dir/gz-env" python3 "$root/tools/px4_settings.py" check "$scenario_file"
# ROS reaches PX4 only from here on, so nothing can fly on settings that were not checked.
MicroXRCEAgent udp4 -p 8888 & started 'The link between PX4 and ROS (MicroXRCEAgent)'
wait_for px4_connected 'PX4 did not connect to ROS (MicroXRCEAgent)'
if [[ "$max_rtf" != 1.0 ]]; then
  physics_result=$(gz service -s "/world/$PX4_GZ_WORLD/set_physics" \
    --reqtype gz.msgs.Physics --reptype gz.msgs.Boolean --timeout 5000 \
    --req "real_time_factor: $max_rtf")
  if [[ "$physics_result" != *'data: true'* ]]; then
    fail "Gazebo rejected real-time-factor cap $max_rtf: $physics_result"
  fi
  echo "Gazebo real-time-factor cap: $max_rtf"
fi
# The simulator sidecar owns Gazebo bridges and RViz; core owns the ROS application graph.
ros2 run ros_gz_bridge parameter_bridge '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock' & started 'The clock bridge'
if ((${#camera_topics[@]})); then
  if [[ "${settings[8]}" == True ]]; then
    python3 "$root/tools/bridge.py" /tmp/reference-assets/resolved.json --calibrate & started 'Fisheye calibration'
  fi
  python3 "$root/tools/bridge.py" /tmp/reference-assets/resolved.json & started 'The camera bridge'
fi
if [[ "$ground_truth" == True ]]; then
  ros2 run ros_gz_bridge parameter_bridge '/evaluation/vehicle_pose@geometry_msgs/msg/PoseStamped[gz.msgs.Pose' & started 'The ground truth bridge'
fi
if [[ "${REFERENCE_HEADLESS:-1}" == 0 && "$rviz" == True ]]; then
  ros2 launch reference_bringup inspect.launch.py & started RViz
fi
required_topics=('/clock' "${camera_topics[@]}")
if [[ "$ground_truth" == True ]]; then
  required_topics+=('/evaluation/vehicle_pose')
fi
bridge_ready=0
missing_topics=("${required_topics[@]}")
bridge_deadline=$((SECONDS + 90))
while (( SECONDS < bridge_deadline )); do
  if part=$(stopped_part); then fail "$part"; fi
  if (( ! ${#camera_topics[@]} )) || [[ -s /tmp/reference-bridge.yaml ]]; then
    if active_topics=$(timeout 10 ros2 topic list --no-daemon --spin-time 0.5 2>/dev/null); then
      missing_topics=()
      for topic in "${required_topics[@]}"; do
        if ! grep -Fxq "$topic" <<<"$active_topics"; then
          missing_topics+=("$topic")
        fi
      done
      if (( ${#missing_topics[@]} == 0 )); then
        bridge_ready=1
        break
      fi
    fi
  fi
  sleep 1
done
if (( ! bridge_ready )); then
  fail "Simulator bridges did not become ready (missing: ${missing_topics[*]:-/tmp/reference-bridge.yaml or ros2 topic list})"
fi
touch /tmp/reference-sim-ready
while true; do
  if part=$(stopped_part); then echo "$part" >&2; exit 1; fi
  sleep 2
done
