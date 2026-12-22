#!/usr/bin/env bash
# ROS and colcon setup files are only available inside the runtime images.
# shellcheck disable=SC1091
if [[ "${BASH_SOURCE[0]}" == "$0" ]]; then
  echo 'Source docker/env.sh instead of executing it' >&2
  exit 2
fi

_edra_source_setups() {
  # Restore the caller's shell options on return, including on setup failure.
  local -
  set +u
  source /opt/ros/lyrical/setup.bash || return
  if [[ -r /opt/reference/vendor-install/setup.bash ]]; then
    source /opt/reference/vendor-install/setup.bash || return
  fi
  if [[ -r /opt/reference/install/setup.bash ]]; then
    source /opt/reference/install/setup.bash || return
  fi
  if [[ -r /opt/overlay/install/setup.bash ]]; then
    source /opt/overlay/install/setup.bash || return
  fi
}

if _edra_source_setups; then
  unset -f _edra_source_setups
else
  _edra_env_rc=$?
  unset -f _edra_source_setups
  return "$_edra_env_rc"
fi
