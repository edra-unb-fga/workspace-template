#!/usr/bin/env bash
set -eo pipefail
source /opt/ros/lyrical/setup.bash
if [[ -r /opt/reference/vendor-install/setup.bash ]]; then
  source /opt/reference/vendor-install/setup.bash
fi
if [[ -r /opt/reference/install/setup.bash ]]; then
  source /opt/reference/install/setup.bash
fi
if [[ "${REFERENCE_ROOT:-/opt/reference}" != /opt/reference ]]; then
  overlay="${REFERENCE_OVERLAY:-}"
  if [[ -z "$overlay" ]]; then
    if [[ -r /opt/reference/vendor-install/setup.bash ]]; then
      overlay="${REFERENCE_ROOT}/install-core"
    elif [[ -d /opt/px4 ]]; then
      overlay="${REFERENCE_ROOT}/install-sim"
    fi
  fi
  if [[ -n "$overlay" && -r "${overlay}/setup.bash" ]]; then
    source "${overlay}/setup.bash"
  fi
fi
set -u
_gz_bin_dir="${REFERENCE_ROOT:-/opt/reference}/tools/bin"
if [[ -d "$_gz_bin_dir" && -d /opt/px4 ]]; then
  export PATH="${_gz_bin_dir}:${PATH}"
  export GZ_CONFIG_PATH="${GZ_CONFIG_PATH:-}:/usr/share/gz"
fi
export LD_LIBRARY_PATH="${LD_LIBRARY_PATH:-}:/usr/local/lib"
exec "$@"
