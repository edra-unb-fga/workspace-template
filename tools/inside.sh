#!/usr/bin/env bash
set -eo pipefail
source /opt/ros/lyrical/setup.bash
if [[ -r /opt/reference/vendor-install/setup.bash ]]; then
  source /opt/reference/vendor-install/setup.bash
fi
if [[ -r /opt/reference/install/setup.bash ]]; then
  source /opt/reference/install/setup.bash
fi
if [[ "${REFERENCE_ROOT:-/opt/reference}" != /opt/reference && -r "${REFERENCE_ROOT}/install/setup.bash" ]]; then
  source "${REFERENCE_ROOT}/install/setup.bash"
fi
set -u
_gz_bin_dir="${REFERENCE_ROOT:-/opt/reference}/tools/bin"
if [[ -d "$_gz_bin_dir" ]]; then
  export PATH="${_gz_bin_dir}:${PATH}"
  export GZ_CONFIG_PATH="${GZ_CONFIG_PATH:-}:/usr/share/gz"
fi
export LD_LIBRARY_PATH="${LD_LIBRARY_PATH:-}:/usr/local/lib"
exec "$@"
