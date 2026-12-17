#!/usr/bin/env bash
set -eo pipefail
source /opt/ros/jazzy/setup.bash
source /opt/reference/vendor-install/setup.bash
source /opt/reference/vision-install/setup.bash
source /opt/reference/install/setup.bash
if [[ "${REFERENCE_ROOT:-/opt/reference}" != /opt/reference && -r "${REFERENCE_ROOT}/install/setup.bash" ]]; then
  source "${REFERENCE_ROOT}/install/setup.bash"
fi
set -u
export PATH="${REFERENCE_ROOT:-/opt/reference}/tools/bin:${PATH}"
export GZ_CONFIG_PATH="${GZ_CONFIG_PATH:-}:/usr/share/gz"
export LD_LIBRARY_PATH="${LD_LIBRARY_PATH:-}:/usr/local/lib"
exec "$@"
