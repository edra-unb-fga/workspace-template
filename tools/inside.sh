#!/usr/bin/env bash
set -eo pipefail
# shellcheck disable=SC1091
source "${REFERENCE_PLATFORM_ROOT:-/opt/reference}/docker/env.sh"
set -u
export PYTHONPATH="${REFERENCE_PLATFORM_ROOT:-/opt/reference}/tools${PYTHONPATH:+:$PYTHONPATH}"
if [[ "$EDRA_SERVICE" == sim ]]; then
  export PATH="${REFERENCE_PLATFORM_ROOT:-/opt/reference}/tools/bin:${PATH}"
  export GZ_CONFIG_PATH="${GZ_CONFIG_PATH:-}:/usr/share/gz"
fi
export LD_LIBRARY_PATH="${LD_LIBRARY_PATH:-}:/usr/local/lib"
exec "$@"
