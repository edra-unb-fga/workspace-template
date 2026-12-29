#!/usr/bin/env bash
# Run via the core image's inside.sh with the checkout mounted read-only.
set -euo pipefail

script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
checkout_root="${1:-$script_dir/..}"
python3 - "$script_dir" "$checkout_root" <<'PY'
import os
from pathlib import Path
import sys

script_dir = Path(sys.argv[1])
checkout_root = Path(sys.argv[2])
sys.path.insert(0, str(script_dir))
import packages

try:
    sim_packages = packages.discover(checkout_root, service='sim')
except (OSError, ValueError) as exc:
    raise SystemExit(f"Invalid package discovery under {checkout_root}: {exc}")

root = Path(os.environ.get("REFERENCE_ISOLATION_ROOT", "/"))
paths = [root / "opt/px4", root / "opt/microxrce-install"]
for pkg in sim_packages:
    paths.append(root / "opt/reference" / pkg.path)
    paths.append(root / "opt/reference/src" / pkg.name)
for path in paths:
    if path.exists() or path.is_symlink():
        raise SystemExit(f"forbidden simulator path present in core: {path}")
PY

for cmd in gz rviz2 MicroXRCEAgent; do
  if command -v "$cmd" >/dev/null 2>&1; then
    echo "forbidden simulator executable present in core: $cmd" >&2
    exit 1
  fi
done

for pkg in ros-lyrical-rviz2 ros-lyrical-ros-gz-bridge ros-lyrical-vision-msgs-rviz-plugins gz-jetty-sim; do
  if status="$(LC_ALL=C dpkg-query -W -f='${db:Status-Status}' "$pkg" 2>&1)"; then
    if [[ "$status" != not-installed ]]; then
      echo "forbidden simulator package present in core: $pkg (status: $status)" >&2
      exit 1
    fi
  else
    rc=$?
    if (( rc != 1 )) || [[ "$status" != "dpkg-query: no packages found matching $pkg" ]]; then
      echo "failed to query package status for $pkg (rc=$rc): $status" >&2
      exit 1
    fi
  fi
done
echo CORE_ISOLATION_OK
