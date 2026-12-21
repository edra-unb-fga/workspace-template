#!/usr/bin/env bash
# Run via the core image's inside.sh with the checkout mounted read-only.
set -euo pipefail

manifest="${1:-$(dirname "${BASH_SOURCE[0]}")/../docker/packages.json}"
python3 - "$manifest" <<'PY'
import json
import os
from pathlib import Path
import sys

manifest = Path(sys.argv[1])
if not manifest.is_file():
    raise SystemExit(f"Missing package manifest: {manifest} (mount the checkout or pass a manifest path)")
data = json.loads(manifest.read_text())
packages = data.get("sim_packages")
if (data.get("schema") != 1 or not isinstance(packages, list) or not packages
        or not all(isinstance(pkg, str) and pkg.isidentifier() for pkg in packages)):
    raise SystemExit(f"Invalid simulator package list or schema in {manifest}")

root = Path(os.environ.get("REFERENCE_ISOLATION_ROOT", "/"))
paths = [root / "opt/px4", root / "opt/microxrce-install"]
paths.extend(root / "opt/reference/src" / pkg for pkg in packages)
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

for pkg in ros-lyrical-rviz2 ros-lyrical-ros-gz-bridge ros-lyrical-vision-msgs-rviz-plugins gz-jetty; do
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
