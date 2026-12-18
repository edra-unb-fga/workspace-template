#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
mkdir -p artifacts
compose=(docker compose -f compose.yaml)
if [[ -r .runtime/launch.json ]]; then
  export REFERENCE_CORE_IMAGE="${REFERENCE_CORE_IMAGE:-$(python3 -c 'import json;print(json.load(open(".runtime/launch.json")).get("core_image","reference-core:local"))')}"
  export REFERENCE_SIM_IMAGE="${REFERENCE_SIM_IMAGE:-$(python3 -c 'import json;print(json.load(open(".runtime/launch.json")).get("sim_image","reference-sim:local"))')}"
  readarray -t overlays < <(python3 -c 'import json; print("\n".join(json.load(open(".runtime/launch.json"))["overlays"]))')
  for overlay in "${overlays[@]}"; do
    [[ "$overlay" =~ ^compose\.(gui|dri|nvidia|software|dev)\.yaml$ ]] || exit 2
    compose+=(-f "$overlay")
  done
fi
sim_container=$("${compose[@]}" ps -q sim)
core_container=$("${compose[@]}" ps -q core)
test -n "$sim_container"
test -n "$core_container"
docker stats --no-stream --format 'name={{.Name}} cpu={{.CPUPerc}} mem={{.MemUsage}}' "$sim_container" "$core_container" > artifacts/docker-stats.txt
world=$(python3 -c 'import json;print(json.load(open(".runtime/scenario.json"))["world"])')
rc=0
"${compose[@]}" exec -T sim bash /opt/reference/tools/inside.sh timeout 4 gz topic -e -t "/world/$world/stats" > artifacts/gazebo-stats.txt || rc=$?
if [[ "$rc" -ne 0 && "$rc" -ne 124 ]]; then
  echo "gz topic failed with exit code $rc" >&2
  exit "$rc"
fi
test -s artifacts/gazebo-stats.txt
printf 'Wrote artifacts/docker-stats.txt and artifacts/gazebo-stats.txt\n'
