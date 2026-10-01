#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
mkdir -p artifacts
container=$(docker compose ps -q reference)
test -n "$container"
docker stats --no-stream --format 'name={{.Name}} cpu={{.CPUPerc}} mem={{.MemUsage}}' "$container" > artifacts/docker-stats.txt
world=$(python3 -c 'import json;print(json.load(open(".runtime/scenario.json"))["world"])')
docker compose exec -T reference bash /opt/reference/tools/inside.sh bash -lc "timeout 4 gz topic -e -t /world/$world/stats" > artifacts/gazebo-stats.txt || true
printf 'Wrote artifacts/docker-stats.txt and artifacts/gazebo-stats.txt\n'
