#!/usr/bin/env bash
# compose and root are initialized by tools/demo before sourcing this file.
# shellcheck disable=SC2154
set -euo pipefail
if [[ "${BASH_SOURCE[0]}" == "$0" ]]; then
  exec bash "$(dirname "$0")/demo" measure "$@"
fi
_verify_project_ownership measure
_check_foreign_edra_instances refuse 'measure because its CPU, memory and simulation-speed numbers would be wrong'
sim_container=$("${compose[@]}" ps -q sim)
core_container=$("${compose[@]}" ps -q core)
test -n "$sim_container"
test -n "$core_container"
docker stats --no-stream --format 'name={{.Name}} cpu={{.CPUPerc}} mem={{.MemUsage}}' "$sim_container" "$core_container" > artifacts/docker-stats.txt
world=$(python3 -c 'import json;print(json.load(open(".runtime/scenario.json"))["world"])')
_verify_project_ownership measure
rc=0
"${compose[@]}" exec -T sim bash "$root/tools/inside.sh" timeout 4 gz topic -e -t "/world/$world/stats" > artifacts/gazebo-stats.txt || rc=$?
if [[ "$rc" -ne 0 && "$rc" -ne 124 ]]; then
  echo "gz topic failed with exit code $rc" >&2
  exit "$rc"
fi
test -s artifacts/gazebo-stats.txt
if ! (_check_foreign_edra_instances refuse 'measure because another checkout ran during sampling'); then
  rm -f artifacts/docker-stats.txt artifacts/gazebo-stats.txt
  exit 2
fi
python3 - <<'PYTHON'
import json
from statistics import mean

with open('.runtime/scenario.json') as scenario:
    requested = json.load(scenario).get('max_rtf', 1.0)
with open('artifacts/gazebo-stats.txt') as samples:
    rates = [float(line.split()[1]) for line in samples if line.strip().startswith('real_time_factor:')]
print(f'Simulation speed: {mean(rates or [0]):.2f}x reached, {requested:g}x requested')
PYTHON
printf 'Wrote artifacts/docker-stats.txt and artifacts/gazebo-stats.txt\n'
