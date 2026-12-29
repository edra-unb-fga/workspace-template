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
import re
from pathlib import Path

def seconds(block):
    fields = dict(re.findall(r'(\w+): (\d+)', block))
    return int(fields.get('sec', 0)) + int(fields.get('nsec', 0)) / 1e9

# Instantaneous rates can swing widely between camera frames. Compare the clocks over the whole sample.
stats = Path('artifacts/gazebo-stats.txt').read_text()
pairs = re.findall(r'sim_time \{([^}]*)\}\s*real_time \{([^}]*)\}', stats)
if len(pairs) < 2 or seconds(pairs[-1][1]) <= seconds(pairs[0][1]):
    raise SystemExit('Need two Gazebo clock samples to measure speed')
sim, real = (seconds(end) - seconds(start) for start, end in zip(pairs[0], pairs[-1], strict=True))
requested = json.loads(Path('.runtime/scenario.json').read_text()).get('max_rtf', 1.0)
print(f'Simulation speed: {sim / real:.2f}x reached, {requested:g}x requested')
PYTHON
printf 'Wrote artifacts/docker-stats.txt and artifacts/gazebo-stats.txt\n'
