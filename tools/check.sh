#!/usr/bin/env bash
set -euo pipefail

ruff_args=()
style="file"
shell_args=()
rules=()
if [[ ${1:-} == --workspace ]]; then
  shift
  # A copied workspace has no platform configuration, module map or blame history.
  config=/opt/edra-tools/config
  ruff_args=(--config "$config/pyproject.toml")
  style="file:$config/.clang-format"
  shell_args=(--rcfile="$config/.shellcheckrc")
  # EDRA003 assumes the platform detector pipeline. A camera monitor only counts frames.
  rules=(--rules "EDRA000,EDRA001,EDRA002,EDRA004,EDRA005,EDRA006,EDRA007,EDRA009,EDRA012,EDRA015")
  export PYTHONSAFEPATH=1
fi

if (( $# > 1 )) || [[ $# == 1 && $1 != --fix ]]; then
  echo 'Usage: tools/check.sh [--fix]' >&2
  exit 2
fi

# In the image PYTHONPATH already points to the installed checker.
if [[ ${BASH_SOURCE[0]} != /opt/edra-tools/bin/check.sh ]]; then
  export PYTHONPATH="$PWD/tools${PYTHONPATH:+:$PYTHONPATH}"
fi

# Check each producer directly. Process substitution hides discovery failures.
no_files() { local code=$?; echo 'check: failed (file discovery)'; exit "$code"; }
cpp_paths="$(python3 -m edra_lint.files cpp)" || no_files
sh_paths="$(python3 -m edra_lint.files shell)" || no_files
cpp=()
sh=()
if [[ -n $cpp_paths ]]; then mapfile -t cpp <<< "$cpp_paths"; fi
if [[ -n $sh_paths ]]; then mapfile -t sh <<< "$sh_paths"; fi

failed=()
# Later steps print their own success, so the last line says which kind of check failed.
run() {
  local kind=$1; shift
  "$@" && return
  [[ " ${failed[*]} " == *" $kind "* ]] || failed+=("$kind")
}
if [[ ${1:-} == --fix ]]; then
  run lint ruff check "${ruff_args[@]}" --fix .
  run formatting ruff format "${ruff_args[@]}" .
  if (( ${#cpp[@]} )); then
    run formatting clang-format -i --style="$style" "${cpp[@]}"
  fi
fi

run formatting ruff format "${ruff_args[@]}" --check --diff .
run lint ruff check "${ruff_args[@]}" --output-format=concise .
if (( ${#cpp[@]} )); then
  run formatting clang-format --dry-run -Werror --style="$style" "${cpp[@]}"
fi
if (( ${#sh[@]} )); then
  run shell shellcheck "${shell_args[@]}" -x -S warning "${sh[@]}"
fi
run workflows python3 -m edra_lint.actionlint_all
run rules python3 -m edra_lint --root . "${rules[@]}"
if (( ! ${#rules[@]} )); then
  run 'blame list' python3 -m edra_lint.blame_revs .git-blame-ignore-revs
fi
if (( ${#failed[@]} )); then
  list=$(printf ', %s' "${failed[@]}")
  echo "check: failed (${list:2})"
  exit 1
fi
echo 'check: passed'
