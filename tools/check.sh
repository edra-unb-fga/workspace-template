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
cpp_paths="$(python3 -m edra_lint.files cpp)" || exit $?
sh_paths="$(python3 -m edra_lint.files shell)" || exit $?
cpp=()
sh=()
if [[ -n $cpp_paths ]]; then mapfile -t cpp <<< "$cpp_paths"; fi
if [[ -n $sh_paths ]]; then mapfile -t sh <<< "$sh_paths"; fi

status=0
if [[ ${1:-} == --fix ]]; then
  ruff check "${ruff_args[@]}" --fix . || status=1
  ruff format "${ruff_args[@]}" . || status=1
  if (( ${#cpp[@]} )); then
    clang-format -i --style="$style" "${cpp[@]}" || status=1
  fi
fi

ruff format "${ruff_args[@]}" --check --diff . || status=1
ruff check "${ruff_args[@]}" --output-format=concise . || status=1
if (( ${#cpp[@]} )); then
  clang-format --dry-run -Werror --style="$style" "${cpp[@]}" || status=1
fi
if (( ${#sh[@]} )); then
  shellcheck "${shell_args[@]}" -x -S warning "${sh[@]}" || status=1
fi
python3 -m edra_lint.actionlint_all || status=1
python3 -m edra_lint --root . "${rules[@]}" || status=1
if (( ! ${#rules[@]} )); then
  python3 -m edra_lint.blame_revs .git-blame-ignore-revs || status=1
fi
exit "$status"
