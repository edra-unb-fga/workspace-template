#!/usr/bin/env bash
set -euo pipefail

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
  ruff check --fix . || status=1
  ruff format . || status=1
  if (( ${#cpp[@]} )); then
    clang-format -i --style=file "${cpp[@]}" || status=1
  fi
fi

ruff format --check --diff . || status=1
ruff check --output-format=concise . || status=1
if (( ${#cpp[@]} )); then
  clang-format --dry-run -Werror --style=file "${cpp[@]}" || status=1
fi
if (( ${#sh[@]} )); then
  shellcheck -x -S warning "${sh[@]}" || status=1
fi
python3 -m edra_lint.actionlint_all || status=1
python3 -m edra_lint --root . || status=1
python3 -m edra_lint.blame_revs .git-blame-ignore-revs || status=1
exit "$status"
