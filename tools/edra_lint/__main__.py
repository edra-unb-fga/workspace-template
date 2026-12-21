"""Report architectural findings or print the active rule catalogue."""

import argparse
import json
import tokenize
from dataclasses import asdict
from pathlib import Path

from edra_lint.core import lint
from edra_lint.rules import REGISTRY

HEADER = """# EDRA architectural checks

From the checkout root, run the same check as CI with Python and PyYAML.
No ROS installation is required.

```sh
PYTHONPATH=tools python3 -m edra_lint --root .
PYTHONPATH=tools python3 -m edra_lint --rules EDRA003,EDRA004 --format json
PYTHONPATH=tools python3 -m edra_lint --list-rules --format md > docs/linting.md
```

The default text output includes the number of applied exemptions. Use `json`
for structured findings, `github` for workflow annotations or `md` for Markdown.
Exit codes are 0 for clean, 1 for findings and 2 for usage or configuration errors.

## Exemptions

Place a comment on the affected line or immediately above it. Explain the safety
property in at least 12 characters. Use the comment syntax of that file.

```text
# edra: allow EDRA004 -- bounded wait on a dedicated worker
// edra: allow EDRA004 -- bounded wait on a dedicated worker
<!-- edra: allow EDRA006 - - isolated migration fixture with no flight authority -->
```

XML forbids `--` inside comments. Use `- -` there so the XML remains valid.
The meta check rejects unknown IDs, short reasons and unused exemptions for
enabled rules. Disabling a rule skips its usage check. Exemption examples in
documentation and strings have no effect.

## Scope and limits

These are trust-based static checks. Review dynamically built topic names,
indirect calls, runtime remaps and generated configuration separately. Python
checks resolve imports and inspect direct callbacks. C++ and shell checks use
source patterns. XML checks cannot prove that plugins load or a tree executes.
Run the [flight and camera checks](verification.md) as well.

Generated build, install and log trees, virtual environments, runtime files,
artifacts, vendored px4_msgs, benchmark evidence and test fixtures are excluded.
Use `yamlio.load_unique` for one document and `yamlio.load_unique_all` for a
stream. Ruff enforces these entry points in Python, including tests.

## Active rules
"""


def catalogue(rules):
    return HEADER + ''.join(f'\n### {rule} — {entry.name}\n\n{entry.check.__doc__}\n' for rule, entry in rules.items())


def escape(value):
    return value.replace('%', '%25').replace('\r', '%0D').replace('\n', '%0A').replace(':', '%3A').replace(',', '%2C')


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root', type=Path, default=Path('.'))
    parser.add_argument('--format', choices=['text', 'json', 'github', 'md'], default='text')
    parser.add_argument('--rules', help='Comma-separated rule IDs')
    parser.add_argument('--list-rules', action='store_true')
    args = parser.parse_args(argv)
    selected = {s.strip() for s in args.rules.split(',')} if args.rules is not None else set(REGISTRY)
    if unknown := selected - REGISTRY.keys():
        parser.error(f'unknown rule IDs: {sorted(unknown)}')
    rules = {key: entry for key, entry in REGISTRY.items() if key in selected}
    if args.list_rules:
        if args.format == 'md':
            print(catalogue(rules), end='')
        elif args.format == 'json':
            print(json.dumps({key: entry.name for key, entry in rules.items()}))
        else:
            for key, entry in rules.items():
                print(key, entry.name)
        return 0
    try:
        findings, count = lint(args.root, rules)
    except (OSError, SyntaxError, ValueError, tokenize.TokenError) as error:
        parser.error(str(error))
    if args.format == 'json':
        print(json.dumps([asdict(f) for f in findings]))
    else:
        for f in findings:
            location = f'{f.path}:{f.line}:{f.col}'
            message = f'{f.message} ({f.hint})' if f.hint else f.message
            if args.format == 'github':
                print(f'::error file={escape(f.path)},line={f.line},col={f.col},title={f.rule}::{escape(message)}')
            elif args.format == 'md':
                print(f'- **{f.rule}** `{location}` {message}')
            else:
                print(f'{location}: {f.rule} {message}')
        if args.format == 'text':
            print(f'{len(findings)} findings, {count} exemption{"s" if count != 1 else ""}')
    return int(bool(findings))


if __name__ == '__main__':
    raise SystemExit(main())
