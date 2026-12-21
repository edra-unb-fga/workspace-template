"""Run enabled checks and apply line-specific exemptions after all checks finish."""

import ast
from dataclasses import dataclass

from edra_lint.files import Source, sources
from edra_lint.rules import REGISTRY


@dataclass(frozen=True, order=True)
class Finding:
    rule: str
    path: str
    line: int
    col: int
    message: str
    hint: str

    @property
    def key(self):
        return self.path, self.line, self.rule


def lint(root, rules=None):
    enabled = set(REGISTRY if rules is None else rules)
    if not root.is_dir():
        raise ValueError(f'Not a directory: {root}')
    if not enabled or not enabled <= REGISTRY.keys():
        raise ValueError(f'Invalid rules: {sorted(enabled - REGISTRY.keys())}')
    files = sources(root)
    findings = []

    def reporter(rule):
        def report(source, location, message, hint=''):
            if rule in enabled:
                path = source.name if isinstance(source, Source) else source
                line, col = (location.lineno, location.col_offset + 1) if isinstance(location, ast.AST) else location
                findings.append(Finding(rule, path, line, col, message, hint))

        return report

    for rule, entry in REGISTRY.items():
        if rule in enabled and rule != 'EDRA000':
            if rule == 'EDRA012':
                extra = (root,)
            elif rule == 'EDRA014':
                extra = (root, REGISTRY)
            else:
                extra = ()
            entry.check(files, reporter(rule), *extra)
    used = REGISTRY['EDRA000'].check(files, reporter('EDRA000'), {f.key for f in findings}, enabled)
    return sorted(f for f in findings if f.key not in used), len(used)
