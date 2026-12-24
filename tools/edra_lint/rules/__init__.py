"""Active checks and the source for the generated catalogue."""

import re
from collections.abc import Callable
from typing import NamedTuple

from edra_lint.rules import boundaries, python, resources, topics


def exemptions(files, report, findings, enabled):
    """Use a language comment with a known rule ID and a reason of at least 12 characters. Every exemption for an enabled rule must suppress a finding."""
    used = set()
    for source in files.values():
        for line, col, raw in source.comments():
            comment = raw.strip()
            if not comment.startswith('edra:'):
                continue
            if source.suffix in {'.xml', '.sdf', '.urdf', '.xacro'} and (line, col) in source.xml.invalid_comments:
                report(source, (line, col), 'XML comments cannot contain "--"; use "- -"')
                continue
            match = re.fullmatch(r'edra: allow (\S+)(?: -- (.*))?', comment)
            if not match or match[1] not in REGISTRY or match[1] == 'EDRA000':
                report(source, (line, col), f'Invalid exemption or unknown rule: {comment}')
            elif len((match[2] or '').strip()) < 12:
                report(source, (line, col), 'Exemption reason must be at least 12 characters')
            elif match[1] in enabled:
                # Inline comments apply to this line. Standalone comments apply only to the next line.
                inline = source.text.splitlines()[line - 1][: col - 1].strip()
                key = (source.name, line if inline else line + 1, match[1])
                if key in used or key not in findings:
                    report(source, (line, col), f'Unused exemption for {match[1]}')
                else:
                    used.add(key)
    return used


class Rule(NamedTuple):
    name: str
    check: Callable


REGISTRY = {
    'EDRA000': Rule('meta-exemptions', exemptions),
    'EDRA001': Rule('px4-boundary', boundaries.px4),
    'EDRA002': Rule('ground-truth-isolation', boundaries.truth),
    'EDRA003': Rule('perception-observer-contract', python.observers),
    'EDRA004': Rule('non-blocking-callbacks', python.callbacks),
    'EDRA005': Rule('topic-single-source', topics.topics),
    'EDRA006': Rule('bt-xml-contract', resources.trees),
    'EDRA007': Rule('yaml-duplicate-keys', resources.unique_yaml),
    'EDRA009': Rule('launch-fault-isolation', python.launch),
    'EDRA012': Rule('package-service-tag', resources.package_service_tag),
    'EDRA014': Rule('orientation', resources.orientation),
    'EDRA015': Rule('private-plugin-classes', resources.plugin_classes),
}
