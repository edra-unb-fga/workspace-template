"""Validate mission resources, YAML documents and navigation links."""

import re
from collections import defaultdict
from urllib.parse import unquote, urlsplit

from edra_lint.files import CPP, YAML, blank

ASSIGN = re.compile(r'\bexecution_id\s*(?::=|[-+*/%]?=(?!=))')
PORT = re.compile(r'\b(?:OutputPort|BidirectionalPort)\s*(?:<[^;()]*>)?\s*\(\s*"execution_id"')


def _writes_execution_id(tag, attrs):
    if tag in {'SetBlackboard', 'UnsetBlackboard'} and any(
        attrs.get(key, '').strip('{} ') == 'execution_id' for key in ('output_key', 'key')
    ):
        return True
    if 'execution_id' in attrs and attrs['execution_id'] != '{execution_id}':
        return True
    if tag == 'SubTree' and ('execution_id' in attrs or '{execution_id}' in attrs.values()):
        return True
    return any(ASSIGN.search(value) for value in attrs.values())


def trees(files, report):
    """Use format 4 BehaviorTree XML with unique IDs per package. Mission configs select local tree IDs. Treat execution_id as read-only in XML, scripts, subtree mappings and C++ ports."""
    ids = defaultdict(set)
    for source in files.values():
        if not source.name.startswith('src/'):
            continue
        if source.suffix in CPP:
            for match in PORT.finditer(source.cpp_no_comments):
                if source.cpp_code[match.start()].isalpha():
                    report(source, source.location(match.start()), 'execution_id may only be an input port')
        if source.path.parent.name != 'trees' or source.suffix != '.xml':
            continue
        package = source.path.parent.parent
        if error := source.xml.error:
            report(source, (error.lineno, error.offset + 1), f'Invalid tree XML: {error}')
            continue
        root, attrs, pos = source.xml.elements[0]
        if root != 'root' or attrs.get('BTCPP_format') != '4':
            report(source, pos, 'Expected <root BTCPP_format="4">')
        for tag, text, pos in source.xml.content:
            if tag == 'Script' and ASSIGN.search(text):
                report(source, pos, 'Scripts cannot assign execution_id')
        for tag, attrs, pos in source.xml.elements:
            if tag == 'BehaviorTree':
                name = attrs.get('ID')
                if not name or not name.strip():
                    report(source, pos, 'BehaviorTree needs an ID')
                elif name in ids[package]:
                    report(source, pos, f'Duplicate BehaviorTree ID {name!r} in {package}')
                else:
                    ids[package].add(name)
            if _writes_execution_id(tag, attrs):
                report(
                    source,
                    pos,
                    'execution_id is owned by the executor',
                    'Read it as {execution_id} without remapping it',
                )
    for source in files.values():
        if (
            source.name.startswith('src/')
            and source.path.parent.name == 'config'
            and source.suffix in {'.yaml', '.yml'}
        ):
            for doc in source.documents:
                if isinstance(doc, dict) and 'tree' in doc:
                    name = doc['tree']
                    if not isinstance(name, str) or name not in ids[source.path.parent.parent]:
                        report(
                            source,
                            source.location(max(0, source.text.find('tree:'))),
                            f'Unknown tree ID {name!r} in this package',
                        )


def unique_yaml(files, report):
    """Parse every YAML, YML and RViz document safely. Reject duplicate keys before expanding merges, including repeated merge keys. Explicit overrides of inherited values are valid."""
    for source in files.values():
        if source.suffix in YAML and (error := source.yaml_result[1]):
            mark = getattr(error, 'problem_mark', None)
            pos = (mark.line + 1, mark.column + 1) if mark else (1, 1)
            report(source, pos, getattr(error, 'problem', None) or str(error), 'Correct the YAML at this location')


CODE = re.compile(r'^\s*```.*?^\s*```|^\s*~~~.*?^\s*~~~|`[^`\n]*`|<!--.*?-->', re.M | re.S)
LINK = re.compile(r'(?:\]\(\s*|^ {0,3}\[[^\]]+\]:\s*)(?:<([^>]+)>|((?:[^\s()]|\([^()]*\))+))', re.M)


def orientation(files, report, root, registry):
    """Keep relative file links in AGENTS.md, README.md and docs/*.md valid. Document every registered rule in docs/linting.md. A short AGENTS.md is advisory."""
    for source in files.values():
        if source.name not in {'README.md', 'AGENTS.md'} and not re.fullmatch(r'docs/[^/]+\.md', source.name):
            continue
        for match in LINK.finditer(CODE.sub(blank, source.text)):
            target = urlsplit(match[1] or match[2])
            if target.scheme or target.netloc or not target.path or target.path.startswith('/'):
                continue
            if not (root / source.path.parent / unquote(target.path)).exists():
                report(source, source.location(match.start()), f'Broken relative link: {target.path}')
    catalogue = files.get('docs/linting.md')
    for rule in registry:
        if not catalogue or not re.search(rf'\b{rule}\b', catalogue.text):
            report('docs/linting.md', (1, 1), f'Missing rule {rule}', 'Regenerate the rule catalogue')
