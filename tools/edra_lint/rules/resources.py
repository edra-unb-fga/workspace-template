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


VALID_SERVICES = ('core', 'sim', 'core-vision')


def _colcon_ignored(root, rel_path):
    src_root = root / 'src'
    parent = (root / rel_path).parent
    while parent == src_root or src_root in parent.parents:
        marker = parent / 'COLCON_IGNORE'
        if marker.exists() or marker.is_symlink():
            return True
        if parent == src_root:
            break
        parent = parent.parent
    return False


def _discovered_manifests(files, root):
    return [
        source
        for source in files.values()
        if source.name.startswith('src/')
        and source.path.name == 'package.xml'
        and not _colcon_ignored(root, source.path)
    ]


def package_service_tag(files, report, root):
    """Declare exactly one valid <edra_service> (core, sim, or core-vision) inside <export> in every src/ package.xml."""
    seen_names = {}
    for source in _discovered_manifests(files, root):
        if error := source.xml.error:
            report(source, (error.lineno, error.offset + 1), f'Invalid package manifest: {error}')
            continue
        if not source.xml.elements or source.xml.elements[0][0] != 'package':
            pos = source.xml.elements[0][2] if source.xml.elements else (1, 1)
            report(source, pos, 'Expected <package> root element')
            continue

        names = [rec for rec in source.xml.records if rec[0] == ('package', 'name')]
        if len(names) != 1 or not names[0][1].isidentifier():
            pos = names[0][2] if names else source.xml.elements[0][2]
            report(source, pos, 'Expected exactly one valid identifier <name> element')
        else:
            name = names[0][1]
            if name in seen_names:
                report(source, names[0][2], f'Duplicate package name {name!r} (also in {seen_names[name]})')
            else:
                seen_names[name] = source.name

        export_services = []
        for tag_path, text, pos in source.xml.records:
            if tag_path[-1] != 'edra_service':
                continue
            if tag_path != ('package', 'export', 'edra_service'):
                report(source, pos, '<edra_service> must appear directly under <export>')
            else:
                export_services.append((text, pos))

        child_under_service = [
            rec[2]
            for rec in source.xml.records
            if len(rec[0]) >= 4 and rec[0][:3] == ('package', 'export', 'edra_service')
        ]
        for pos in child_under_service:
            report(source, pos, '<edra_service> must not contain child elements')

        if not export_services:
            report(source, source.xml.elements[0][2], 'Missing <export><edra_service> tag')
            continue

        first_text, first_pos = export_services[0]
        if first_text not in VALID_SERVICES:
            allowed = ', '.join(VALID_SERVICES)
            report(source, first_pos, f'Invalid <edra_service> {first_text!r}; expected one of: {allowed}')
        for _, dup_pos in export_services[1:]:
            report(source, dup_pos, 'Duplicate <edra_service> element under <export>')


CODE = re.compile(r'^\s*```.*?^\s*```|^\s*~~~.*?^\s*~~~|`[^`\n]*`|<!--.*?-->', re.M | re.S)
LINK = re.compile(r'(?:\]\(\s*|^ {0,3}\[[^\]]+\]:\s*)(?:<([^>]+)>|((?:[^\s()]|\([^()]*\))+))', re.M)


def orientation(files, report, root, registry):
    """Keep relative file links in AGENTS.md, README.md and docs/*.md valid. Document every registered rule in docs/linting.md. List every discovered src/ package in docs/architecture.md. A short AGENTS.md is advisory."""
    for source in files.values():
        if (
            source.name != 'README.md'
            and source.path.name != 'AGENTS.md'
            and not re.fullmatch(r'docs/[^/]+\.md', source.name)
        ):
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
    discovered_packages = []
    for source in _discovered_manifests(files, root):
        if source.xml.error:
            continue
        names = [rec[1] for rec in source.xml.records if rec[0] == ('package', 'name') and rec[1].isidentifier()]
        if len(names) == 1:
            discovered_packages.append(names[0])
    if discovered_packages:
        arch = files.get('docs/architecture.md')
        arch_text = arch.text if arch else ''
        for pkg in sorted(set(discovered_packages)):
            if not re.search(rf'(?<![A-Za-z0-9_-]){re.escape(pkg)}(?![A-Za-z0-9_-])', arch_text):
                report(
                    'docs/architecture.md',
                    (1, 1),
                    f'Missing package {pkg} in module map',
                    'Document the package in docs/architecture.md',
                )
