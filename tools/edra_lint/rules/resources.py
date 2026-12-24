"""Validate mission resources, YAML documents and navigation links."""

import re
from collections import defaultdict
from urllib.parse import unquote, urlsplit

import packages
from edra_lint.files import CPP, YAML, Source, blank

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


PLUGIN = re.compile(r'\bBT_REGISTER(?:_ROS)?_NODES\s*\(')
DIRECTIVE = re.compile(r'^[ \t]*#(?:[^\n]*\\\n)*[^\n]*', re.M)
# Namespace and linkage blocks, other braces, and class definitions (not declarations or `enum class`).
SCOPE = re.compile(
    r'(?P<space>\b(?:namespace\b(?P<name>[\w\s:]*)|extern\s*)\{)'
    r'|(?<!enum )\b(?:class|struct|union)\s+(?P<type>[A-Za-z_]\w*)(?=(?:\s+final)?\s*(?:\{|:(?!:)))'
    r'|(?P<open>\{)|(?P<close>\})'
)


def plugin_classes(files, report):
    """In a src/ file that registers BehaviorTree nodes, define every class, helpers included, inside an anonymous namespace. Plugins share one symbol table, so same-named visible classes run each other's code."""
    for source in files.values():
        if not (source.name.startswith('src/') and source.suffix in CPP and PLUGIN.search(source.cpp_code)):
            continue
        # For each open brace: None inside a class or function, else whether it is anonymous.
        scopes = []
        for match in SCOPE.finditer(DIRECTIVE.sub(blank, source.cpp_code)):
            if match['space']:
                scopes.append(match['name'] is not None and not match['name'].strip())
            elif match['open']:
                scopes.append(None)
            elif match['close']:
                if scopes:
                    scopes.pop()
            elif True not in scopes and None not in scopes:
                report(
                    source,
                    source.location(match.start()),
                    f'Plugin class {match["type"]!r} is visible outside this file',
                    'Define it inside an anonymous namespace: namespace { ... }',
                )


def unique_yaml(files, report):
    """Parse every YAML, YML and RViz document safely. Reject duplicate keys before expanding merges, including repeated merge keys. Explicit overrides of inherited values are valid."""
    for source in files.values():
        if source.suffix in YAML and (error := source.yaml_result[1]):
            mark = getattr(error, 'problem_mark', None)
            pos = (mark.line + 1, mark.column + 1) if mark else (1, 1)
            report(source, pos, getattr(error, 'problem', None) or str(error), 'Correct the YAML at this location')


VALID_SERVICES = packages.SERVICE_ORDER


def _package_manifests(files, root):
    src_root = root / 'src'
    if not src_root.is_dir() and not src_root.is_symlink():
        return [], []
    manifest_paths, dangling = packages.iter_manifests(root)
    sources = []
    for rel_path in manifest_paths:
        rel_str = rel_path.as_posix()
        source = files.get(rel_str)
        if source is None:
            source = Source(rel_path, (root / rel_path).read_text(encoding='utf-8'))
        sources.append(source)
    return sources, dangling


def _split_table_row(line):
    stripped = line.strip()
    if not stripped.startswith('|'):
        return None
    inner = stripped[1:-1] if stripped.endswith('|') and len(stripped) > 1 else stripped[1:]
    return [cell.strip() for cell in inner.split('|')]


def _parse_module_map(text):
    lines = text.splitlines()
    in_fence = [False] * len(lines)
    fence = None
    for idx, line in enumerate(lines):
        if fence is None:
            match = re.match(r'^\s*(`{3,}|~{3,})', line)
            if match:
                fence = (match[1][0], len(match[1]))
                in_fence[idx] = True
        else:
            in_fence[idx] = True
            if re.match(rf'^\s*{re.escape(fence[0])}{{{fence[1]},}}\s*$', line):
                fence = None

    start = None
    for idx, line in enumerate(lines):
        if not in_fence[idx] and re.match(r'^##\s+Package\s+&\s+Service\s+Module\s+Map\s*$', line.strip()):
            start = idx + 1
            break
    if start is None:
        return False, {}, []
    end = len(lines)
    for idx in range(start, len(lines)):
        if not in_fence[idx] and re.match(r'^##\s+', lines[idx]):
            end = idx
            break

    entries = {}
    duplicates = []
    for idx in range(start, end - 1):
        if in_fence[idx] or in_fence[idx + 1]:
            continue
        header = _split_table_row(lines[idx])
        separator = _split_table_row(lines[idx + 1])
        if (
            not header
            or not separator
            or len(header) < 2
            or len(separator) != len(header)
            or header[0].strip('` ').lower() != 'package'
            or 'service' not in header[1].strip('` ').lower()
            or not all(re.fullmatch(r':?-{3,}:?', cell) for cell in separator)
        ):
            continue
        for row_idx in range(idx + 2, end):
            if in_fence[row_idx]:
                break
            cells = _split_table_row(lines[row_idx])
            if not cells:
                break
            pkg = cells[0].strip('` ').strip()
            svc = cells[1].strip('` ').strip() if len(cells) >= 2 else ''
            if not pkg:
                continue
            if pkg in entries:
                duplicates.append((row_idx + 1, pkg))
            else:
                entries[pkg] = svc
        break
    return True, entries, duplicates


def package_service_tag(files, report, root):
    """Declare exactly one valid <edra_service> (core, sim, or core-vision) inside <export> in every src/ package.xml."""
    manifests, dangling = _package_manifests(files, root)
    for rel_path in dangling:
        report(rel_path.as_posix(), (1, 1), f'Dangling symlink under src/: {rel_path.as_posix()}')
    seen_names = {}
    for source in manifests:
        if error := source.xml.error:
            report(source, (error.lineno, error.offset + 1), f'Invalid package manifest: {error}')
            continue
        if not source.xml.elements or source.xml.elements[0][0] != 'package':
            pos = source.xml.elements[0][2] if source.xml.elements else (1, 1)
            report(source, pos, 'Expected <package> root element')
            continue

        names = [rec for rec in source.xml.records if rec[0] == ('package', 'name')]
        name_children = [rec[2] for rec in source.xml.records if len(rec[0]) >= 3 and rec[0][:2] == ('package', 'name')]
        if len(names) != 1 or name_children or not names[0][1].isidentifier():
            pos = name_children[0] if name_children else (names[0][2] if names else source.xml.elements[0][2])
            report(source, pos, 'Expected exactly one plain valid identifier <name> element')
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
    """Keep relative file links in AGENTS.md, README.md and docs/*.md valid. Document every registered rule in docs/linting.md. List every discovered src/ package and its service in the docs/architecture.md module map. A short AGENTS.md is advisory."""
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
    manifests, _ = _package_manifests(files, root)
    discovered_packages = {}
    for source in manifests:
        if source.xml.error:
            continue
        names = [rec[1] for rec in source.xml.records if rec[0] == ('package', 'name') and rec[1].isidentifier()]
        name_children = [rec for rec in source.xml.records if len(rec[0]) >= 3 and rec[0][:2] == ('package', 'name')]
        services = [
            rec[1]
            for rec in source.xml.records
            if rec[0] == ('package', 'export', 'edra_service') and rec[1] in VALID_SERVICES
        ]
        if len(names) == 1 and not name_children and len(services) == 1:
            discovered_packages[names[0]] = services[0]
    if discovered_packages:
        arch = files.get('docs/architecture.md')
        has_section, table_map, duplicates = _parse_module_map(arch.text if arch else '')
        if not has_section:
            for pkg in sorted(discovered_packages):
                report(
                    'docs/architecture.md',
                    (1, 1),
                    f'Missing package {pkg} in module map',
                    'Document the package under "## Package & Service Module Map" in docs/architecture.md',
                )
            return
        for dup_line, dup_pkg in duplicates:
            report('docs/architecture.md', (dup_line, 1), f'Duplicate package {dup_pkg} in module map')
        for pkg, service in sorted(discovered_packages.items()):
            if pkg not in table_map:
                report(
                    'docs/architecture.md',
                    (1, 1),
                    f'Missing package {pkg} in module map',
                    'Document the package under "## Package & Service Module Map" in docs/architecture.md',
                )
            elif table_map[pkg] != service:
                report(
                    'docs/architecture.md',
                    (1, 1),
                    f'Package {pkg} service mismatch in module map: documented {table_map[pkg]!r}, expected {service!r}',
                    'Update the service column in docs/architecture.md',
                )
