#!/usr/bin/env python3
"""Discover ROS packages under src/ from <export><edra_service> tags without ROS."""

import argparse
import json
import os
import sys
import xml.etree.ElementTree as ET
from dataclasses import asdict, dataclass
from pathlib import Path

ALLOWED_SERVICES = frozenset({'core', 'sim', 'core-vision'})
SERVICE_ORDER = ('core', 'sim', 'core-vision')


@dataclass(frozen=True)
class Package:
    name: str
    path: str
    service: str


def _parse_manifest(manifest: Path, rel_dir: Path) -> Package:
    try:
        tree = ET.parse(manifest)
    except (OSError, ET.ParseError) as exc:
        raise ValueError(f'Malformed package manifest {manifest}: {exc}') from exc
    root = tree.getroot()
    if root.tag != 'package':
        raise ValueError(f'Expected <package> root in {manifest}, found <{root.tag}>')

    names = root.findall('name')
    if len(names) != 1 or len(names[0]):
        raise ValueError(f'Expected exactly one plain <name> element in {manifest}')
    pkg_name = (names[0].text or '').strip()
    if not pkg_name.isidentifier():
        raise ValueError(f'Invalid package name {pkg_name!r} in {manifest}')

    all_service_tags = root.findall('.//edra_service')
    export_service_tags = root.findall('./export/edra_service')
    if len(all_service_tags) != len(export_service_tags):
        raise ValueError(f'<edra_service> must appear directly under <export> in {manifest}')
    if len(export_service_tags) != 1:
        raise ValueError(f'Expected exactly one <export><edra_service> in {manifest}, found {len(export_service_tags)}')
    svc_elem = export_service_tags[0]
    if len(svc_elem):
        raise ValueError(f'<edra_service> must not contain child elements in {manifest}')
    service = (svc_elem.text or '').strip()
    if service not in ALLOWED_SERVICES:
        allowed = ', '.join(SERVICE_ORDER)
        raise ValueError(f'Invalid <edra_service> {service!r} in {manifest}; expected one of: {allowed}')

    return Package(name=pkg_name, path=rel_dir.as_posix(), service=service)


def _walk_src(directory: Path, root: Path, manifests: list[Path], dangling: list[Path]) -> None:
    ignore_marker = directory / 'COLCON_IGNORE'
    if ignore_marker.exists() or ignore_marker.is_symlink():
        return

    entries = sorted(os.scandir(directory), key=lambda entry: entry.name)
    for entry in entries:
        entry_path = Path(entry.path)
        if entry.is_symlink() and not entry_path.exists():
            dangling.append(entry_path.relative_to(root))

    manifest = directory / 'package.xml'
    if manifest.is_file():
        manifests.append(manifest.relative_to(root))
        return

    for entry in entries:
        entry_path = Path(entry.path)
        if entry_path.relative_to(root).as_posix() == 'src/px4_msgs':
            continue
        if entry.is_symlink():
            continue
        if entry.is_dir(follow_symlinks=False):
            _walk_src(entry_path, root, manifests, dangling)


def iter_manifests(root: Path | str = Path('.')) -> tuple[list[Path], list[Path]]:
    """Return (manifest_rel_paths, dangling_symlink_rel_paths) matching colcon src/ discovery."""
    checkout = Path(root)
    src_root = checkout / 'src'
    if src_root.is_symlink() and not src_root.exists():
        return [], [Path('src')]
    if not src_root.is_dir():
        raise ValueError(f'Missing src/ directory under {checkout}')
    manifests: list[Path] = []
    dangling: list[Path] = []
    _walk_src(src_root, checkout, manifests, dangling)
    return sorted(manifests, key=Path.as_posix), sorted(dangling, key=Path.as_posix)


def discover(root: Path | str = Path('.'), service: str | None = None) -> list[Package]:
    """Return discovered packages sorted by name, optionally filtered by edra_service."""
    if service is not None and service not in ALLOWED_SERVICES:
        allowed = ', '.join(SERVICE_ORDER)
        raise ValueError(f'Invalid service {service!r}; expected one of: {allowed}')
    checkout = Path(root)
    manifests, dangling = iter_manifests(checkout)
    if dangling:
        first = dangling[0]
        if first.as_posix() == 'src':
            raise ValueError(f'Dangling symlink: {checkout / first}')
        raise ValueError(f'Dangling symlink under src/: {first.as_posix()}')
    found: dict[str, Package] = {}
    for rel_manifest in manifests:
        pkg = _parse_manifest(checkout / rel_manifest, rel_manifest.parent)
        if pkg.name in found:
            raise ValueError(f'Duplicate package name {pkg.name!r}: {found[pkg.name].path} and {pkg.path}')
        found[pkg.name] = pkg
    packages = [found[name] for name in sorted(found)]
    if service is not None:
        return [pkg for pkg in packages if pkg.service == service]
    return packages


def by_service(root: Path | str = Path('.')) -> dict[str, list[Package]]:
    """Return all discovered packages grouped under core, sim, and core-vision."""
    grouped: dict[str, list[Package]] = {svc: [] for svc in SERVICE_ORDER}
    for pkg in discover(root):
        grouped[pkg.service].append(pkg)
    return grouped


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    subparsers = parser.add_subparsers(dest='command', required=True)
    list_parser = subparsers.add_parser('list', help='List discovered packages')
    list_parser.add_argument('--root', type=Path, default=Path('.'))
    list_parser.add_argument('--service', choices=SERVICE_ORDER)
    list_parser.add_argument('--format', dest='fmt', choices=('names', 'paths', 'json'), default='names')
    args = parser.parse_args(argv)

    try:
        items = discover(args.root, service=args.service)
    except (OSError, ValueError) as exc:
        print(f'tools/packages.py: {exc}', file=sys.stderr)
        return 2

    if args.fmt == 'json':
        print(json.dumps([asdict(pkg) for pkg in items], indent=2))
    elif args.fmt == 'paths':
        for pkg in items:
            print(pkg.path)
    else:
        for pkg in items:
            print(pkg.name)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
