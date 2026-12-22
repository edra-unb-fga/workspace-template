#!/usr/bin/env python3
"""Compute the deterministic ROS-free EDRA platform contract identifier."""

from __future__ import annotations

import argparse
import ast
import copy
import hashlib
import json
import re
import sys
from pathlib import Path
from typing import Any

import platform_meta

_GIT_SHA_RE = re.compile(r'^[0-9a-f]{40}$')
_PINNED_IMAGE_RE = re.compile(r'^[^\s@]+@sha256:[0-9a-f]{64}$')
_ROS_BLOOM_TS_RE = re.compile(r'\.\d{8}\.\d{6}$')
_REQUIRED_SUPERBUILD_KEYS = frozenset({'fastcdr_sha', 'fastdds_sha', 'foonathan_memory_sha'})

FLIGHT_INTERFACES_ROOT = 'src/flight_interfaces'
FLIGHT_INTERFACES_FILES = (
    f'{FLIGHT_INTERFACES_ROOT}/CMakeLists.txt',
    f'{FLIGHT_INTERFACES_ROOT}/package.xml',
)
FLIGHT_INTERFACES_DIRS = (
    f'{FLIGHT_INTERFACES_ROOT}/msg',
    f'{FLIGHT_INTERFACES_ROOT}/srv',
    f'{FLIGHT_INTERFACES_ROOT}/action',
)
DOCKER_PATCHES_DIR = 'docker/patches'
DOCKER_INPUT_FILES = (
    'docker/bt-source.sh',
    'docker/application-dependencies.sh',
)
PINS_PATH = 'docker/pins.json'
CAMERA_TOPICS_PATH = 'src/camera_tools/camera_tools/topics.py'
PX4_TOPICS_PATH = 'src/px4_flight_adapter/px4_flight_adapter/topics.py'
VERSION_RULE_NAME = 'versioned_px4_topic'


def _require_mapping(value: Any, field: str) -> dict[str, Any]:
    if not isinstance(value, dict):
        raise ValueError(f'{field} must be a JSON object')
    return value


def _require_non_empty_str(value: Any, field: str) -> str:
    if not isinstance(value, str) or not value.strip():
        raise ValueError(f'{field} must be a non-empty string')
    return value


def _require_pattern(value: Any, field: str, pattern: re.Pattern[str]) -> str:
    text = _require_non_empty_str(value, field)
    if not pattern.fullmatch(text):
        raise ValueError(f'Invalid {field}: {text!r}')
    return text


def normalize_abi_version(package: str, version: str) -> str:
    """Strip architecture-specific ROS bloom buildbot timestamps for parity checks."""
    pkg = _require_non_empty_str(package, 'package')
    ver = _require_non_empty_str(version, f'abi_packages.{pkg}')
    if pkg.startswith('ros-'):
        return _ROS_BLOOM_TS_RE.sub('', ver)
    return ver


def check_cross_arch_abi_parity(amd64_packages: dict[str, str], arm64_packages: dict[str, str]) -> list[str]:
    """Compare amd64 and arm64 ABI package maps, ignoring ROS bloom build timestamps."""
    amd64 = _require_mapping(amd64_packages, 'amd64 abi_packages')
    arm64 = _require_mapping(arm64_packages, 'arm64 abi_packages')
    errors: list[str] = []
    for pkg in sorted(set(amd64) | set(arm64)):
        if pkg not in amd64:
            errors.append(f'missing in amd64: {pkg} (arm64={arm64[pkg]!r})')
            continue
        if pkg not in arm64:
            errors.append(f'missing in arm64: {pkg} (amd64={amd64[pkg]!r})')
            continue
        left = normalize_abi_version(pkg, amd64[pkg])
        right = normalize_abi_version(pkg, arm64[pkg])
        if left != right:
            errors.append(f'{pkg}: amd64 {amd64[pkg]!r} ({left!r}) != arm64 {arm64[pkg]!r} ({right!r})')
    return errors


def _require_int(value: Any, field: str) -> int:
    if type(value) is not int:
        raise ValueError(f'{field} must be an integer')
    return value


def _hash_regular_file(root: Path, rel_posix: str) -> str:
    path = root / rel_posix
    if path.is_symlink():
        raise ValueError(f'Contract input must not be a symlink: {rel_posix}')
    if not path.is_file():
        raise ValueError(f'Missing contract input file: {rel_posix}')
    data = path.read_bytes()
    if not data:
        raise ValueError(f'Contract input file must not be empty: {rel_posix}')
    return hashlib.sha256(data).hexdigest()


def _hash_directory_files(root: Path, rel_dir: str) -> dict[str, str]:
    directory = root / rel_dir
    if directory.is_symlink():
        raise ValueError(f'Contract input directory must not be a symlink: {rel_dir}')
    if not directory.is_dir():
        raise ValueError(f'Missing contract input directory: {rel_dir}')
    entries: list[str] = []
    for path in sorted(directory.rglob('*'), key=lambda p: p.as_posix()):
        rel = path.relative_to(root).as_posix()
        if path.is_symlink():
            raise ValueError(f'Contract input must not be a symlink: {rel}')
        if path.is_dir():
            continue
        if not path.is_file():
            raise ValueError(f'Contract input must be a regular file: {rel}')
        entries.append(rel)
    if not entries:
        raise ValueError(f'Contract input directory must not be empty: {rel_dir}')
    return {rel: _hash_regular_file(root, rel) for rel in sorted(entries)}


def _collect_flight_interfaces(root: Path) -> dict[str, str]:
    hashes: dict[str, str] = {}
    for rel in FLIGHT_INTERFACES_FILES:
        hashes[rel] = _hash_regular_file(root, rel)
    for rel_dir in FLIGHT_INTERFACES_DIRS:
        hashes.update(_hash_directory_files(root, rel_dir))
    return dict(sorted(hashes.items()))


def _collect_docker_inputs(root: Path) -> dict[str, str]:
    hashes = _hash_directory_files(root, DOCKER_PATCHES_DIR)
    for rel in DOCKER_INPUT_FILES:
        hashes[rel] = _hash_regular_file(root, rel)
    return dict(sorted(hashes.items()))


def _collect_pins_subset(root: Path) -> dict[str, Any]:
    pins_file = root / PINS_PATH
    if pins_file.is_symlink():
        raise ValueError(f'Contract input must not be a symlink: {PINS_PATH}')
    if not pins_file.is_file():
        raise ValueError(f'Missing contract input file: {PINS_PATH}')
    pins = _require_mapping(json.loads(pins_file.read_text(encoding='utf-8')), PINS_PATH)

    px4 = _require_mapping(pins.get('px4'), 'pins.px4')
    px4_msgs = _require_mapping(pins.get('px4_msgs'), 'pins.px4_msgs')
    agent = _require_mapping(pins.get('micro_xrce_dds_agent'), 'pins.micro_xrce_dds_agent')
    superbuild = _require_mapping(agent.get('superbuild'), 'pins.micro_xrce_dds_agent.superbuild')
    if set(superbuild) != _REQUIRED_SUPERBUILD_KEYS:
        missing = sorted(_REQUIRED_SUPERBUILD_KEYS - set(superbuild))
        extra = sorted(set(superbuild) - _REQUIRED_SUPERBUILD_KEYS)
        raise ValueError(
            f'pins.micro_xrce_dds_agent.superbuild must contain exactly '
            f'{sorted(_REQUIRED_SUPERBUILD_KEYS)} (missing={missing}, extra={extra})'
        )
    bt_ros2 = _require_mapping(pins.get('behaviortree_ros2'), 'pins.behaviortree_ros2')
    bt_cpp = _require_mapping(pins.get('behaviortree_cpp'), 'pins.behaviortree_cpp')
    python_pins = _require_mapping(pins.get('python'), 'pins.python')
    constraints = _require_mapping(python_pins.get('constraints'), 'pins.python.constraints')
    requirements = _require_mapping(python_pins.get('requirements'), 'pins.python.requirements')
    setuptools_req = _require_non_empty_str(requirements.get('setuptools'), 'pins.python.requirements.setuptools')
    setuptools_constraint = _require_non_empty_str(constraints.get('setuptools'), 'pins.python.constraints.setuptools')
    if setuptools_constraint != f'=={setuptools_req}':
        raise ValueError(
            f'pins.python.constraints.setuptools ({setuptools_constraint!r}) must match '
            f'requirements.setuptools (=={setuptools_req})'
        )

    return {
        'base_image': _require_pattern(pins.get('base_image'), 'pins.base_image', _PINNED_IMAGE_RE),
        'px4': {
            'version': _require_non_empty_str(px4.get('version'), 'pins.px4.version'),
            'sha': _require_pattern(px4.get('sha'), 'pins.px4.sha', _GIT_SHA_RE),
            'xrce_protocol': _require_non_empty_str(px4.get('xrce_protocol'), 'pins.px4.xrce_protocol'),
        },
        'px4_msgs': {
            'version': _require_non_empty_str(px4_msgs.get('version'), 'pins.px4_msgs.version'),
            'sha': _require_pattern(px4_msgs.get('sha'), 'pins.px4_msgs.sha', _GIT_SHA_RE),
        },
        'micro_xrce_dds_agent': {
            'repo': _require_non_empty_str(agent.get('repo'), 'pins.micro_xrce_dds_agent.repo'),
            'version': _require_non_empty_str(agent.get('version'), 'pins.micro_xrce_dds_agent.version'),
            'sha': _require_pattern(agent.get('sha'), 'pins.micro_xrce_dds_agent.sha', _GIT_SHA_RE),
            'superbuild': {
                k: _require_pattern(superbuild[k], f'pins.micro_xrce_dds_agent.superbuild.{k}', _GIT_SHA_RE)
                for k in sorted(superbuild)
            },
        },
        'behaviortree_ros2': {
            'sha': _require_pattern(bt_ros2.get('sha'), 'pins.behaviortree_ros2.sha', _GIT_SHA_RE),
        },
        'behaviortree_cpp': {
            'apt_package': _require_non_empty_str(bt_cpp.get('apt_package'), 'pins.behaviortree_cpp.apt_package'),
            'allowed_minor_regex': _require_non_empty_str(
                bt_cpp.get('allowed_minor_regex'), 'pins.behaviortree_cpp.allowed_minor_regex'
            ),
        },
        'python': {
            'constraints': {
                'numpy': _require_non_empty_str(constraints.get('numpy'), 'pins.python.constraints.numpy'),
                'setuptools': setuptools_constraint,
            },
            'requirements': {
                'setuptools': setuptools_req,
            },
        },
    }


def _is_docstring_stmt(stmt: ast.stmt) -> bool:
    return isinstance(stmt, ast.Expr) and isinstance(stmt.value, ast.Constant) and isinstance(stmt.value.value, str)


def _assignment_target_and_value(stmt: ast.stmt, path: str) -> tuple[str, ast.expr]:
    if isinstance(stmt, ast.Assign):
        if len(stmt.targets) != 1 or not isinstance(stmt.targets[0], ast.Name):
            raise ValueError(f'Unsupported assignment target in {path}:{stmt.lineno}')
        return stmt.targets[0].id, stmt.value
    if isinstance(stmt, ast.AnnAssign):
        if stmt.simple != 1 or not isinstance(stmt.target, ast.Name) or stmt.value is None:
            raise ValueError(f'Unsupported annotated assignment in {path}:{stmt.lineno}')
        return stmt.target.id, stmt.value
    raise ValueError(f'Unsupported statement {type(stmt).__name__} in {path}:{stmt.lineno}')


def _parse_module(root: Path, rel_posix: str) -> ast.Module:
    path = root / rel_posix
    if path.is_symlink():
        raise ValueError(f'Contract input must not be a symlink: {rel_posix}')
    if not path.is_file():
        raise ValueError(f'Missing contract input file: {rel_posix}')
    source = path.read_text(encoding='utf-8')
    if not source.strip():
        raise ValueError(f'Contract input file must not be empty: {rel_posix}')
    return ast.parse(source, filename=rel_posix)


def _collect_camera_topics(root: Path) -> dict[str, str]:
    tree = _parse_module(root, CAMERA_TOPICS_PATH)
    symbols: dict[str, str] = {}
    for idx, stmt in enumerate(tree.body):
        if idx == 0 and _is_docstring_stmt(stmt):
            continue
        name, value = _assignment_target_and_value(stmt, CAMERA_TOPICS_PATH)
        if name in symbols:
            raise ValueError(f'Duplicate topic symbol {name!r} in {CAMERA_TOPICS_PATH}')
        if not isinstance(value, ast.Constant) or not isinstance(value.value, str) or not value.value.strip():
            raise ValueError(f'Camera topic symbol {name!r} must be a non-empty string literal in {CAMERA_TOPICS_PATH}')
        symbols[name] = value.value
    if not symbols:
        raise ValueError(f'No camera topic constants found in {CAMERA_TOPICS_PATH}')
    return dict(sorted(symbols.items()))


def _resolve_dotted_symbol(expr: ast.expr, imports: dict[str, str], path: str) -> str:
    parts: list[str] = []
    node: ast.expr = expr
    while isinstance(node, ast.Attribute):
        parts.append(node.attr)
        node = node.value
    if not isinstance(node, ast.Name):
        raise ValueError(f'Unsupported msg_cls expression in {path}:{expr.lineno}')
    if node.id not in imports:
        raise ValueError(f'Unresolved msg_cls symbol {node.id!r} in {path}:{expr.lineno}')
    return '.'.join([imports[node.id], *reversed(parts)])


def _extract_call_arg(call: ast.Call, pos: int, kw_name: str, path: str) -> ast.expr:
    has_pos = len(call.args) > pos
    matching_kw = [kw.value for kw in call.keywords if kw.arg == kw_name]
    if len(matching_kw) > 1 or (has_pos and matching_kw):
        raise ValueError(f'Duplicate argument {kw_name!r} in {VERSION_RULE_NAME} call in {path}:{call.lineno}')
    if has_pos:
        return call.args[pos]
    if matching_kw:
        return matching_kw[0]
    raise ValueError(f'Missing argument {kw_name!r} in {VERSION_RULE_NAME} call in {path}:{call.lineno}')


def _collect_px4_topics(root: Path) -> dict[str, Any]:
    tree = _parse_module(root, PX4_TOPICS_PATH)
    imports: dict[str, str] = {}
    bound_names: set[str] = set()
    version_rule: str | None = None
    symbols: dict[str, dict[str, str]] = {}

    for idx, stmt in enumerate(tree.body):
        if idx == 0 and _is_docstring_stmt(stmt):
            continue
        if isinstance(stmt, ast.Import):
            for alias in stmt.names:
                if alias.name == '*':
                    raise ValueError(f'Star imports are not allowed in {PX4_TOPICS_PATH}')
                bound = alias.asname or alias.name.split('.', 1)[0]
                if bound == VERSION_RULE_NAME or bound in bound_names:
                    raise ValueError(f'Shadowed binding {bound!r} in {PX4_TOPICS_PATH}:{stmt.lineno}')
                bound_names.add(bound)
                imports[bound] = alias.name if alias.asname else bound
            continue
        if isinstance(stmt, ast.ImportFrom):
            if stmt.level != 0 or not stmt.module:
                raise ValueError(f'Relative imports are not allowed in {PX4_TOPICS_PATH}:{stmt.lineno}')
            for alias in stmt.names:
                if alias.name == '*':
                    raise ValueError(f'Star imports are not allowed in {PX4_TOPICS_PATH}:{stmt.lineno}')
                bound = alias.asname or alias.name
                if bound == VERSION_RULE_NAME or bound in bound_names:
                    raise ValueError(f'Shadowed binding {bound!r} in {PX4_TOPICS_PATH}:{stmt.lineno}')
                bound_names.add(bound)
                imports[bound] = f'{stmt.module}.{alias.name}'
            continue
        if isinstance(stmt, ast.FunctionDef) and stmt.name == VERSION_RULE_NAME:
            if version_rule is not None or VERSION_RULE_NAME in bound_names:
                raise ValueError(f'Duplicate or shadowed {VERSION_RULE_NAME} definition in {PX4_TOPICS_PATH}')
            bound_names.add(VERSION_RULE_NAME)
            fn_copy = copy.deepcopy(stmt)
            if fn_copy.body and _is_docstring_stmt(fn_copy.body[0]):
                fn_copy.body.pop(0)
            if not fn_copy.body:
                raise ValueError(f'{VERSION_RULE_NAME} body must not be empty in {PX4_TOPICS_PATH}')
            version_rule = ast.unparse(fn_copy)
            continue

        name, value = _assignment_target_and_value(stmt, PX4_TOPICS_PATH)
        if name == VERSION_RULE_NAME or name in bound_names:
            raise ValueError(f'Duplicate or shadowed symbol {name!r} in {PX4_TOPICS_PATH}:{stmt.lineno}')
        if version_rule is None:
            raise ValueError(f'{VERSION_RULE_NAME} must be defined before topic assignments in {PX4_TOPICS_PATH}')
        if not isinstance(value, ast.Call) or not (
            isinstance(value.func, ast.Name) and value.func.id == VERSION_RULE_NAME
        ):
            raise ValueError(f'PX4 topic symbol {name!r} must call {VERSION_RULE_NAME}() in {PX4_TOPICS_PATH}')
        if len(value.args) > 2 or any(kw.arg not in {'base_topic', 'msg_cls'} for kw in value.keywords):
            raise ValueError(f'Unsupported arguments in {VERSION_RULE_NAME}() call for {name!r} in {PX4_TOPICS_PATH}')
        base_expr = _extract_call_arg(value, 0, 'base_topic', PX4_TOPICS_PATH)
        if (
            not isinstance(base_expr, ast.Constant)
            or not isinstance(base_expr.value, str)
            or not base_expr.value.strip()
        ):
            raise ValueError(f'base_topic for {name!r} must be a non-empty string literal in {PX4_TOPICS_PATH}')
        msg_expr = _extract_call_arg(value, 1, 'msg_cls', PX4_TOPICS_PATH)
        bound_names.add(name)
        symbols[name] = {
            'base_topic': base_expr.value,
            'msg_class': _resolve_dotted_symbol(msg_expr, imports, PX4_TOPICS_PATH),
        }

    if version_rule is None:
        raise ValueError(f'Missing {VERSION_RULE_NAME} function in {PX4_TOPICS_PATH}')
    if not symbols:
        raise ValueError(f'No PX4 topic symbols found in {PX4_TOPICS_PATH}')
    return {
        'version_rule': version_rule,
        'symbols': dict(sorted(symbols.items())),
    }


def collect_contract_inputs(root: Path | str = '.') -> dict[str, Any]:
    repo_root = Path(root).resolve()
    if not repo_root.is_dir():
        raise ValueError(f'Repository root is not a directory: {repo_root}')
    return {
        'format_version': _require_int(platform_meta.CONTRACT_FORMAT_VERSION, 'CONTRACT_FORMAT_VERSION'),
        'flight_interfaces': _collect_flight_interfaces(repo_root),
        'pins': _collect_pins_subset(repo_root),
        'docker_inputs': _collect_docker_inputs(repo_root),
        'topics': {
            'camera_tools': _collect_camera_topics(repo_root),
            'px4_flight_adapter': _collect_px4_topics(repo_root),
        },
        'api_versions': {
            'scenario_schema': [
                _require_int(v, 'SCENARIO_SCHEMA_VERSIONS[]') for v in platform_meta.SCENARIO_SCHEMA_VERSIONS
            ],
            'launcher_api': _require_int(platform_meta.LAUNCHER_API_VERSION, 'LAUNCHER_API_VERSION'),
            'bootstrap_api': _require_int(platform_meta.BOOTSTRAP_API_VERSION, 'BOOTSTRAP_API_VERSION'),
            'package_tag_api': _require_int(platform_meta.PACKAGE_TAG_API_VERSION, 'PACKAGE_TAG_API_VERSION'),
            'runtime_env_api': _require_int(platform_meta.RUNTIME_ENV_API_VERSION, 'RUNTIME_ENV_API_VERSION'),
        },
    }


def hash_contract_inputs(inputs: dict[str, Any]) -> str:
    canonical = json.dumps(inputs, sort_keys=True, separators=(',', ':'), ensure_ascii=True).encode('utf-8')
    return 'sha256:' + hashlib.sha256(canonical).hexdigest()


def compute_contract_id(root: Path | str = '.') -> str:
    return hash_contract_inputs(collect_contract_inputs(root))


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root', type=Path, default=Path('.'), help='Repository root (default: .)')
    parser.add_argument('--json', action='store_true', help='Print contract_id and canonical inputs as JSON')
    args = parser.parse_args(argv)
    try:
        inputs = collect_contract_inputs(args.root)
        contract_id = hash_contract_inputs(inputs)
    except (OSError, ValueError, SyntaxError, json.JSONDecodeError) as exc:
        print(f'contract_id error: {exc}', file=sys.stderr)
        return 1
    if args.json:
        print(json.dumps({'contract_id': contract_id, 'inputs': inputs}, sort_keys=True, indent=2))
    else:
        print(contract_id)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
