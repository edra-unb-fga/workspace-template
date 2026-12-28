"""Shared platform bundle, image identity and development overlay contracts."""

import re
from pathlib import Path

PLATFORM_ROOT_DEFAULT = '/opt/reference'
PLATFORM_META_RELPATH = 'platform-meta.json'
PLATFORM_META_PATH = f'{PLATFORM_ROOT_DEFAULT}/{PLATFORM_META_RELPATH}'
OVERLAY_ROOT = '/opt/overlay'
OVERLAY_INSTALL_DIR = f'{OVERLAY_ROOT}/install'
OVERLAY_ID_PATH = f'{OVERLAY_ROOT}/overlay-id'
DEV_STAMP_FILENAME = '.edra-stamp'
PLATFORM_LOCK_FILENAME = '.edra-platform'
PLATFORM_BUNDLE_ROOT = '/platform'

LABEL_RELEASE_ID = 'org.edra.platform.release'
LABEL_CONTRACT_ID = 'org.edra.platform.contract'
LABEL_SERVICE = 'org.edra.platform.service'
LABEL_VERSION = 'org.opencontainers.image.version'
LABEL_REVISION = 'org.opencontainers.image.revision'
REQUIRED_IMAGE_LABELS = (LABEL_RELEASE_ID, LABEL_CONTRACT_ID, LABEL_SERVICE, LABEL_VERSION, LABEL_REVISION)

ENV_SERVICE = 'EDRA_SERVICE'
ENV_PLATFORM_ROOT = 'REFERENCE_PLATFORM_ROOT'
ENV_PROJECT_ROOT = 'REFERENCE_PROJECT_ROOT'
ENV_OVERLAYS = 'REFERENCE_OVERLAYS'
ENV_SKIP_DEV_OVERLAY = 'EDRA_SKIP_DEV_OVERLAY'
ENV_EXPECT_RELEASE = 'EDRA_EXPECT_RELEASE'
ENV_EXPECT_CONTRACT = 'EDRA_EXPECT_CONTRACT'
ENV_EXPECT_SERVICE = 'EDRA_EXPECT_SERVICE'
ENV_SCENARIO_PATH = 'REFERENCE_SCENARIO_PATH'
ENV_PLATFORM_JSON = 'EDRA_PLATFORM_JSON'
ENV_PLATFORM_SRC = 'EDRA_PLATFORM_SRC'
ENV_PLATFORM_LOCAL = 'EDRA_PLATFORM_LOCAL'
ENV_OFFLINE = 'EDRA_OFFLINE'

PLATFORM_META_SCHEMA = 1
PLATFORM_JSON_SCHEMA = 1
DEV_STAMP_SCHEMA = 1
CONTRACT_FORMAT_VERSION = 1
SCENARIO_SCHEMA_VERSIONS = (1, 2)
LAUNCHER_API_VERSION = 1
BOOTSTRAP_API_VERSION = 1
PACKAGE_TAG_API_VERSION = 1
RUNTIME_ENV_API_VERSION = 1

SERVICES = ('core', 'sim', 'tools', 'platform')
RUNTIME_SERVICES = ('core', 'sim')
CORE_ABI_APT_PACKAGES = (
    'ros-lyrical-behaviortree-cpp',
    'ros-lyrical-rclcpp',
    'ros-lyrical-cv-bridge',
    'python3-opencv',
    'python3-numpy',
)
SIM_ABI_APT_PACKAGES = (
    'ros-lyrical-rclcpp',
    'ros-lyrical-ros-gz-bridge',
    'ros-lyrical-rviz2',
    'gz-jetty',
    'python3-opencv',
    'python3-numpy',
)

UPSTREAM_ONLY_COMPOSE_FILES = frozenset({'compose.build.yaml', 'compose.platform-dev.yaml', 'compose.project.yaml'})
SHIPPED_COMPOSE_ALLOWLIST = frozenset(
    {
        'compose.yaml',
        'compose.dev.yaml',
        'compose.gui.yaml',
        'compose.dri.yaml',
        'compose.nvidia.yaml',
        'compose.software.yaml',
        'compose.models.yaml',
    }
)

_SHA256 = r'[0-9a-f]{64}'
_DIGEST = f'sha256:{_SHA256}'
_IMAGE_PLATFORMS = {
    'core': ('linux/amd64', 'linux/arm64'),
    'sim': ('linux/amd64',),
    'tools': ('linux/amd64', 'linux/arm64'),
}
_REQUIRED_ABI_PACKAGES = {
    'core': CORE_ABI_APT_PACKAGES,
    'sim': SIM_ABI_APT_PACKAGES,
}


def select_shipped_compose_files(root: Path) -> list[str]:
    """Require an explicit shipping decision for every root Compose file."""
    names = set()
    for path in sorted(root.glob('compose*.yaml')):
        if path.is_symlink():
            raise ValueError(f'Compose entry must not be a symlink: {path.name}')
        if not path.is_file():
            raise ValueError(f'Compose entry must be a regular file: {path.name}')
        names.add(path.name)
    unknown = names - UPSTREAM_ONLY_COMPOSE_FILES - SHIPPED_COMPOSE_ALLOWLIST
    if unknown:
        raise ValueError(f'Unknown Compose files: {", ".join(sorted(unknown))}')
    return sorted(names - UPSTREAM_ONLY_COMPOSE_FILES)


def _mapping(value, field: str) -> dict:
    if not isinstance(value, dict):
        raise ValueError(f'{field} must be an object')
    return value


def _string(value, field: str, pattern: str | None = None) -> str:
    if not isinstance(value, str) or not value.strip():
        raise ValueError(f'{field} must be a non-empty string')
    if pattern is not None and not re.fullmatch(pattern, value):
        raise ValueError(f'Invalid {field}: {value!r}')
    return value


def _version(value, field: str, expected: int) -> None:
    if type(value) is not int or value != expected:
        raise ValueError(f'{field} must be the integer {expected}')


def _validate_schema(data: dict, name: str, expected: int) -> None:
    _mapping(data, name)
    _version(data.get('schema'), 'schema', expected)


def format_release_id(version: str, commit: str) -> str:
    """Bind the version to the full Git commit ID."""
    _string(version, 'version', r'[^\s+]+')
    _string(commit, 'commit', r'[0-9a-f]{40}')
    return f'{version}+{commit}'


def check_release_pairing(
    expected_release_id: str, expected_contract_id: str, actual_release_id: str, actual_contract_id: str
) -> list[str]:
    """Report both identity checks independently, even when a contract spans releases."""
    errors = []
    for field, expected, actual in (
        ('release_id', expected_release_id, actual_release_id),
        ('contract_id', expected_contract_id, actual_contract_id),
    ):
        if not isinstance(expected, str) or not expected.strip():
            errors.append(f'Missing expected {field}')
        elif not isinstance(actual, str) or not actual.strip():
            errors.append(f'Missing actual {field}')
        elif expected != actual:
            errors.append(f'{field} mismatch: expected {expected!r}, got {actual!r}')
    return errors


def _validate_release(data: dict, commit: str) -> None:
    if data.get('release_id') != format_release_id(data.get('version'), commit):
        raise ValueError('release_id must match version and commit')


def _validate_packages(packages: dict, *, required: tuple[str, ...] = ()) -> None:
    packages = _mapping(packages, 'abi_packages')
    for name, version in packages.items():
        _string(name, 'abi_packages package name')
        _string(version, f'abi_packages.{name}')
    missing = [pkg for pkg in required if pkg not in packages]
    if missing:
        raise ValueError(f'abi_packages missing required packages: {", ".join(missing)}')


def validate_platform_meta(data: dict) -> dict:
    """Check a single image's platform-meta.json and return it unchanged."""
    _validate_schema(data, 'platform-meta.json', PLATFORM_META_SCHEMA)
    _validate_release(data, data.get('commit'))
    _string(data.get('contract_id'), 'contract_id', _DIGEST)
    service = _string(data.get('service'), 'service')
    if service not in _IMAGE_PLATFORMS:
        raise ValueError(f'Invalid image service: {service!r}')
    _validate_packages(data.get('abi_packages'), required=_REQUIRED_ABI_PACKAGES.get(service, ()))
    px4 = data.get('px4_binary_sha256')
    if service == 'sim':
        _string(px4, 'px4_binary_sha256', _SHA256)
    elif px4 is not None:
        raise ValueError('px4_binary_sha256 is only valid for sim')
    return data


def validate_dev_stamp(data: dict) -> dict:
    """Check the image and overlays used for a development build."""
    _validate_schema(data, DEV_STAMP_FILENAME, DEV_STAMP_SCHEMA)
    if data.get('service') not in RUNTIME_SERVICES:
        raise ValueError('Invalid development service')
    _string(data.get('image_fingerprint'), 'image_fingerprint', _DIGEST)
    release_id = _string(data.get('release_id'), 'release_id')
    version, _, commit = release_id.partition('+')
    format_release_id(version, commit)
    _string(data.get('contract_id'), 'contract_id', _DIGEST)
    if data.get('overlay_id') is not None:
        _string(data['overlay_id'], 'overlay_id')
    overlays = data.get('overlays')
    if not isinstance(overlays, list):
        raise ValueError('overlays must be a list of strings')
    for path in overlays:
        _string(path, 'overlays[]')
    return data


def _validate_images(images: dict) -> None:
    for service, required in _IMAGE_PLATFORMS.items():
        field = f'images.{service}'
        image = _mapping(images.get(service), field)
        _string(image.get('ref'), f'{field}.ref', rf'[^\s@]+@{_DIGEST}')
        platforms = _mapping(image.get('platforms'), f'{field}.platforms')
        for platform in required:
            if platform not in platforms:
                raise ValueError(f'{field}.platforms must include {platform}')
        for platform, digest in platforms.items():
            _string(platform, f'{field} platform')
            _string(digest, f'{field}.platforms.{platform}', _DIGEST)


def _validate_contract(contract: dict) -> None:
    _string(contract.get('id'), 'contract.id', _DIGEST)
    _string(contract.get('ros_distro'), 'contract.ros_distro')
    _string(contract.get('python'), 'contract.python')
    schemas = contract.get('scenario_schema')
    if schemas != list(SCENARIO_SCHEMA_VERSIONS) or any(type(v) is not int for v in schemas):
        raise ValueError(f'contract.scenario_schema must be {list(SCENARIO_SCHEMA_VERSIONS)}')
    for field, version in (
        ('launcher_api', LAUNCHER_API_VERSION),
        ('bootstrap_api', BOOTSTRAP_API_VERSION),
        ('package_tag_api', PACKAGE_TAG_API_VERSION),
        ('runtime_env_api', RUNTIME_ENV_API_VERSION),
    ):
        _version(contract.get(field), f'contract.{field}', version)


def validate_platform_json(data: dict) -> dict:
    """Check the bundle manifest, including per-service ABI package versions."""
    _validate_schema(data, 'platform.json', PLATFORM_JSON_SCHEMA)
    source = _mapping(data.get('source'), 'source')
    _string(source.get('repo'), 'source.repo')
    _validate_release(data, source.get('commit'))
    _validate_images(_mapping(data.get('images'), 'images'))
    _validate_contract(_mapping(data.get('contract'), 'contract'))
    _string(data.get('px4_binary_sha256'), 'px4_binary_sha256', _SHA256)
    abi_by_service = _mapping(data.get('abi_packages'), 'abi_packages')
    for service, packages in abi_by_service.items():
        _string(service, 'abi_packages service')
        if service not in _IMAGE_PLATFORMS:
            raise ValueError(f'Invalid abi_packages service: {service!r}')
        _validate_packages(packages, required=_REQUIRED_ABI_PACKAGES.get(service, ()))
    missing_services = [service for service in RUNTIME_SERVICES if service not in abi_by_service]
    if missing_services:
        raise ValueError(f'abi_packages missing required services: {", ".join(missing_services)}')
    launcher = _mapping(data.get('launcher'), 'launcher')
    _string(launcher.get('dir'), 'launcher.dir')
    _string(launcher.get('entry'), 'launcher.entry')
    return data
