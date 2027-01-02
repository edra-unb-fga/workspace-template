"""Offline checks for platform identity and the shipped bundle."""

import pytest

import edra_pytest
import platform_meta as meta

pytestmark = pytest.mark.repo
ROOT = edra_pytest.repo_root()

COMMIT = 'a1' * 20
R1 = f'v1.0.0+{COMMIT}'
R2 = 'v1.0.1+' + 'b' * 40
FINGERPRINT = 'sha256:' + 'd' * 64
PX4_SHA = 'e' * 64


def test_format_release_id():
    assert meta.format_release_id('v1.0.0', COMMIT) == R1


@pytest.mark.parametrize('version', ['', ' v1', 'v1\n', 'v1\tbeta', 'v1+beta', None, True])
def test_invalid_version(version):
    with pytest.raises(ValueError, match='version'):
        meta.format_release_id(version, COMMIT)


@pytest.mark.parametrize('commit', [COMMIT.upper(), COMMIT[:-1], 'z' * 40, COMMIT + '\n', None])
def test_invalid_commit(commit):
    with pytest.raises(ValueError, match='commit'):
        meta.format_release_id('v1', commit)


def test_cross_arch_abi_parity_ignores_ros_bloom_timestamps_only():
    amd64 = {
        'ros-lyrical-behaviortree-cpp': '4.11.2-1resolute.20261215.234912',
        'ros-lyrical-rclcpp': '32.0.7-1resolute.20261215.224951',
        'ros-lyrical-cv-bridge': '4.1.0-3resolute.20261215.234643',
        'python3-opencv': '4.10.0+dfsg-1',
        'python3-numpy': '2.3.5-1',
    }
    arm64 = {
        'ros-lyrical-behaviortree-cpp': '4.11.2-1resolute.20261215.235535',
        'ros-lyrical-rclcpp': '32.0.7-1resolute.20261215.224942',
        'ros-lyrical-cv-bridge': '4.1.0-3resolute.20261216.083119',
        'python3-opencv': '4.10.0+dfsg-1',
        'python3-numpy': '2.3.5-1',
    }
    assert meta.check_cross_arch_abi_parity(amd64, arm64) == []
    assert meta.normalize_abi_version('ros-lyrical-rclcpp', amd64['ros-lyrical-rclcpp']) == '32.0.7-1resolute'

    # Debian revision bump fails even when timestamps differ.
    bad_rev = dict(arm64, **{'ros-lyrical-cv-bridge': '4.1.0-4resolute.20261216.083119'})
    assert len(meta.check_cross_arch_abi_parity(amd64, bad_rev)) == 1

    # Non-ROS package timestamp difference fails closed.
    bad_non_ros = dict(arm64, **{'python3-opencv': '4.10.0+dfsg-1.20261216.083119'})
    assert len(meta.check_cross_arch_abi_parity(amd64, bad_non_ros)) == 1

    # Missing package fails closed.
    missing_pkg = dict(arm64)
    missing_pkg.pop('python3-numpy')
    assert 'missing in arm64' in meta.check_cross_arch_abi_parity(amd64, missing_pkg)[0]


@pytest.fixture
def image_meta():
    return {
        'schema': 1,
        'version': 'v1.0.0',
        'commit': COMMIT,
        'release_id': R1,
        'service': 'core',
        'abi_packages': dict.fromkeys(meta.CORE_ABI_APT_PACKAGES, '1.0'),
    }


@pytest.mark.parametrize('service', ['core', 'tools'])
def test_non_sim_meta_forbids_px4_hash(image_meta, service):
    image_meta['service'] = service
    if service == 'tools':
        image_meta['abi_packages'] = {}
    assert meta.validate_platform_meta(image_meta) == image_meta
    image_meta['px4_binary_sha256'] = None
    assert meta.validate_platform_meta(image_meta) == image_meta
    image_meta['px4_binary_sha256'] = PX4_SHA
    with pytest.raises(ValueError, match='px4_binary_sha256'):
        meta.validate_platform_meta(image_meta)


def test_sim_meta_requires_raw_px4_hash(image_meta):
    image_meta['service'] = 'sim'
    image_meta['abi_packages'] = dict.fromkeys(meta.SIM_ABI_APT_PACKAGES, '1.0')
    with pytest.raises(ValueError, match='px4_binary_sha256'):
        meta.validate_platform_meta(image_meta)
    for invalid in (None, PX4_SHA[:-1], FINGERPRINT, 123):
        with pytest.raises(ValueError, match='px4_binary_sha256'):
            meta.validate_platform_meta(image_meta | {'px4_binary_sha256': invalid})
    image_meta['px4_binary_sha256'] = PX4_SHA
    assert meta.validate_platform_meta(image_meta) == image_meta


def test_platform_meta_requires_service_abi_packages(image_meta):
    partial_core = dict(image_meta['abi_packages'])
    removed_core = partial_core.pop(meta.CORE_ABI_APT_PACKAGES[0])
    assert removed_core == '1.0'
    with pytest.raises(ValueError, match=meta.CORE_ABI_APT_PACKAGES[0]):
        meta.validate_platform_meta(image_meta | {'abi_packages': partial_core})

    sim_packages = dict.fromkeys(meta.SIM_ABI_APT_PACKAGES, '1.0')
    sim_packages.pop(meta.SIM_ABI_APT_PACKAGES[0])
    with pytest.raises(ValueError, match=meta.SIM_ABI_APT_PACKAGES[0]):
        meta.validate_platform_meta(
            image_meta | {'service': 'sim', 'px4_binary_sha256': PX4_SHA, 'abi_packages': sim_packages}
        )


@pytest.mark.parametrize(
    ('field', 'invalid'),
    [
        ('service', 'platform'),
        ('release_id', R2),
        ('abi_packages', []),
        ('abi_packages', {'': '1'}),
        ('abi_packages', {1: '1'}),
        ('abi_packages', {'pkg': ' '}),
        ('abi_packages', {'pkg': 1}),
    ],
)
def test_invalid_platform_meta(image_meta, field, invalid):
    with pytest.raises(ValueError, match=field):
        meta.validate_platform_meta(image_meta | {field: invalid})


@pytest.fixture
def stamp():
    return {
        'schema': 1,
        'service': 'core',
        'image_fingerprint': FINGERPRINT,
        'release_id': R1,
        'overlays': ['/workspace/install-core'],
    }


def test_dev_stamp_with_optional_overlay_id(stamp):
    assert meta.validate_dev_stamp(stamp) == stamp
    for overlay_id in (None, 'overlay-1'):
        stamp['overlay_id'] = overlay_id
        assert meta.validate_dev_stamp(stamp) == stamp


def test_core_only_consumer_has_no_sim_overlays(stamp):
    stamp.update(service='sim', overlays=[])
    assert meta.validate_dev_stamp(stamp) == stamp


@pytest.mark.parametrize(
    ('field', 'invalid'),
    [
        ('service', 'tools'),
        ('image_fingerprint', PX4_SHA),
        ('release_id', ''),
        ('release_id', 'v1'),
        ('release_id', f'v 1+{COMMIT}'),
        ('release_id', f'v1+extra+{COMMIT}'),
        ('release_id', R1[:-1]),
        ('overlay_id', 1),
        ('overlay_id', ''),
        ('overlay_id', '   '),
        ('overlays', None),
        ('overlays', 'install'),
        ('overlays', ['']),
        ('overlays', ['  ']),
        ('overlays', ['install', False]),
    ],
)
def test_invalid_dev_stamp(stamp, field, invalid):
    with pytest.raises(ValueError):
        meta.validate_dev_stamp(stamp | {field: invalid})


@pytest.fixture
def manifest():
    def image(service, *platforms):
        return {
            'ref': f'ghcr.io/acme/{service}@{FINGERPRINT}',
            'platforms': dict.fromkeys(platforms, FINGERPRINT),
        }

    return {
        'schema': 1,
        'version': 'v1.0.0',
        'release_id': R1,
        'source': {'repo': 'acme/project', 'commit': COMMIT},
        'images': {
            'core': image('core', 'linux/amd64', 'linux/arm64'),
            'sim': image('sim', 'linux/amd64'),
            'tools': image('tools', 'linux/amd64', 'linux/arm64'),
        },
        'contract': {
            'ros_distro': 'lyrical',
            'python': '3.14',
            'scenario_schema': [2, 3],
        },
        'px4_binary_sha256': PX4_SHA,
        'abi_packages': {
            'core': dict.fromkeys(meta.CORE_ABI_APT_PACKAGES, '1.0'),
            'sim': dict.fromkeys(meta.SIM_ABI_APT_PACKAGES, '1.0'),
        },
        'launcher': {'dir': 'tools', 'entry': 'demo'},
    }


def test_platform_json(manifest):
    assert meta.validate_platform_json(manifest) == manifest


@pytest.mark.parametrize('invalid', [True, 1.0, '1', 2, None])
def test_schema_requires_exact_integer_version(image_meta, stamp, manifest, invalid):
    for validate, data in (
        (meta.validate_platform_meta, image_meta),
        (meta.validate_dev_stamp, stamp),
        (meta.validate_platform_json, manifest),
    ):
        with pytest.raises(ValueError, match='schema'):
            validate(data | {'schema': invalid})


@pytest.mark.parametrize('service', ['core', 'sim', 'tools'])
def test_required_image_architectures_and_pins(manifest, service):
    image = manifest['images'][service]
    for platform in list(image['platforms']):
        digest = image['platforms'].pop(platform)
        with pytest.raises(ValueError, match=platform):
            meta.validate_platform_json(manifest)
        image['platforms'][platform] = PX4_SHA
        with pytest.raises(ValueError, match=platform):
            meta.validate_platform_json(manifest)
        image['platforms'][platform] = digest

    for invalid in ('acme/image:v1', f'@{FINGERPRINT}', f'acme/image@{FINGERPRINT[:-1]}'):
        image['ref'] = invalid
        with pytest.raises(ValueError, match='ref'):
            meta.validate_platform_json(manifest)


@pytest.mark.parametrize('section', ['source', 'contract', 'launcher', 'images'])
def test_required_manifest_fields(manifest, section):
    for field in manifest[section]:
        partial = manifest[section].copy()
        del partial[field]
        with pytest.raises(ValueError, match=field):
            meta.validate_platform_json(manifest | {section: partial})


@pytest.mark.parametrize(
    ('field', 'invalid'),
    [
        ('release_id', R2),
        ('px4_binary_sha256', FINGERPRINT),
        ('px4_binary_sha256', 'g' * 64),
        ('abi_packages', []),
        ('abi_packages', {}),
        ('abi_packages', {'core': dict.fromkeys(meta.CORE_ABI_APT_PACKAGES, '1.0')}),
        ('abi_packages', {'sim': dict.fromkeys(meta.SIM_ABI_APT_PACKAGES, '1.0')}),
        (
            'abi_packages',
            {
                'core': dict.fromkeys(meta.CORE_ABI_APT_PACKAGES, '1.0'),
                'sim': dict.fromkeys(meta.SIM_ABI_APT_PACKAGES, '1.0'),
                'typo': {'pkg': '1.0'},
            },
        ),
        (
            'abi_packages',
            {
                1: dict.fromkeys(meta.CORE_ABI_APT_PACKAGES, '1.0'),
                'sim': dict.fromkeys(meta.SIM_ABI_APT_PACKAGES, '1.0'),
            },
        ),
        ('abi_packages', {'core': {}, 'sim': dict.fromkeys(meta.SIM_ABI_APT_PACKAGES, '1.0')}),
        (
            'abi_packages',
            {
                'core': dict.fromkeys(meta.CORE_ABI_APT_PACKAGES[:-1], '1.0'),
                'sim': dict.fromkeys(meta.SIM_ABI_APT_PACKAGES, '1.0'),
            },
        ),
        ('abi_packages', {'sim': []}),
        ('abi_packages', {'core': {'pkg': 1}}),
        ('source', None),
        ('images', []),
        ('contract', None),
        ('launcher', 'tools/demo'),
    ],
)
def test_invalid_manifest(manifest, field, invalid):
    with pytest.raises(ValueError, match=field):
        meta.validate_platform_json(manifest | {field: invalid})


def test_missing_manifest_release_id(manifest):
    del manifest['release_id']
    with pytest.raises(ValueError, match='release_id'):
        meta.validate_platform_json(manifest)


@pytest.mark.parametrize(
    ('field', 'invalid'),
    [
        ('ros_distro', ''),
        ('python', 3.14),
        ('scenario_schema', [2.0]),
        ('scenario_schema', [1]),
    ],
)
def test_invalid_contract(manifest, field, invalid):
    manifest['contract'][field] = invalid
    with pytest.raises(ValueError, match=field):
        meta.validate_platform_json(manifest)


def test_shipped_compose_files_in_checkout():
    assert meta.select_shipped_compose_files(ROOT) == [
        'compose.dev.yaml',
        'compose.drawings.yaml',
        'compose.dri.yaml',
        'compose.gui.yaml',
        'compose.models.yaml',
        'compose.nvidia.yaml',
        'compose.software.yaml',
        'compose.yaml',
    ]


def test_shipped_compose_files_exclude_upstream_only(tmp_path):
    for name in ('compose.build.yaml', 'compose.platform-dev.yaml', 'compose.models.yaml', 'compose.yaml'):
        (tmp_path / name).touch()
    assert meta.select_shipped_compose_files(tmp_path) == ['compose.models.yaml', 'compose.yaml']


def test_unknown_compose_file_requires_shipping_decision(tmp_path):
    (tmp_path / 'compose.rogue.yaml').touch()
    with pytest.raises(ValueError, match=r'compose\.rogue\.yaml'):
        meta.select_shipped_compose_files(tmp_path)


def test_select_shipped_compose_files_rejects_symlinks_and_directories(tmp_path):
    broken = tmp_path / 'compose.broken.yaml'
    broken.symlink_to('/nonexistent')
    with pytest.raises(ValueError, match=r'symlink.*compose\.broken\.yaml'):
        meta.select_shipped_compose_files(tmp_path)
    broken.unlink()

    target = tmp_path / 'real.yaml'
    target.write_text('services: {}\n', encoding='utf-8')
    linked = tmp_path / 'compose.yaml'
    linked.symlink_to(target)
    with pytest.raises(ValueError, match=r'symlink.*compose\.yaml'):
        meta.select_shipped_compose_files(tmp_path)
    linked.unlink()

    folder = tmp_path / 'compose.extra.yaml'
    folder.mkdir()
    with pytest.raises(ValueError, match=r'regular file.*compose\.extra\.yaml'):
        meta.select_shipped_compose_files(tmp_path)
