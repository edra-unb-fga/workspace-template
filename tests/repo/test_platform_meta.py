"""Offline checks for platform identity and the shipped bundle."""

import pytest

import edra_pytest
import platform_meta as meta

pytestmark = pytest.mark.repo
ROOT = edra_pytest.repo_root()

COMMIT = 'a1' * 20
R1 = f'v1.0.0+{COMMIT}'
R2 = 'v1.0.1+' + 'b' * 40
CONTRACT = 'sha256:' + 'c' * 64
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


def test_exact_pairing():
    assert meta.check_release_pairing(R1, CONTRACT, R1, CONTRACT) == []


def test_r2_cannot_replace_r1_even_with_the_same_contract():
    (error,) = meta.check_release_pairing(R1, CONTRACT, R2, CONTRACT)
    assert 'release_id' in error and R1 in error and R2 in error


def test_contract_mismatch_is_independent_of_release():
    other = 'sha256:' + '0' * 64
    (error,) = meta.check_release_pairing(R1, CONTRACT, R1, other)
    assert 'contract_id' in error
    assert len(meta.check_release_pairing(R1, CONTRACT, R2, other)) == 2


@pytest.mark.parametrize('missing', ['', None, '  '])
def test_missing_pairing_values_fail_even_when_equal(missing):
    for index in range(4):
        ids = [R1, CONTRACT, R1, CONTRACT]
        ids[index] = missing
        assert meta.check_release_pairing(*ids)
    assert meta.check_release_pairing(missing, CONTRACT, missing, CONTRACT)
    assert meta.check_release_pairing(R1, missing, R1, missing)


@pytest.fixture
def image_meta():
    return {
        'schema': 1,
        'version': 'v1.0.0',
        'commit': COMMIT,
        'release_id': R1,
        'contract_id': CONTRACT,
        'service': 'core',
        'abi_packages': {'python3-numpy': '2.3.5'},
    }


@pytest.mark.parametrize('service', ['core', 'tools'])
def test_non_sim_meta_forbids_px4_hash(image_meta, service):
    image_meta['service'] = service
    assert meta.validate_platform_meta(image_meta) == image_meta
    image_meta['px4_binary_sha256'] = None
    assert meta.validate_platform_meta(image_meta) == image_meta
    image_meta['px4_binary_sha256'] = PX4_SHA
    with pytest.raises(ValueError, match='px4_binary_sha256'):
        meta.validate_platform_meta(image_meta)


def test_sim_meta_requires_raw_px4_hash(image_meta):
    image_meta['service'] = 'sim'
    with pytest.raises(ValueError, match='px4_binary_sha256'):
        meta.validate_platform_meta(image_meta)
    for invalid in (None, PX4_SHA[:-1], FINGERPRINT, 123):
        with pytest.raises(ValueError, match='px4_binary_sha256'):
            meta.validate_platform_meta(image_meta | {'px4_binary_sha256': invalid})
    image_meta['px4_binary_sha256'] = PX4_SHA
    assert meta.validate_platform_meta(image_meta) == image_meta


@pytest.mark.parametrize(
    ('field', 'invalid'),
    [
        ('service', 'platform'),
        ('release_id', R2),
        ('contract_id', PX4_SHA),
        ('contract_id', CONTRACT[:-1]),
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
        'contract_id': CONTRACT,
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
        ('contract_id', 'sha256:' + 'X' * 64),
        ('overlay_id', 1),
        ('overlays', None),
        ('overlays', 'install'),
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
            'id': CONTRACT,
            'ros_distro': 'lyrical',
            'python': '3.14',
            'scenario_schema': [1, 2],
            'launcher_api': 1,
            'bootstrap_api': 1,
            'package_tag_api': 1,
            'runtime_env_api': 1,
        },
        'px4_binary_sha256': PX4_SHA,
        'abi_packages': {'core': {'python3-numpy': '2.3.5'}, 'sim': {'gz-jetty': '1.0'}},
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
        ('px4_binary_sha256', CONTRACT),
        ('px4_binary_sha256', 'g' * 64),
        ('abi_packages', []),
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
        ('id', PX4_SHA),
        ('ros_distro', ''),
        ('python', 3.14),
        ('scenario_schema', [True, 2]),
        ('scenario_schema', [1]),
        ('launcher_api', True),
        ('bootstrap_api', 1.0),
        ('package_tag_api', 2),
        ('runtime_env_api', '1'),
    ],
)
def test_invalid_contract(manifest, field, invalid):
    manifest['contract'][field] = invalid
    with pytest.raises(ValueError, match=field):
        meta.validate_platform_json(manifest)


def test_shipped_compose_files_in_checkout():
    assert meta.select_shipped_compose_files(ROOT) == [
        'compose.dev.yaml',
        'compose.dri.yaml',
        'compose.gui.yaml',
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
