import copy
import email.message
import hashlib
import importlib.util
import io
import json
import urllib.error
import urllib.request

import pytest

import edra_pytest

pytestmark = pytest.mark.repo

ROOT = edra_pytest.repo_root()
MODULE_PATH = ROOT / 'tools' / 'image_fingerprint.py'
SPEC = importlib.util.spec_from_file_location('image_fingerprint', MODULE_PATH)
fp = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(fp)

LAYER_A = 'sha256:' + 'a' * 64
LAYER_B = 'sha256:' + 'b' * 64
LAYER_C = 'sha256:' + 'c' * 64


def _docker_doc():
    return {
        'Id': 'sha256:' + '1' * 64,
        'Created': '2026-12-18T21:07:53Z',
        'Architecture': 'amd64',
        'Os': 'linux',
        'RootFS': {'Type': 'layers', 'Layers': [LAYER_A, LAYER_B]},
        'Config': {
            'Env': ['PATH=/usr/bin', 'ROS_DISTRO=lyrical'],
            'Entrypoint': ['/opt/reference/docker/entrypoint-core.sh'],
            'Cmd': [],
            'WorkingDir': '/opt/reference',
            'User': '',
            'Labels': {'org.opencontainers.image.created': '2026-12-18T21:07:53Z'},
            'Shell': ['/bin/bash', '-o', 'pipefail', '-c'],
        },
    }


def _oci_doc():
    return {
        'created': '2026-12-18T21:47:45Z',
        'architecture': 'amd64',
        'os': 'linux',
        'rootfs': {'type': 'layers', 'diff_ids': [LAYER_A, LAYER_B]},
        'config': {
            'Env': ['PATH=/usr/bin', 'ROS_DISTRO=lyrical'],
            'Entrypoint': ['/opt/reference/docker/entrypoint-core.sh'],
            'WorkingDir': '/opt/reference',
            'Labels': {'org.opencontainers.image.created': '2026-12-18T21:47:45Z'},
        },
        'history': [{'created': '2026-12-18T21:47:45Z', 'created_by': 'WORKDIR /opt/reference'}],
    }


class _FakeResponse:
    def __init__(self, payload: bytes):
        self._payload = payload

    def read(self) -> bytes:
        return self._payload

    def __enter__(self):
        return self

    def __exit__(self, exc_type, exc, tb):
        return False


class _FakeOpener:
    def __init__(self, handler):
        self._handler = handler
        self.requests: list[urllib.request.Request] = []

    def open(self, req, timeout=None):
        self.requests.append(req)
        return self._handler(req)


def _http_401(url: str, challenge: str) -> urllib.error.HTTPError:
    headers = email.message.Message()
    headers['WWW-Authenticate'] = challenge
    return urllib.error.HTTPError(url, 401, 'Unauthorized', headers, io.BytesIO(b''))


def test_docker_inspect_and_oci_config_match_ignoring_volatile_metadata():
    docker_doc = _docker_doc()
    oci_doc = _oci_doc()
    h_docker = fp.fingerprint_from_docker_inspect(docker_doc)
    h_oci = fp.fingerprint_from_oci_config(oci_doc)
    assert fp.SHA256_RE.match(h_docker)
    assert h_docker == h_oci

    oci_none = copy.deepcopy(oci_doc)
    oci_none['config']['Cmd'] = None
    assert fp.fingerprint_from_oci_config(oci_none) == h_docker


@pytest.mark.parametrize(
    'mutate',
    [
        lambda d: d['rootfs']['diff_ids'].append(LAYER_C),
        lambda d: d['rootfs'].__setitem__('diff_ids', [LAYER_B, LAYER_A]),
        lambda d: d['config']['Env'].append('EXTRA=1'),
        lambda d: d['config'].__setitem__('Entrypoint', ['/bin/sh']),
        lambda d: d['config'].__setitem__('Cmd', ['--flag']),
        lambda d: d['config'].__setitem__('WorkingDir', '/tmp'),
        lambda d: d['config'].__setitem__('User', '1000:1000'),
        lambda d: d.__setitem__('architecture', 'arm64'),
        lambda d: d.__setitem__('os', 'windows'),
    ],
)
def test_fingerprint_changes_on_execution_relevant_mutation(mutate):
    base = _oci_doc()
    baseline_hash = fp.fingerprint_from_oci_config(base)
    mutated = copy.deepcopy(base)
    mutate(mutated)
    assert fp.fingerprint_from_oci_config(mutated) != baseline_hash


def test_fingerprint_rejects_malformed_inputs():
    bad_empty = _oci_doc()
    bad_empty['rootfs']['diff_ids'] = []
    with pytest.raises(ValueError):
        fp.fingerprint_from_oci_config(bad_empty)

    bad_layer = _oci_doc()
    bad_layer['rootfs']['diff_ids'] = ['not-a-digest']
    with pytest.raises(ValueError):
        fp.fingerprint_from_oci_config(bad_layer)

    bad_type = _oci_doc()
    bad_type['rootfs']['type'] = 'overlay'
    with pytest.raises(ValueError):
        fp.fingerprint_from_oci_config(bad_type)

    bad_arch = _oci_doc()
    bad_arch['architecture'] = ''
    with pytest.raises(ValueError):
        fp.fingerprint_from_oci_config(bad_arch)

    with pytest.raises(ValueError):
        fp.main(['verify-local', 'reference-core:ci', 'bad-expected'])


def test_redirect_handler_strips_auth_cross_origin_and_blocks_downgrade():
    handler = fp._StripAuthOnCrossOriginRedirect()
    req = urllib.request.Request(
        'https://ghcr.io/v2/org/repo/blobs/' + LAYER_A,
        headers={'Authorization': 'Bearer secret', 'Accept': '*/*'},
    )
    req.add_unredirected_header('Authorization', 'Bearer secret')

    same_origin = handler.redirect_request(req, None, 302, 'Found', {}, 'https://ghcr.io/v2/other/path')
    assert same_origin.get_header('Authorization') == 'Bearer secret'

    cross_origin = handler.redirect_request(
        req, None, 302, 'Found', {}, 'https://pkg-containers.githubusercontent.com/blob?sig=1'
    )
    assert all(k.lower() != 'authorization' for k in cross_origin.headers)
    assert all(k.lower() != 'authorization' for k in cross_origin.unredirected_hdrs)

    with pytest.raises(RuntimeError, match='insecure redirect'):
        handler.redirect_request(req, None, 302, 'Found', {}, 'http://ghcr.io/insecure')


def test_registry_fingerprint_bearer_auth_and_fail_closed_checks(monkeypatch):
    oci_doc = _oci_doc()
    cfg_bytes = json.dumps(oci_doc).encode('utf-8')
    cfg_digest = 'sha256:' + hashlib.sha256(cfg_bytes).hexdigest()
    expected_fp = fp.fingerprint_from_oci_config(oci_doc)

    manifest_bytes = json.dumps({'schemaVersion': 2, 'config': {'digest': cfg_digest}}).encode('utf-8')
    manifest_digest = 'sha256:' + hashlib.sha256(manifest_bytes).hexdigest()
    ref = f'ghcr.io/edra-unb-fga/workspace-template/core@{manifest_digest}'

    monkeypatch.setattr(fp.subprocess, 'check_output', lambda cmd: manifest_bytes)

    def _handler(req):
        if req.full_url.startswith('https://ghcr.io/v2/'):
            if req.get_header('Authorization') == 'Bearer tok-123':
                return _FakeResponse(cfg_bytes)
            raise _http_401(
                req.full_url,
                'Bearer realm="https://ghcr.io/token?existing=1",service="ghcr.io",scope="repository:edra-unb-fga/workspace-template/core:pull"',
            )
        if req.full_url.startswith('https://ghcr.io/token?'):
            assert 'existing=1' in req.full_url
            assert 'service=ghcr.io' in req.full_url
            assert 'scope=repository%3Aedra-unb-fga%2Fworkspace-template%2Fcore%3Apull' in req.full_url
            assert req.get_header('Authorization', '').startswith('Basic ')
            return _FakeResponse(json.dumps({'token': 'tok-123'}).encode('utf-8'))
        raise AssertionError(f'Unexpected URL: {req.full_url}')

    opener = _FakeOpener(_handler)
    actual_fp = fp.registry_fingerprint(ref, username='bot', password='pw', opener=opener)
    assert actual_fp == expected_fp
    assert len(opener.requests) == 3

    # Manifest bytes mismatch fails closed.
    bad_manifest_ref = f'ghcr.io/edra-unb-fga/workspace-template/core@sha256:{"0" * 64}'
    with pytest.raises(RuntimeError, match='Manifest digest mismatch'):
        fp.registry_fingerprint(bad_manifest_ref, opener=opener)

    # Manifest list / index fails closed.
    index_bytes = json.dumps({'schemaVersion': 2, 'manifests': []}).encode('utf-8')
    index_digest = 'sha256:' + hashlib.sha256(index_bytes).hexdigest()
    monkeypatch.setattr(fp.subprocess, 'check_output', lambda cmd: index_bytes)
    with pytest.raises(ValueError, match='manifest list/index'):
        fp.registry_fingerprint(f'ghcr.io/org/repo@{index_digest}', opener=opener)

    # Restore single manifest, then test corrupted config blob digest.
    monkeypatch.setattr(fp.subprocess, 'check_output', lambda cmd: manifest_bytes)
    bad_blob_opener = _FakeOpener(lambda req: _FakeResponse(b'corrupted'))
    with pytest.raises(RuntimeError, match='Blob digest mismatch'):
        fp.registry_fingerprint(ref, opener=bad_blob_opener)

    # Non-HTTPS and untrusted bearer realms fail closed.
    with pytest.raises(RuntimeError, match='HTTPS URL'):
        fp.parse_bearer_challenge('Bearer realm="http://ghcr.io/token",service="ghcr.io"', registry='ghcr.io')
    with pytest.raises(RuntimeError, match='Untrusted GHCR'):
        fp.parse_bearer_challenge('Bearer realm="https://evil.example/token",service="ghcr.io"', registry='ghcr.io')
    with pytest.raises(RuntimeError, match='Untrusted GHCR'):
        fp.parse_bearer_challenge('Bearer realm="https://ghcr.io/other",service="ghcr.io"', registry='ghcr.io')
    with pytest.raises(RuntimeError, match='Untrusted bearer challenge realm'):
        fp.parse_bearer_challenge('Bearer realm="https://other.example/token"', registry='registry.internal:5000')
    assert (
        fp.parse_bearer_challenge(
            'Bearer realm="https://registry.internal:5000/v2/token"',
            registry='registry.internal:5000',
        )['realm']
        == 'https://registry.internal:5000/v2/token'
    )

    # Cross-origin 401 challenge (e.g. after CDN redirect) must never trigger a token request.
    cross_origin_opener = _FakeOpener(
        lambda req: (_ for _ in ()).throw(
            _http_401(
                'https://pkg-containers.githubusercontent.com/blob',
                'Bearer realm="https://ghcr.io/token",service="ghcr.io",scope="repository:org/repo:pull"',
            )
        )
    )
    with pytest.raises(RuntimeError, match='untrusted origin'):
        fp.fetch_registry_blob(
            'ghcr.io',
            'org/repo',
            cfg_digest,
            username='bot',
            password='pw',
            opener=cross_origin_opener,
        )
    assert len(cross_origin_opener.requests) == 1


def test_registry_config_and_labels_and_cli_require_label(monkeypatch):
    oci_doc = _oci_doc()
    oci_doc['config']['Labels'] = {
        'org.edra.platform.service': 'core',
        'org.edra.platform.release': 'v1.0.0+' + 'a' * 40,
    }
    cfg_bytes = json.dumps(oci_doc).encode('utf-8')
    cfg_digest = 'sha256:' + hashlib.sha256(cfg_bytes).hexdigest()
    expected_fp = fp.fingerprint_from_oci_config(oci_doc)
    manifest_bytes = json.dumps({'schemaVersion': 2, 'config': {'digest': cfg_digest}}).encode('utf-8')
    manifest_digest = 'sha256:' + hashlib.sha256(manifest_bytes).hexdigest()
    ref = f'ghcr.io/org/core@{manifest_digest}'

    monkeypatch.setattr(fp.subprocess, 'check_output', lambda cmd: manifest_bytes)
    monkeypatch.setattr(fp, 'fetch_registry_blob', lambda *a, **kw: cfg_bytes)

    doc, labels = fp.registry_config_and_labels(ref)
    assert doc == oci_doc
    assert labels == oci_doc['config']['Labels']

    fp.verify_oci_labels(labels, {'org.edra.platform.service': 'core'})
    with pytest.raises(ValueError, match='missing label'):
        fp.verify_oci_labels(labels, {'org.edra.platform.contract': 'sha256:' + '0' * 64})
    with pytest.raises(ValueError, match='mismatch'):
        fp.verify_oci_labels(labels, {'org.edra.platform.service': 'sim'})

    # CLI: fingerprint + repeatable --require-label (both forms).
    assert (
        fp.main(
            [
                'verify-registry',
                ref,
                expected_fp,
                '--require-label',
                'org.edra.platform.service=core',
                '--require-label=org.edra.platform.release=v1.0.0+' + 'a' * 40,
            ]
        )
        == 0
    )
    # CLI: labels-only mode (for platform scratch image).
    assert fp.main(['verify-registry', ref, '--require-label', 'org.edra.platform.service=core']) == 0

    with pytest.raises(SystemExit, match='label mismatch'):
        fp.main(['verify-registry', ref, expected_fp, '--require-label', 'org.edra.platform.service=sim'])
    with pytest.raises(SystemExit, match='label mismatch'):
        fp.main(['verify-registry', ref, '--require-label', 'org.edra.platform.missing=1'])
    with pytest.raises(SystemExit, match='fingerprint mismatch'):
        fp.main(['verify-registry', ref, 'sha256:' + '0' * 64, '--require-label', 'org.edra.platform.service=core'])

    with pytest.raises(ValueError, match='KEY=VALUE'):
        fp.main(['verify-registry', ref, '--require-label', 'bad-label'])
    with pytest.raises(ValueError, match='Conflicting'):
        fp.main(['verify-registry', ref, '--require-label', 'k=1', '--require-label', 'k=2'])

    # Missing both expected fingerprint and --require-label returns usage exit 2.
    assert fp.main(['verify-registry', ref]) == 2
    assert fp.main(['verify-registry', ref, '--require-label']) == 2

    # Non-string Labels mapping fails closed.
    bad_labels = copy.deepcopy(oci_doc)
    bad_labels['config']['Labels'] = {'k': 1}
    bad_bytes = json.dumps(bad_labels).encode('utf-8')
    bad_cfg_digest = 'sha256:' + hashlib.sha256(bad_bytes).hexdigest()
    bad_manifest = json.dumps({'schemaVersion': 2, 'config': {'digest': bad_cfg_digest}}).encode('utf-8')
    bad_manifest_digest = 'sha256:' + hashlib.sha256(bad_manifest).hexdigest()
    monkeypatch.setattr(fp.subprocess, 'check_output', lambda cmd: bad_manifest)
    monkeypatch.setattr(fp, 'fetch_registry_blob', lambda *a, **kw: bad_bytes)
    with pytest.raises(ValueError, match='Labels'):
        fp.registry_config_and_labels(f'ghcr.io/org/core@{bad_manifest_digest}')


def _http_error(url: str, code: int, reason: str, body: bytes, *, headers=None) -> urllib.error.HTTPError:
    msg = email.message.Message()
    for k, v in (headers or {}).items():
        msg[k] = v
    return urllib.error.HTTPError(url, code, reason, msg, io.BytesIO(body))


def test_fetch_registry_manifest_requires_confirmed_oci_missing_response():
    ref = 'ghcr.io/edra-unb-fga/workspace-template/core:v0.2.0-rc1'
    manifest_bytes = json.dumps({'schemaVersion': 2, 'manifests': []}).encode('utf-8')

    # Direct 200 OK.
    ok_opener = _FakeOpener(lambda req: _FakeResponse(manifest_bytes))
    assert fp.fetch_registry_manifest(ref, opener=ok_opener) == manifest_bytes

    # 401 bearer exchange -> confirmed MANIFEST_UNKNOWN 404 -> None.
    def _auth_missing(req):
        if req.full_url.startswith('https://ghcr.io/token?'):
            return _FakeResponse(json.dumps({'token': 'tok-1'}).encode('utf-8'))
        if req.get_header('Authorization') == 'Bearer tok-1':
            raise _http_error(
                req.full_url,
                404,
                'Not Found',
                json.dumps({'errors': [{'code': 'MANIFEST_UNKNOWN', 'message': 'manifest unknown'}]}).encode('utf-8'),
            )
        raise _http_401(
            req.full_url,
            'Bearer realm="https://ghcr.io/token",service="ghcr.io",scope="repository:edra-unb-fga/workspace-template/core:pull"',
        )

    assert fp.fetch_registry_manifest(ref, username='bot', password='pw', opener=_FakeOpener(_auth_missing)) is None

    # NAME_UNKNOWN 404 also counts as confirmed absence.
    name_unknown = _FakeOpener(
        lambda req: (_ for _ in ()).throw(
            _http_error(
                req.full_url,
                404,
                'Not Found',
                json.dumps({'errors': [{'code': 'NAME_UNKNOWN', 'message': 'repository name not known'}]}).encode(
                    'utf-8'
                ),
            )
        )
    )
    assert fp.fetch_registry_manifest(ref, opener=name_unknown) is None

    # Token-endpoint 404 MUST abort (never authorize tag creation).
    def _token_404(req):
        if req.full_url.startswith('https://ghcr.io/token?'):
            raise _http_error(
                req.full_url,
                404,
                'Not Found',
                json.dumps({'errors': [{'code': 'MANIFEST_UNKNOWN'}]}).encode('utf-8'),
            )
        raise _http_401(
            req.full_url,
            'Bearer realm="https://ghcr.io/token",service="ghcr.io",scope="repository:edra-unb-fga/workspace-template/core:pull"',
        )

    with pytest.raises(RuntimeError, match='bearer token'):
        fp.fetch_registry_manifest(ref, opener=_FakeOpener(_token_404))

    # Same-origin redirect to a non-manifest path returning OCI 404 NAME_UNKNOWN MUST abort.
    redirected_404 = _FakeOpener(
        lambda req: (_ for _ in ()).throw(
            _http_error(
                'https://ghcr.io/token',
                404,
                'Not Found',
                json.dumps({'errors': [{'code': 'NAME_UNKNOWN', 'message': 'not found'}]}).encode('utf-8'),
            )
        )
    )
    with pytest.raises(RuntimeError, match='HTTP 404'):
        fp.fetch_registry_manifest(ref, opener=redirected_404)

    # Non-OCI 404 HTML/JSON MUST abort.
    generic_404 = _FakeOpener(
        lambda req: (_ for _ in ()).throw(_http_error(req.full_url, 404, 'Not Found', b'<html>404</html>'))
    )
    with pytest.raises(RuntimeError, match='HTTP 404'):
        fp.fetch_registry_manifest(ref, opener=generic_404)

    # 503 mentioning tag v404 MUST abort.
    v404_503 = _FakeOpener(
        lambda req: (_ for _ in ()).throw(
            _http_error(req.full_url, 503, 'Service Unavailable', b'upstream error for tag v404')
        )
    )
    with pytest.raises(RuntimeError, match='HTTP 503'):
        fp.fetch_registry_manifest('ghcr.io/edra-unb-fga/workspace-template/core:v404', opener=v404_503)


def test_parse_index_platforms_rejects_duplicates_and_unexpected_descriptors():
    valid = json.dumps(
        {
            'schemaVersion': 2,
            'manifests': [
                {'digest': LAYER_A, 'platform': {'os': 'linux', 'architecture': 'amd64'}},
                {'digest': LAYER_B, 'platform': {'os': 'linux', 'architecture': 'arm64'}},
            ],
        }
    ).encode('utf-8')
    assert fp.parse_index_platforms(valid, context='core:v1') == {
        ('linux', 'amd64'): LAYER_A,
        ('linux', 'arm64'): LAYER_B,
    }

    # Duplicate amd64 with expected digest appearing last must fail.
    dup = json.dumps(
        {
            'schemaVersion': 2,
            'manifests': [
                {'digest': LAYER_C, 'platform': {'os': 'linux', 'architecture': 'amd64'}},
                {'digest': LAYER_A, 'platform': {'os': 'linux', 'architecture': 'amd64'}},
                {'digest': LAYER_B, 'platform': {'os': 'linux', 'architecture': 'arm64'}},
            ],
        }
    ).encode('utf-8')
    with pytest.raises(ValueError, match='Duplicate descriptor'):
        fp.parse_index_platforms(dup, context='core:v1')

    # Missing platform metadata or unknown platform must fail.
    no_plat = json.dumps({'schemaVersion': 2, 'manifests': [{'digest': LAYER_A}]}).encode('utf-8')
    with pytest.raises(ValueError, match='missing platform'):
        fp.parse_index_platforms(no_plat, context='core:v1')

    unknown_plat = json.dumps(
        {
            'schemaVersion': 2,
            'manifests': [{'digest': LAYER_A, 'platform': {'os': 'unknown', 'architecture': 'unknown'}}],
        }
    ).encode('utf-8')
    with pytest.raises(ValueError, match='invalid platform'):
        fp.parse_index_platforms(unknown_plat, context='core:v1')

    # Digest with trailing newline must fail closed.
    assert not fp.SHA256_RE.fullmatch(LAYER_A + '\n')
    trailing_nl = json.dumps(
        {
            'schemaVersion': 2,
            'manifests': [{'digest': LAYER_A + '\n', 'platform': {'os': 'linux', 'architecture': 'amd64'}}],
        }
    ).encode('utf-8')
    with pytest.raises(ValueError, match='invalid digest'):
        fp.parse_index_platforms(trailing_nl, context='core:v1')
