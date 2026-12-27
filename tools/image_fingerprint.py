#!/usr/bin/env python3
"""Compute and verify timestamp-free canonical container image fingerprints.

BuildKit stamps wall-clock creation timestamps into OCI image config JSON on
each export, so ``docker image inspect --format '{{.Id}}'`` and the OCI config
blob digest differ across identical rebuilds or GHA cache reloads. This helper
hashes only execution-relevant fields (architecture, OS, ordered RootFS layer
diff IDs, Env, Entrypoint, Cmd, WorkingDir, and User), ignoring creation
timestamps, history, labels, and other volatile metadata.

It also compares source files with what a local image or development build was
made from, so that ``tools/demo`` never reports a result for older code unannounced.
"""

from __future__ import annotations

import base64
import hashlib
import json
import os
import re
import subprocess
import sys
import urllib.error
import urllib.parse
import urllib.request
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Any

SHA256_RE = re.compile(r'\Asha256:[0-9a-f]{64}\Z')
BEARER_PARAM_RE = re.compile(r'([a-zA-Z0-9_-]+)=(?:"([^"]*)"|([^,\s]+))')
ACCEPT_CONFIG_HEADER = (
    'application/vnd.oci.image.config.v1+json, application/vnd.docker.container.image.v1+json, application/octet-stream'
)
ACCEPT_MANIFEST_HEADER = ', '.join(
    (
        'application/vnd.oci.image.index.v1+json',
        'application/vnd.docker.distribution.manifest.list.v2+json',
        'application/vnd.oci.image.manifest.v1+json',
        'application/vnd.docker.distribution.manifest.v2+json',
    )
)
_CONFIRMED_MISSING_CODES = frozenset({'MANIFEST_UNKNOWN', 'NAME_UNKNOWN'})

SOURCES_FILENAME = '.edra-sources'
# What the development overlay takes from the checkout instead of the image.
_OVERLAID_PATHS = (
    'docker/entrypoint-core.sh',
    'docker/entrypoint-sim.sh',
    'docker/env.sh',
    'docs',
    'profiles',
    'pytest.ini',
    'scenarios',
    'tests',
    'tools',
    'vehicles',
)
# --symlink-install links these, so an edit applies when the process restarts.
_LINKED_SUFFIXES = ('.md', '.py', '.xml', '.yaml', '.yml')
_BUILD_DESCRIPTIONS = frozenset({'package.xml', 'setup.py'})
# Editing one of these in a dependency means its dependents have to be rebuilt as well.
_INTERFACE_SUFFIXES = ('.action', '.h', '.hpp', '.idl', '.msg', '.srv')


def _require_non_empty_str(value: Any, field: str) -> str:
    if not isinstance(value, str) or not value:
        raise ValueError(f'{field} must be a non-empty string, got {value!r}')
    return value


def _normalize_str_list(value: Any, field: str, *, empty_as_none: bool) -> list[str] | None:
    if value is None:
        return None if empty_as_none else []
    if not isinstance(value, list) or not all(isinstance(item, str) for item in value):
        raise ValueError(f'{field} must be a list of strings, got {value!r}')
    if empty_as_none and not value:
        return None
    return list(value)


def _canonical_hash(
    *,
    architecture: Any,
    os_name: Any,
    diff_ids: Any,
    env: Any,
    entrypoint: Any,
    cmd: Any,
    working_dir: Any,
    user: Any,
) -> str:
    arch = _require_non_empty_str(architecture, 'architecture')
    os_val = _require_non_empty_str(os_name, 'os')
    if not isinstance(diff_ids, list) or not diff_ids:
        raise ValueError(f'rootfs diff_ids must be a non-empty list, got {diff_ids!r}')
    for idx, layer_id in enumerate(diff_ids):
        if not isinstance(layer_id, str) or not SHA256_RE.fullmatch(layer_id):
            raise ValueError(f'rootfs diff_ids[{idx}] is not a valid sha256 digest: {layer_id!r}')
    norm_env = _normalize_str_list(env, 'Env', empty_as_none=False)
    norm_entrypoint = _normalize_str_list(entrypoint, 'Entrypoint', empty_as_none=True)
    norm_cmd = _normalize_str_list(cmd, 'Cmd', empty_as_none=True)
    if working_dir is None:
        norm_working_dir = ''
    elif isinstance(working_dir, str):
        norm_working_dir = working_dir
    else:
        raise ValueError(f'WorkingDir must be a string, got {working_dir!r}')
    if user is None:
        norm_user = ''
    elif isinstance(user, str):
        norm_user = user
    else:
        raise ValueError(f'User must be a string, got {user!r}')

    payload = {
        'architecture': arch,
        'os': os_val,
        'diff_ids': list(diff_ids),
        'env': norm_env,
        'entrypoint': norm_entrypoint,
        'cmd': norm_cmd,
        'working_dir': norm_working_dir,
        'user': norm_user,
    }
    encoded = json.dumps(payload, sort_keys=True, separators=(',', ':')).encode('utf-8')
    return 'sha256:' + hashlib.sha256(encoded).hexdigest()


def fingerprint_from_docker_inspect(doc: dict[str, Any]) -> str:
    if not isinstance(doc, dict):
        raise ValueError('docker inspect entry must be a JSON object')
    rootfs = doc.get('RootFS') or {}
    if not isinstance(rootfs, dict) or rootfs.get('Type') != 'layers':
        raise ValueError(f"Expected RootFS.Type == 'layers', got {rootfs!r}")
    cfg = doc.get('Config') or {}
    if not isinstance(cfg, dict):
        raise ValueError(f'Expected Config to be an object, got {cfg!r}')
    return _canonical_hash(
        architecture=doc.get('Architecture'),
        os_name=doc.get('Os'),
        diff_ids=rootfs.get('Layers'),
        env=cfg.get('Env'),
        entrypoint=cfg.get('Entrypoint'),
        cmd=cfg.get('Cmd'),
        working_dir=cfg.get('WorkingDir'),
        user=cfg.get('User'),
    )


def fingerprint_from_oci_config(doc: dict[str, Any]) -> str:
    if not isinstance(doc, dict):
        raise ValueError('OCI image config must be a JSON object')
    rootfs = doc.get('rootfs') or {}
    if not isinstance(rootfs, dict) or rootfs.get('type') != 'layers':
        raise ValueError(f"Expected rootfs.type == 'layers', got {rootfs!r}")
    cfg = doc.get('config') or {}
    if not isinstance(cfg, dict):
        raise ValueError(f'Expected config to be an object, got {cfg!r}')
    return _canonical_hash(
        architecture=doc.get('architecture'),
        os_name=doc.get('os'),
        diff_ids=rootfs.get('diff_ids'),
        env=cfg.get('Env'),
        entrypoint=cfg.get('Entrypoint'),
        cmd=cfg.get('Cmd'),
        working_dir=cfg.get('WorkingDir'),
        user=cfg.get('User'),
    )


def local_fingerprint(image_ref: str) -> str:
    raw = subprocess.check_output(['docker', 'image', 'inspect', image_ref], text=True)
    docs = json.loads(raw)
    if not isinstance(docs, list) or len(docs) != 1:
        raise ValueError(
            f'Expected exactly one docker inspect entry for {image_ref}, got {len(docs) if isinstance(docs, list) else type(docs).__name__}'
        )
    return fingerprint_from_docker_inspect(docs[0])


class _StripAuthOnCrossOriginRedirect(urllib.request.HTTPRedirectHandler):
    def redirect_request(self, req, fp, code, msg, headers, newurl):
        resolved = urllib.parse.urljoin(req.full_url, newurl)
        old = urllib.parse.urlsplit(req.full_url)
        new = urllib.parse.urlsplit(resolved)
        if old.scheme.lower() == 'https' and new.scheme.lower() != 'https':
            raise RuntimeError(f'Refusing insecure redirect to {resolved}')
        new_req = super().redirect_request(req, fp, code, msg, headers, newurl)
        if new_req is not None and (old.scheme.lower(), old.netloc.lower()) != (new.scheme.lower(), new.netloc.lower()):
            for hdr_dict in (new_req.headers, new_req.unredirected_hdrs):
                for key in list(hdr_dict.keys()):
                    if key.lower() == 'authorization':
                        del hdr_dict[key]
        return new_req


def parse_bearer_challenge(header: str, *, registry: str) -> dict[str, str]:
    stripped = (header or '').strip()
    if len(stripped) < 7 or stripped[:7].lower() != 'bearer ':
        raise RuntimeError(f'Unsupported WWW-Authenticate challenge: {header!r}')
    params: dict[str, str] = {}
    for match in BEARER_PARAM_RE.finditer(stripped[7:]):
        key = match.group(1).lower()
        value = match.group(2) if match.group(2) is not None else match.group(3)
        params[key] = value
    realm = params.get('realm', '')
    parsed = urllib.parse.urlsplit(realm)
    if (
        parsed.scheme.lower() != 'https'
        or not parsed.netloc
        or parsed.username is not None
        or parsed.password is not None
    ):
        raise RuntimeError(f'Bearer challenge realm must be an HTTPS URL without userinfo, got {realm!r}')
    reg_host = registry.lower()
    if reg_host == 'ghcr.io':
        if parsed.netloc.lower() != 'ghcr.io' or parsed.path != '/token':
            raise RuntimeError(f'Untrusted GHCR bearer challenge realm: {realm!r}')
    elif parsed.netloc.lower() != reg_host:
        raise RuntimeError(f'Untrusted bearer challenge realm {realm!r} for registry {registry!r}')
    return params


def _build_token_url(params: dict[str, str]) -> str:
    parsed = urllib.parse.urlsplit(params['realm'])
    query_items = dict(urllib.parse.parse_qsl(parsed.query, keep_blank_values=True))
    for key in ('service', 'scope'):
        if key in params:
            query_items[key] = params[key]
    return urllib.parse.urlunsplit(
        (parsed.scheme, parsed.netloc, parsed.path, urllib.parse.urlencode(query_items), parsed.fragment)
    )


def fetch_registry_blob(
    registry: str,
    repository: str,
    digest: str,
    *,
    username: str | None = None,
    password: str | None = None,
    opener=None,
    timeout: float = 30.0,
) -> bytes:
    if not SHA256_RE.fullmatch(digest):
        raise ValueError(f'Invalid blob digest: {digest!r}')
    blob_url = f'https://{registry}/v2/{repository}/blobs/{digest}'
    active_opener = opener if opener is not None else urllib.request.build_opener(_StripAuthOnCrossOriginRedirect())

    req = urllib.request.Request(blob_url, headers={'Accept': ACCEPT_CONFIG_HEADER})
    try:
        with active_opener.open(req, timeout=timeout) as resp:
            blob_bytes = resp.read()
    except urllib.error.HTTPError as exc:
        if exc.code != 401:
            raise
        challenge_url = exc.geturl() or ''
        challenge_header = exc.headers.get('WWW-Authenticate', '') if exc.headers is not None else ''
        exc.close()
        challenge_origin = urllib.parse.urlsplit(challenge_url)
        if (challenge_origin.scheme.lower(), challenge_origin.netloc.lower()) != ('https', registry.lower()):
            raise RuntimeError(f'Refusing 401 authentication challenge from untrusted origin: {challenge_url}') from exc
        params = parse_bearer_challenge(challenge_header, registry=registry)
        token_url = _build_token_url(params)
        token_headers: dict[str, str] = {}
        if username and password:
            creds = base64.b64encode(f'{username}:{password}'.encode()).decode('ascii')
            token_headers['Authorization'] = f'Basic {creds}'
        token_req = urllib.request.Request(token_url, headers=token_headers)
        with active_opener.open(token_req, timeout=timeout) as token_resp:
            token_doc = json.loads(token_resp.read().decode('utf-8'))
        token = token_doc.get('token') or token_doc.get('access_token')
        if not isinstance(token, str) or not token:
            raise RuntimeError(f'Registry token response from {token_url} did not contain a token') from None
        auth_req = urllib.request.Request(
            blob_url,
            headers={'Accept': ACCEPT_CONFIG_HEADER, 'Authorization': f'Bearer {token}'},
        )
        with active_opener.open(auth_req, timeout=timeout) as resp:
            blob_bytes = resp.read()

    actual_digest = 'sha256:' + hashlib.sha256(blob_bytes).hexdigest()
    if actual_digest != digest:
        raise RuntimeError(f'Blob digest mismatch for {blob_url}: got {actual_digest}, expected {digest}')
    return blob_bytes


def parse_label_requirement(raw: str) -> tuple[str, str]:
    """Parse a KEY=VALUE label assertion."""
    if '=' not in raw:
        raise ValueError(f'Label requirement must be KEY=VALUE, got {raw!r}')
    key, value = raw.split('=', 1)
    if not key.strip():
        raise ValueError(f'Label requirement key must be non-empty, got {raw!r}')
    return key, value


def _parse_registry_ref(ref: str) -> tuple[str, str, str, str | None]:
    if not isinstance(ref, str) or not ref or any(c.isspace() for c in ref):
        raise ValueError(f'Invalid registry reference: {ref!r}')
    if '@' in ref:
        repo_part, manifest_ref = ref.split('@', 1)
        if not SHA256_RE.fullmatch(manifest_ref):
            raise ValueError(f'Invalid manifest digest in {ref!r}')
        expected_digest: str | None = manifest_ref
    else:
        slash = ref.rfind('/')
        colon = ref.rfind(':')
        if colon <= slash:
            raise ValueError(f'Registry reference must include a tag or @sha256 digest: {ref!r}')
        repo_part, manifest_ref = ref[:colon], ref[colon + 1 :]
        if not manifest_ref:
            raise ValueError(f'Empty tag in registry reference: {ref!r}')
        expected_digest = None
    if '/' not in repo_part:
        raise ValueError(f'Registry reference missing repository path: {ref!r}')
    registry, repository = repo_part.split('/', 1)
    if not registry or not repository or ('.' not in registry and ':' not in registry):
        raise ValueError(f'Registry reference missing valid registry host: {ref!r}')
    return registry, repository, manifest_ref, expected_digest


def _is_confirmed_missing_manifest(exc: urllib.error.HTTPError, registry: str, expected_path: str) -> bool:
    if exc.code != 404:
        return False
    origin = urllib.parse.urlsplit(exc.geturl() or '')
    if (origin.scheme.lower(), origin.netloc.lower(), origin.path) != ('https', registry.lower(), expected_path):
        return False
    try:
        body = json.loads(exc.read().decode('utf-8'))
    except (OSError, UnicodeDecodeError, json.JSONDecodeError):
        return False
    errors = body.get('errors') if isinstance(body, dict) else None
    if not isinstance(errors, list):
        return False
    return any(isinstance(entry, dict) and entry.get('code') in _CONFIRMED_MISSING_CODES for entry in errors)


def _fetch_bearer_token(
    active_opener,
    registry: str,
    challenge_url: str,
    challenge_header: str,
    *,
    username: str | None,
    password: str | None,
    timeout: float,
) -> str:
    challenge_origin = urllib.parse.urlsplit(challenge_url)
    if (challenge_origin.scheme.lower(), challenge_origin.netloc.lower()) != ('https', registry.lower()):
        raise RuntimeError(f'Refusing 401 authentication challenge from untrusted origin: {challenge_url}')
    params = parse_bearer_challenge(challenge_header, registry=registry)
    token_url = _build_token_url(params)
    token_headers: dict[str, str] = {}
    if username and password:
        creds = base64.b64encode(f'{username}:{password}'.encode()).decode('ascii')
        token_headers['Authorization'] = f'Basic {creds}'
    token_req = urllib.request.Request(token_url, headers=token_headers)
    try:
        with active_opener.open(token_req, timeout=timeout) as token_resp:
            token_doc = json.loads(token_resp.read().decode('utf-8'))
    except (urllib.error.URLError, OSError, json.JSONDecodeError) as exc:
        raise RuntimeError(f'Failed to obtain registry bearer token from {token_url}: {exc}') from exc
    token = token_doc.get('token') or token_doc.get('access_token') if isinstance(token_doc, dict) else None
    if not isinstance(token, str) or not token:
        raise RuntimeError(f'Registry token response from {token_url} did not contain a token') from None
    return token


def fetch_registry_manifest(
    ref: str,
    *,
    username: str | None = None,
    password: str | None = None,
    opener=None,
    timeout: float = 30.0,
) -> bytes | None:
    """Fetch a raw registry manifest, returning None only on confirmed OCI 404 absence."""
    registry, repository, manifest_ref, expected_digest = _parse_registry_ref(ref)
    expected_path = f'/v2/{repository}/manifests/{manifest_ref}'
    manifest_url = f'https://{registry}{expected_path}'
    active_opener = opener if opener is not None else urllib.request.build_opener(_StripAuthOnCrossOriginRedirect())
    req = urllib.request.Request(manifest_url, headers={'Accept': ACCEPT_MANIFEST_HEADER})
    try:
        with active_opener.open(req, timeout=timeout) as resp:
            raw = resp.read()
    except urllib.error.HTTPError as exc:
        if exc.code == 401:
            challenge_url = exc.geturl() or ''
            challenge_header = exc.headers.get('WWW-Authenticate', '') if exc.headers is not None else ''
            exc.close()
            token = _fetch_bearer_token(
                active_opener,
                registry,
                challenge_url,
                challenge_header,
                username=username,
                password=password,
                timeout=timeout,
            )
            auth_req = urllib.request.Request(
                manifest_url,
                headers={'Accept': ACCEPT_MANIFEST_HEADER, 'Authorization': f'Bearer {token}'},
            )
            try:
                with active_opener.open(auth_req, timeout=timeout) as resp:
                    raw = resp.read()
            except urllib.error.HTTPError as auth_exc:
                try:
                    if _is_confirmed_missing_manifest(auth_exc, registry, expected_path):
                        return None
                    raise RuntimeError(
                        f'Registry manifest request failed for {ref}: HTTP {auth_exc.code} {auth_exc.reason}'
                    ) from auth_exc
                finally:
                    auth_exc.close()
            except (urllib.error.URLError, OSError) as auth_exc:
                raise RuntimeError(f'Registry manifest request failed for {ref}: {auth_exc}') from auth_exc
        else:
            try:
                if _is_confirmed_missing_manifest(exc, registry, expected_path):
                    return None
                raise RuntimeError(f'Registry manifest request failed for {ref}: HTTP {exc.code} {exc.reason}') from exc
            finally:
                exc.close()
    except (urllib.error.URLError, OSError) as exc:
        raise RuntimeError(f'Registry manifest request failed for {ref}: {exc}') from exc

    if expected_digest is not None:
        actual_digest = 'sha256:' + hashlib.sha256(raw).hexdigest()
        if actual_digest != expected_digest:
            raise RuntimeError(f'Manifest digest mismatch for {ref}: got {actual_digest}, expected {expected_digest}')
    return raw


def parse_index_platforms(raw: bytes, *, context: str = 'index') -> dict[tuple[str, str], str]:
    """Parse an OCI/Docker manifest list rejecting duplicate or platformless descriptors."""
    doc = json.loads(raw.decode('utf-8'))
    if not isinstance(doc, dict):
        raise ValueError(f'Expected JSON object manifest list for {context}')
    descriptors = doc.get('manifests')
    if not isinstance(descriptors, list) or not descriptors:
        raise ValueError(f'Expected non-empty manifests list for {context}')
    platforms: dict[tuple[str, str], str] = {}
    for idx, entry in enumerate(descriptors):
        if not isinstance(entry, dict):
            raise ValueError(f'Manifest descriptor [{idx}] in {context} must be an object')
        platform = entry.get('platform')
        if not isinstance(platform, dict):
            raise ValueError(f'Manifest descriptor [{idx}] in {context} is missing platform metadata')
        os_name = platform.get('os')
        arch = platform.get('architecture')
        if (
            not isinstance(os_name, str)
            or not os_name.strip()
            or os_name == 'unknown'
            or not isinstance(arch, str)
            or not arch.strip()
            or arch == 'unknown'
        ):
            raise ValueError(f'Manifest descriptor [{idx}] in {context} has invalid platform {platform!r}')
        digest = entry.get('digest')
        if not isinstance(digest, str) or not SHA256_RE.fullmatch(digest):
            raise ValueError(f'Manifest descriptor [{idx}] in {context} has invalid digest {digest!r}')
        key = (os_name, arch)
        if key in platforms:
            raise ValueError(f'Duplicate descriptor for {os_name}/{arch} in {context}')
        platforms[key] = digest
    return platforms


def verify_oci_labels(labels: dict[str, str], required: dict[str, str]) -> None:
    """Assert that every required OCI label matches exactly."""
    errors: list[str] = []
    for key, expected in sorted(required.items()):
        if key not in labels:
            errors.append(f'missing label {key!r} (expected {expected!r})')
        elif labels[key] != expected:
            errors.append(f'label {key!r} mismatch: actual {labels[key]!r} != expected {expected!r}')
    if errors:
        raise ValueError('; '.join(errors))


def registry_config_and_labels(
    ref: str,
    *,
    username: str | None = None,
    password: str | None = None,
    opener=None,
) -> tuple[dict[str, Any], dict[str, str]]:
    if '@' not in ref:
        raise ValueError(f'Registry reference must be pinned by digest (<registry>/<repo>@sha256:...): {ref!r}')
    repo_part, manifest_digest = ref.split('@', 1)
    if not SHA256_RE.fullmatch(manifest_digest):
        raise ValueError(f'Invalid manifest digest in {ref!r}')
    if '/' not in repo_part:
        raise ValueError(f'Registry reference missing repository path: {ref!r}')
    registry, repository = repo_part.split('/', 1)
    if not registry or not repository or ('.' not in registry and ':' not in registry):
        raise ValueError(f'Registry reference missing valid registry host: {ref!r}')

    raw_manifest = subprocess.check_output(['docker', 'buildx', 'imagetools', 'inspect', '--raw', ref])
    actual_manifest_digest = 'sha256:' + hashlib.sha256(raw_manifest).hexdigest()
    if actual_manifest_digest != manifest_digest:
        raise RuntimeError(
            f'Manifest digest mismatch for {ref}: got {actual_manifest_digest}, expected {manifest_digest}'
        )
    manifest = json.loads(raw_manifest.decode('utf-8'))
    if not isinstance(manifest, dict):
        raise ValueError(f'Expected JSON object manifest for {ref}')
    if 'manifests' in manifest:
        raise ValueError(f'Expected single-platform image manifest for {ref}, got manifest list/index')
    cfg_digest = (manifest.get('config') or {}).get('digest')
    if not isinstance(cfg_digest, str) or not SHA256_RE.fullmatch(cfg_digest):
        raise ValueError(f'Invalid or missing config.digest in manifest for {ref}: {cfg_digest!r}')

    blob = fetch_registry_blob(
        registry,
        repository,
        cfg_digest,
        username=username,
        password=password,
        opener=opener,
    )
    oci_doc = json.loads(blob.decode('utf-8'))
    if not isinstance(oci_doc, dict):
        raise ValueError('OCI image config must be a JSON object')
    cfg = oci_doc.get('config') or {}
    if not isinstance(cfg, dict):
        raise ValueError(f'Expected config to be an object, got {cfg!r}')
    raw_labels = cfg.get('Labels')
    if raw_labels is None:
        labels: dict[str, str] = {}
    elif isinstance(raw_labels, dict) and all(isinstance(k, str) and isinstance(v, str) for k, v in raw_labels.items()):
        labels = dict(raw_labels)
    else:
        raise ValueError(f'Expected config.Labels to be a mapping of strings, got {raw_labels!r}')
    return oci_doc, labels


def registry_fingerprint(
    ref: str,
    *,
    username: str | None = None,
    password: str | None = None,
    opener=None,
) -> str:
    oci_doc, _ = registry_config_and_labels(ref, username=username, password=password, opener=opener)
    return fingerprint_from_oci_config(oci_doc)


def _require_expected_fingerprint(expected: str) -> str:
    if not SHA256_RE.fullmatch(expected):
        raise ValueError(f'Expected fingerprint must be a sha256 digest, got {expected!r}')
    return expected


def _parse_verify_registry_args(rest: list[str]) -> tuple[str, str | None, dict[str, str]] | None:
    positionals: list[str] = []
    required_labels: dict[str, str] = {}
    idx = 0
    while idx < len(rest):
        tok = rest[idx]
        if tok == '--require-label':
            if idx + 1 >= len(rest):
                return None
            key, value = parse_label_requirement(rest[idx + 1])
            if key in required_labels and required_labels[key] != value:
                raise ValueError(f'Conflicting --require-label values for {key!r}')
            required_labels[key] = value
            idx += 2
            continue
        if tok.startswith('--require-label='):
            key, value = parse_label_requirement(tok.split('=', 1)[1])
            if key in required_labels and required_labels[key] != value:
                raise ValueError(f'Conflicting --require-label values for {key!r}')
            required_labels[key] = value
            idx += 1
            continue
        if tok.startswith('-'):
            return None
        positionals.append(tok)
        idx += 1
    if len(positionals) == 1 and required_labels:
        return positionals[0], None, required_labels
    if len(positionals) == 2:
        return positionals[0], _require_expected_fingerprint(positionals[1]), required_labels
    return None


def _is_source(name: str) -> bool:
    """Skip interpreter caches and editor files, which are not edits to the code."""
    return not (name.startswith('.') or name.endswith(('~', '.pyc')) or name == '__pycache__')


def source_digests(paths: list[str]) -> dict[str, str]:
    """Hash every source file at or below the paths. A path that does not exist contributes nothing."""
    files: list[str] = []
    for top in paths:
        if os.path.isdir(top) and not os.path.islink(top):
            for directory, names, entries in os.walk(top):
                links = [name for name in names if os.path.islink(os.path.join(directory, name))]
                names[:] = [name for name in names if _is_source(name)]
                files.extend(os.path.join(directory, name) for name in (*entries, *links) if _is_source(name))
        elif os.path.lexists(top):
            files.append(top)
    digests = {}
    for path in files:
        data = os.fsencode(os.readlink(path)) if os.path.islink(path) else Path(path).read_bytes()
        digests[path] = hashlib.sha256(data).hexdigest()
    return digests


def image_sources(root: Path, service: str) -> list[tuple[str, str]]:
    """List (checkout path, image path) for everything the Dockerfile copies into a service image."""
    stages: dict[str, tuple[str, list[list[str]]]] = {}
    copies: list[list[str]] = []
    for line in (root / 'docker/Dockerfile').read_text(encoding='utf-8').replace('\\\n', ' ').splitlines():
        words = line.split()
        instruction = words[0].upper() if words else ''
        if instruction == 'FROM':
            copies = []
            stages[words[-1]] = (words[-3], copies)
        elif instruction == 'COPY' and not any(word.startswith('--from=') for word in words):
            copies.append([word for word in words[1:] if not word.startswith('--')])
    pairs = []
    stage = service
    while stage in stages:
        stage, instructions = stages[stage]
        for *sources, target in instructions:
            for source in sources:
                if (root / source).is_dir():
                    pairs.append((source, target.rstrip('/')))
                elif target.endswith('/') or len(sources) > 1:
                    pairs.append((source, f'{target.rstrip("/")}/{Path(source).name}'))
                else:
                    pairs.append((source, target))
    if not pairs:
        raise SystemExit(
            f'docker/Dockerfile copies nothing into the {service} image, so it cannot be compared with this checkout.'
        )
    return pairs


def _within(path: str, parents: tuple[str, ...]) -> bool:
    return any(path == parent or path.startswith(parent + '/') for parent in parents)


def _differences(built: dict[str, str], current: dict[str, str]) -> list[tuple[str, str]]:
    changes = []
    for name in sorted(set(built) | set(current)):
        if built.get(name) != current.get(name):
            kind = 'added' if name not in built else 'deleted' if name not in current else 'changed'
            changes.append((kind, name))
    return changes


def _report(title: str, changes: list[tuple[str, str]], fix: str, limit: int = 10) -> None:
    lines = [title, *(f'  {kind:8} {name}' for kind, name in changes[:limit])]
    if len(changes) > limit:
        lines.append(f'  ... and {len(changes) - limit} more')
    print('\n'.join([*lines, fix]), file=sys.stderr)


def _local_packages(root: Path):
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    import packages

    return packages.discover(root)


def check_image(root: Path, ref: str, service: str, *, overlay: bool = False) -> bool:
    """Compare the files an image holds with the checkout. ``overlay`` skips what development mode replaces.

    An image that cannot be read ends the process: that is not the same answer as one that differs.
    """
    pairs = image_sources(root, service)
    if overlay:
        replaced = _OVERLAID_PATHS + tuple(pkg.path for pkg in _local_packages(root) if pkg.service != 'core-vision')
        pairs = [(source, target) for source, target in pairs if not _within(source, replaced)]
    # This same file runs in the image, so both sides hash in exactly one way.
    command = ['docker', 'run', '--rm', '-i', '--pull', 'never', '--network', 'none', '--entrypoint', 'python3']
    command += [ref, '-I', '-', 'digests', *(target for _, target in pairs)]
    unreadable = f'Cannot read {ref}. If it does not exist yet, run tools/demo build --{service}.'
    try:
        result = subprocess.run(command, input=Path(__file__).read_bytes(), capture_output=True, check=False)
        image = None if result.returncode else json.loads(result.stdout)
    except (OSError, ValueError) as exc:
        raise SystemExit(f'{unreadable} ({exc})') from None
    if not isinstance(image, dict):
        if result.returncode:
            sys.stderr.write(result.stderr.decode(errors='replace'))
        raise SystemExit(unreadable)
    built, current = {}, {}
    for source, target in pairs:
        for path, digest in image.items():
            if _within(path, (target,)):
                built[source + path[len(target) :]] = digest
        for path, digest in source_digests([str(root / source)]).items():
            current[source + path[len(str(root / source)) :]] = digest
    changes = _differences(built, current)
    if changes:
        fix = f'Run tools/demo build --{service}'
        if not overlay:
            fix += ', or run the source overlay: tools/demo dev-build, then add --dev'
        _report(f'{ref} is out of date with this checkout:', changes, fix + '.')
    return not changes


def build_inputs(root: Path, service: str) -> dict[str, dict[str, str]]:
    """Describe what each package of a service is built from. Linked files count by name only."""
    local = {pkg.name: pkg for pkg in _local_packages(root)}
    files = {
        name: {
            Path(path).relative_to(root).as_posix(): digest
            for path, digest in source_digests([str(root / pkg.path)]).items()
        }
        for name, pkg in local.items()
    }
    depends = {
        name: {
            (element.text or '').strip()
            for element in ET.parse(root / pkg.path / 'package.xml').getroot()
            if element.tag in ('depend', 'build_depend', 'build_export_depend')
        }
        & set(local)
        for name, pkg in local.items()
    }
    inputs = {}
    for name, pkg in local.items():
        if pkg.service != service:
            continue
        inputs[name] = {
            path: '' if path.endswith(_LINKED_SUFFIXES) and Path(path).name not in _BUILD_DESCRIPTIONS else digest
            for path, digest in files[name].items()
        }
        pending, seen = list(depends[name]), {name}
        while pending:
            dependency = pending.pop()
            if dependency in seen:
                continue
            seen.add(dependency)
            pending.extend(depends[dependency])
            inputs[name].update(
                (path, digest) for path, digest in files[dependency].items() if path.endswith(_INTERFACE_SUFFIXES)
            )
    # Project packages can include generated messages and headers from any platform package.
    platform = os.environ.get('EDRA_LOCAL_PLATFORM')
    if inputs and platform and root != Path(platform):
        record = Path(platform) / f'install-{service}' / SOURCES_FILENAME
        if not record.is_file():
            raise SystemExit(f'Missing {record}. Run tools/demo dev-build --{service} in the platform checkout.')
        digest = hashlib.sha256(record.read_bytes()).hexdigest()
        for paths in inputs.values():
            paths[f'platform/install-{service}/{SOURCES_FILENAME}'] = digest
    return inputs


def begin_build(root: Path, service: str) -> None:
    """Drop the record before building, so only a completed full build leaves one."""
    install = root / f'install-{service}'
    (install / SOURCES_FILENAME).unlink(missing_ok=True)
    # Read the sources before and after: an edit made while colcon runs must not count as built.
    (install / f'{SOURCES_FILENAME}.pending').write_text(json.dumps(build_inputs(root, service)))


def record_build(root: Path, service: str) -> None:
    """Keep what begin_build() read. Only for a build of every package of the service without colcon options."""
    install = root / f'install-{service}'
    pending = install / f'{SOURCES_FILENAME}.pending'
    if json.loads(pending.read_text()) != build_inputs(root, service):
        print(f'Sources changed during the build. Run tools/demo dev-build --{service} again.', file=sys.stderr)
        return
    pending.replace(install / SOURCES_FILENAME)


def check_build(root: Path, service: str) -> bool:
    """Report development packages whose sources changed since tools/demo dev-build built them."""
    record = root / f'install-{service}' / SOURCES_FILENAME
    clean = ' --clean' if (root / f'install-{service}/.edra-options').exists() else ''
    fix = f'Run tools/demo dev-build --{service}{clean}.'
    platform = os.environ.get('EDRA_LOCAL_PLATFORM')
    if platform and root != Path(platform):
        fix = f'Run dev-build --{service}{clean} in the project.'
    inputs_by_package = build_inputs(root, service)
    if not inputs_by_package:
        return True
    if not record.is_file():
        print(f'install-{service} has no record of a completed full development build.\n{fix}', file=sys.stderr)
        return False
    built = json.loads(record.read_text())
    changes: list[tuple[str, str]] = []
    stale = []
    for name, inputs in inputs_by_package.items():
        differences = _differences(built.get(name, {}), inputs)
        if differences:
            stale.append(name)
            changes.extend(change for change in differences if change not in changes)
    if stale:
        _report(f'install-{service} is out of date for {", ".join(stale)}:', changes, fix)
    return not stale


def _source_command(command: str, args: list[str]) -> int:
    if command == 'digests':
        try:
            print(json.dumps(source_digests(args)))
        except OSError as exc:
            raise SystemExit(str(exc)) from None
        return 0
    root = Path(args[0]).resolve()
    if command == 'check-image':
        overlay = args[3:] == ['--overlay']
        return 0 if check_image(root, args[1], args[2], overlay=overlay) else 3
    if command == 'check-build':
        return 0 if check_build(root, args[1]) else 2
    {'begin-build': begin_build, 'record-build': record_build}[command](root, args[1])
    return 0


def main(argv: list[str] | None = None) -> int:
    args = sys.argv[1:] if argv is None else argv
    if args and args[0] in ('digests', 'check-image', 'check-build', 'begin-build', 'record-build'):
        return _source_command(args[0], args[1:])
    if len(args) == 2 and args[0] == 'local':
        print(local_fingerprint(args[1]))
        return 0
    if len(args) == 3 and args[0] == 'verify-local':
        expected = _require_expected_fingerprint(args[2])
        actual = local_fingerprint(args[1])
        if actual != expected:
            raise SystemExit(f'Image fingerprint mismatch for {args[1]}: actual {actual} != expected {expected}')
        return 0
    if args and args[0] == 'verify-registry':
        parsed = _parse_verify_registry_args(args[1:])
        if parsed is not None:
            ref, expected, required_labels = parsed
            oci_doc, labels = registry_config_and_labels(
                ref,
                username=os.environ.get('REGISTRY_USERNAME') or None,
                password=os.environ.get('REGISTRY_PASSWORD') or None,
            )
            if expected is not None:
                actual = fingerprint_from_oci_config(oci_doc)
                if actual != expected:
                    raise SystemExit(
                        f'Registry image fingerprint mismatch for {ref}: actual {actual} != expected {expected}'
                    )
            if required_labels:
                try:
                    verify_oci_labels(labels, required_labels)
                except ValueError as exc:
                    raise SystemExit(f'Registry image label mismatch for {ref}: {exc}') from None
            return 0
    print(
        'Usage:\n'
        '  image_fingerprint.py local <image-ref>\n'
        '  image_fingerprint.py verify-local <image-ref> <expected-sha256>\n'
        '  image_fingerprint.py verify-registry <registry/repo@sha256:...> [<expected-sha256>] [--require-label KEY=VALUE ...]\n'
        '  image_fingerprint.py check-image <checkout> <image-ref> <core|sim> [--overlay]\n'
        '  image_fingerprint.py check-build|begin-build|record-build <checkout> <core|sim>\n'
        '  image_fingerprint.py digests <path>...',
        file=sys.stderr,
    )
    return 2


if __name__ == '__main__':
    raise SystemExit(main())
