"""Give the four verified registry manifests their version tags, platform last."""

import hashlib
import os
import re
import subprocess
import tempfile
import time

import image_fingerprint as fp

# The publish job's references, in the order they get their tags: platform last.
REFERENCES = {'CORE_INDEX': 'core', 'SIM_AMD64': 'sim', 'TOOLS_INDEX': 'tools', 'PLATFORM_REF': 'platform'}


def references():
    refs = []
    for variable, service in REFERENCES.items():
        ref = os.environ.get(variable, '')
        if not re.fullmatch(rf'ghcr\.io/[^\s@:]+/{service}@sha256:[0-9a-f]{{64}}', ref):
            raise SystemExit(f'::error::{variable} must be ghcr.io/<repository>/{service}@sha256:<digest>, got {ref!r}')
        refs.append(ref)
    return refs


def anonymous_pulls(refs):
    failed = []
    with tempfile.TemporaryDirectory() as config:
        for ref in refs:
            result = subprocess.run(['docker', '--config', config, 'pull', ref], check=False)
            if result.returncode:
                failed.append(ref)
    if failed:
        raise SystemExit(
            '::error::Anonymous pull failed for ' + ', '.join(failed) + '. Check the registry error above. '
            'For private packages, an administrator must open GitHub organization → Packages → each package → '
            'Package settings → Danger Zone → Change visibility → Public and confirm. '
            'Then choose Actions → this run → Re-run failed jobs.'
        )


def tag_digest(ref):
    manifest = fp.fetch_registry_manifest(ref)
    if manifest is None:
        return None
    return 'sha256:' + hashlib.sha256(manifest).hexdigest()


def promote(version, images):
    anonymous_pulls(images)
    # Check every destination before creating even the first missing tag.
    destinations = {}
    pending = {}
    for image in images:
        name, digest = image.split('@')
        tag = f'{name}:{version}'
        destinations[tag] = digest
        existing = tag_digest(tag)
        if existing is None:
            pending[tag] = image
        elif existing != digest:
            raise SystemExit(f'Refusing to overwrite {tag} at {existing} with {digest}')
    for tag, image in pending.items():
        subprocess.run(
            ['docker', 'buildx', 'imagetools', 'create', '--prefer-index=false', '-t', tag, image], check=True
        )
        for wait in (0, 2, 5, 10):  # GitHub's registry may need a moment until it shows a new tag.
            time.sleep(wait)
            published = tag_digest(tag)
            if published is not None:
                break
        if published != destinations[tag]:
            raise SystemExit(f'Published {tag} does not match {image}')
    anonymous_pulls(destinations)


if __name__ == '__main__':
    promote(os.environ['GITHUB_REF_NAME'], references())
