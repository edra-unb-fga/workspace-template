"""Give the four verified registry manifests their version tags, platform last."""

import hashlib
import os
import subprocess
import tempfile
from pathlib import Path

import image_fingerprint as fp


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
        if tag_digest(tag) != destinations[tag]:
            raise SystemExit(f'Published {tag} does not match {image}')
    anonymous_pulls(destinations)


if __name__ == '__main__':
    refs = dict(line.split('=', 1) for line in Path('artifacts/image-digests.txt').read_text().splitlines())
    promote(
        os.environ['GITHUB_REF_NAME'], [refs[k] for k in ('core_index', 'sim_amd64', 'tools_index', 'platform_ref')]
    )
