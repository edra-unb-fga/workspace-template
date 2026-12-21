"""Install the same verified Linux release binaries in CI and the tools image."""

import argparse
import hashlib
import io
import json
import platform
import tarfile
from pathlib import Path
from urllib.request import urlopen

ARCHITECTURES = {'x86_64': 'amd64', 'amd64': 'amd64', 'aarch64': 'arm64', 'arm64': 'arm64'}


def copy_member(archive, name, output):
    # Never use archive paths as filesystem destinations or follow archived links.
    member = archive.getmember(name)
    if not member.isfile():
        raise ValueError(f'Expected a regular file: {name}')
    with archive.extractfile(member) as source:
        output.write_bytes(source.read())


def install(name, pin, arch, dest, licenses_dir):
    release = pin['archives'][arch]
    tag = f'v{pin["version"]}'
    url = f'{pin["repository"]}/releases/download/{tag}/{release["filename"]}'
    with urlopen(url, timeout=60) as response:
        data = response.read()
    if hashlib.sha256(data).hexdigest() != release['sha256']:
        raise ValueError(f'SHA-256 mismatch for {url}')

    prefix = f'shellcheck-{tag}/' if name == 'shellcheck' else ''
    with tarfile.open(fileobj=io.BytesIO(data)) as archive:
        copy_member(archive, prefix + name, dest / name)
        (dest / name).chmod(0o755)
        if licenses_dir:
            license_name = 'LICENSE.txt' if name == 'shellcheck' else 'actionlint-LICENSE.txt'
            copy_member(archive, prefix + 'LICENSE.txt', licenses_dir / license_name)
            if name == 'shellcheck':
                (licenses_dir / 'NOTICE.txt').write_text(
                    f'ShellCheck {tag} (GPL-3.0), unmodified upstream binary. See LICENSE.txt.\n'
                    f'Corresponding source: {pin["repository"]}/tree/{tag}\n'
                    f'Release archive: {url}\n',
                    encoding='utf-8',
                )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--manifest', type=Path, default=Path('docker/tools/binaries.json'))
    parser.add_argument('--dest', type=Path, required=True)
    parser.add_argument('--licenses-dir', type=Path)
    args = parser.parse_args()
    arch = ARCHITECTURES.get(platform.machine())
    if not arch:
        parser.error(f'Unsupported architecture: {platform.machine()}')
    args.dest.mkdir(parents=True, exist_ok=True)
    if args.licenses_dir:
        args.licenses_dir.mkdir(parents=True, exist_ok=True)
    pins = json.loads(args.manifest.read_text(encoding='utf-8'))
    for name in ('actionlint', 'shellcheck'):
        install(name, pins[name], arch, args.dest, args.licenses_dir)


if __name__ == '__main__':
    main()
