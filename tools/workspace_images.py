"""Optional system packages for a workspace using a published platform."""

import hashlib
import re
import subprocess
import sys
import tomllib
from pathlib import Path

DECLARATION = Path('edra-apt.toml')
LABEL = 'org.edra.workspace.recipe'


def read_packages():
    if not DECLARATION.exists():
        return {}
    try:
        packages = tomllib.loads(DECLARATION.read_text(encoding='utf-8'))
    except ValueError as exc:
        raise ValueError(f'{DECLARATION}: {exc}') from exc
    for service, names in packages.items():
        if service not in ('core', 'sim') or not isinstance(names, list):
            raise ValueError(f'{DECLARATION}: use core or sim with a list of apt package names')
        for name in names:
            if not isinstance(name, str) or not re.fullmatch(r'[a-z0-9][a-z0-9+.-]+', name) or name.endswith('-'):
                raise ValueError(f'{DECLARATION}: invalid apt package name for {service}: {name!r}')
    return {service: sorted(set(names)) for service, names in packages.items() if names}


def derived_image(service, base, names, *, build):
    packages = ' '.join(names)
    # Docker reads just the recipe on stdin. No workspace files are sent or mounted.
    recipe = (
        f'FROM {base}\n'
        'RUN apt-get update --error-on=any && '
        'DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends --no-remove --no-upgrade '
        f'{packages} && dpkg-query -W {packages} && rm -rf /var/lib/apt/lists/*\n'
    )
    key = hashlib.sha256(recipe.encode()).hexdigest()
    workspace = hashlib.sha256(bytes(Path.cwd())).hexdigest()[:12]
    tag = f'edra-workspace-{service}:{workspace}-{key[:16]}'
    if build:
        print(f'Installing {packages} in {tag}', file=sys.stderr)
        result = subprocess.run(
            ['docker', 'build', '--label', f'{LABEL}={key}', '-t', tag, '-'],
            input=recipe,
            text=True,
            stdout=sys.stderr,
            check=False,
        )
        if result.returncode:
            raise ValueError(f'{service}: could not install {packages}. Check apt output and names in {DECLARATION}.')
    return tag, key
