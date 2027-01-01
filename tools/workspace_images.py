"""Extra system packages for a workspace using a published platform, as its package.xml files name them."""

import hashlib
import os
import re
import subprocess
import sys
from pathlib import Path

import packages

LABEL = 'org.edra.workspace.recipe'


def read_packages(images, services):
    """Return the apt packages each service needs on top of its image. rosdep in that image decides, offline."""
    found = packages.discover('.') if Path('src').exists() else []
    extras = {}
    for service in services:
        chosen = [package for package in found if package.service == service]
        if chosen and (names := _rosdep(images, service, chosen, [package.name for package in found])):
            extras[service] = names
    return extras


def pull_again(images):
    return 'get the images again with: ' + ' && '.join(f'docker pull {image["ref"]}' for image in images.values())


def _rosdep(images, service, chosen, own):
    base = images[service]['ref']
    # The container gets the package.xml files and nothing else of the workspace.
    files = [f'{Path.cwd() / package.path}/package.xml:/deps/{package.name}/package.xml:ro' for package in chosen]
    mounts = [argument for file in files for argument in ('-v', file)]
    # inside.sh sources the platform, so rosdep passes over its packages, those built from source included.
    command = ['docker', 'run', '--rm', '--network', 'none', '--pull', 'never', *mounts, '--entrypoint', 'bash', base]
    command += ['/opt/reference/tools/inside.sh', 'rosdep', 'install', '--simulate', '-y', '--from-paths', '/deps']
    command += ['--ignore-src', '--skip-keys', ' '.join(own)]
    result = subprocess.run(command, capture_output=True, text=True, check=False)
    if result.returncode:
        if 'No such image' in result.stderr:
            raise ValueError(f'The {service} image of this platform is not here; {pull_again(images)}')
        unknown = re.findall(r'^(\S+): Cannot locate rosdep definition for \[(.*)\]', result.stderr, re.MULTILINE)
        reasons = [f'package {package}: rosdep does not know {name!r}' for package, name in unknown]
        raise ValueError('; '.join(reasons) + '. Fix package.xml.' if reasons else f'rosdep failed: {result.stderr}')
    names = set()
    for line in re.findall(r'^  (.*)', result.stdout, re.MULTILINE):  # rosdep indents each command it would run.
        match = re.fullmatch(r'apt-get install -y ([a-z0-9][a-z0-9+.-]+)', line)
        if not match:
            raise ValueError(f'Only apt packages are supported. rosdep asks for: {line}')
        names.add(match[1])
    return sorted(names)


# What the platform was tested with. Not every package: a new -dev package often needs an update of its own library.
HELD = '^(ros-|gz-|libgz-|(lib)?sdformat|libogre|libopencv|python3-(gz-|sdformat|numpy|opencv))'


def derived_image(service, base, names, *, build):
    wanted = ' '.join(names)
    # Docker reads just the recipe on stdin. No workspace files are sent or mounted.
    # Without the hold, apt upgrades an installed library when a new package asks for it.
    recipe = (
        f'FROM {base}\n'
        f"RUN dpkg -l | awk '/^ii/ && $2 ~ /{HELD}/ {{print $2}}' | xargs -r apt-mark hold && "
        'apt-get update --error-on=any && '
        'DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends --no-remove --no-upgrade '
        f'{wanted} && dpkg-query -W {wanted} && rm -rf /var/lib/apt/lists/*\n'
    )
    key = hashlib.sha256(recipe.encode()).hexdigest()
    workspace = hashlib.sha256(bytes(Path.cwd())).hexdigest()[:12]
    tag = f'edra-workspace-{service}:{workspace}-{key[:16]}'
    if build:
        print(f'Installing {wanted} in {tag}', file=sys.stderr)
        # A docker-container builder would keep the image in its cache. The builder named like the Docker
        # context builds into the local images. Docker without buildx ignores this.
        context = subprocess.check_output(['docker', 'context', 'show'], text=True).strip()
        result = subprocess.run(
            ['docker', 'build', '--label', f'{LABEL}={key}', '-t', tag, '-'],
            env=os.environ | {'BUILDX_BUILDER': context},
            input=recipe,
            text=True,
            stdout=sys.stderr,
            check=False,
        )
        if result.returncode:
            raise ValueError(f'{service}: could not install {wanted}. Check the apt output above.')
    return tag, key
