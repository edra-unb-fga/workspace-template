# Fly the example with published images

Use Linux x86-64, Docker Engine 28 or newer with the Compose plugin, Bash, `flock` (part of util-linux, on nearly every Linux) and Python 3.11+.
Windows and macOS are not supported. AMD and NVIDIA graphics are experimental: see [which computers work](https://github.com/edra-unb-fga/workspace-template/blob/main/docs/graphics.md#which-computers-work).
You need no Git checkout, ROS installation or registry login. Start in an empty directory.
Use the tag of a successful release in place of the example version below.

## Get the platform once

Run each block in the same Bash shell. Stop if any command fails. The platform is a
file bundle. Create a stopped container to copy it out, using the digest Docker reports.
The block stops when `platform` exists already, so that two versions never mix.

```bash
version=v0.2.0-rc1
(
set -eo pipefail
if [ -e platform ]; then echo 'The folder platform exists already. See "Upgrade" in the guide.' >&2; exit 1; fi
repo=ghcr.io/edra-unb-fga/workspace-template
docker compose version
docker pull "$repo/platform:$version" | tee pull.log
ref="$repo/platform@$(awk '/^Digest:/ {print $2}' pull.log)"
cid=$(docker create "$ref" unused)
trap 'docker rm "$cid"' EXIT
docker cp "$cid:/platform" ./platform
printf '%s\n' "$ref" > platform/.image-ref
python3 -c 'import json, subprocess
for image in json.load(open("platform/platform.json"))["images"].values():
    subprocess.run(["docker", "pull", image["ref"]], check=True)'
)
```

This pulls core, sim and tools at the exact digests in the bundle. Keep the extracted
directory intact. If the block stops halfway, remove the new `platform` folder and run it again.

Copy the example and pin that copy to the same platform. Do this only once: the copy is
your workspace.

```bash
if [ -e pad-workspace ]; then
  echo 'pad-workspace exists already. It is your workspace: keep it.' >&2
  false
else
  cp -R platform/example_workspace pad-workspace &&
    cp platform/.image-ref pad-workspace/.edra-platform &&
    cd pad-workspace
fi
```

## Build, test and fly

Run these commands from the copy. In a new shell, return to that directory and
define the function again. The launcher mounts your workspace automatically.

```bash
pad_demo() { ../platform/launcher/edra "$@"; }
pad_demo dev-build
pad_demo test
pad_demo up pad_visit --check --software
pad_demo up pad_visit --software --shadows off
pad_demo camera
pad_demo mission
pad_demo down
```

The first `up` checks the mission, scenario and simulator assets without starting a flight.
Run `pad_demo check` to check the files in your workspace with the platform's tools.
It works offline. Use `pad_demo check --fix` to apply automatic Python and C/C++
fixes and review the edits. The checks skip the platform's detector pattern
(EDRA003), documentation map (EDRA014) and Git blame history. See
`docs/linting.md` in the platform for the rules. Put your tests in `tests/`.
Unmarked tests run in core. A project with only core tests can show “no tests ran”
in the simulator after the core results. Use `pad_demo test -m core` to run only core.

Look for two camera results with `errors=[]` and a mission result of `status=4`
with landing and disarming confirmed. In another shell use `pad_demo land` to land now.
Always run `pad_demo down` after the flight, including after errors, and before rebuilding.
The README in the copy explains the pad visit and how to edit it.

Keep `.edra-platform` with your project. A different platform digest stops startup.

## Add a package that needs a system library

For example, add a Python package that reads a serial port. The test uses a loopback
port in memory, so you need no hardware. Start in your copy with `pad_demo` defined
as above. Use new names if you already have these files.

```bash
pad_demo down
mkdir -p src/radio/radio src/radio/resource tests
touch src/radio/radio/__init__.py src/radio/resource/radio
cat > src/radio/package.xml <<'XML'
<package format="3">
  <name>radio</name>
  <version>0.1.0</version>
  <description>Read a radio over a serial port</description>
  <maintainer email="team@example.org">Team</maintainer>
  <license>Apache-2.0</license>
  <buildtool_depend>ament_python</buildtool_depend>
  <exec_depend>python3-serial</exec_depend>
  <export>
    <build_type>ament_python</build_type>
    <edra_service>core</edra_service>
  </export>
</package>
XML
cat > src/radio/setup.py <<'PY'
from setuptools import setup

setup(
    name='radio',
    version='0.1.0',
    packages=['radio'],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/radio']),
        ('share/radio', ['package.xml']),
    ],
)
PY
cat > src/radio/radio/receiver.py <<'PY'
import serial


def open_port(url):
    return serial.serial_for_url(url, timeout=1)
PY
cat > tests/test_radio.py <<'PY'
from radio.receiver import open_port


def test_loopback():
    with open_port('loop://') as port:
        port.write(b'hello')
        assert port.read(5) == b'hello'
PY
```

The service in `package.xml` tells the launcher where to build your code.
List the **apt names** you need there in `edra-apt.toml` at the workspace root.
Use `core` for flight programs and `sim` for simulator packages. For ROS use the
full name, for example `ros-lyrical-demo-nodes-cpp`. Omit any service you do not
need. This example also installs the JSON reader `jq` in the simulator.

```bash
cat > edra-apt.toml <<'TOML'
core = ["python3-serial"]
sim = ["jq"]
TOML
pad_demo deps
pad_demo dev-build --clean
pad_demo test -m core
```

Expect the loopback test to pass. Then fly as above. Keep the declaration with
your code. On each computer, run `deps` after copying the project, changing the
list or upgrading the platform. It needs internet access and builds a local image
for each listed service from the exact base digest in the platform. Docker gets
only the install instructions. Apt versions can change as repositories update.
If apt cannot find a package, check its spelling and availability for Ubuntu
Resolute and ROS Lyrical, then rerun `deps`. Stop on any error.

The normal `dev-build` stays offline. After changing images, use `dev-build --clean`
to discard code built with the previous libraries. Removing the declaration
returns both services to the published images. Run `down` before making changes.

## Upgrade to a new version

Finish the flight first. In your workspace, with `pad_demo` defined as above:

```bash
pad_demo down && cd .. && rm -rf platform
```

The folder is removed only if `down` succeeded. `platform` holds only files from the image. Your work is in `pad-workspace`, which stays.
Now run the first block under "Get the platform once" again, with the new tag in its
`version=` line. Do not copy the example again. Then pin your workspace to the new
platform and rebuild:

```bash
cp platform/.image-ref pad-workspace/.edra-platform &&
  cd pad-workspace &&
  pad_demo deps &&
  pad_demo dev-build --clean
```

`pad_demo` works as before, because the new launcher is in the same place.
