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
The separate `check` command is for platform contributors. Put your tests in `tests/`.
Unmarked tests run in core. A project with only core tests can show “no tests ran”
in the simulator after the core results. Use `pad_demo test -m core` to run only core.

Look for two camera results with `errors=[]` and a mission result of `status=4`
with landing and disarming confirmed. In another shell use `pad_demo land` to land now.
Always run `pad_demo down` after the flight, including after errors, and before rebuilding.
The README in the copy explains the pad visit and how to edit it.

Keep `.edra-platform` with your project. A different platform digest stops startup.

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
  pad_demo dev-build --clean
```

`pad_demo` works as before, because the new launcher is in the same place.
