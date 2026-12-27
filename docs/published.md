# Fly the example with published images

Use Linux x86-64, Docker Engine 28 or newer with the Compose plugin, Bash and Python 3.11+.
You need no Git checkout, ROS installation or registry login. Start in an empty directory.
Use the tag of a successful release in place of the example version below.

## Get the platform once

Run each block in the same Bash shell. Stop if any command fails. The platform is a
file bundle. Create a stopped container to copy it out, using the digest Docker reports.

```bash
repo=ghcr.io/edra-unb-fga/workspace-template
version=v0.2.0-rc1
docker compose version
docker pull "$repo/platform:$version" | tee pull.log
ref="$repo/platform@$(awk '/^Digest:/ {print $2}' pull.log)"
cid=$(docker create "$ref" unused)
docker cp "$cid:/platform" ./platform
docker rm "$cid"
printf '%s\n' "$ref" > platform/.image-ref
python3 -c 'import json, subprocess
for image in json.load(open("platform/platform.json"))["images"].values():
    subprocess.run(["docker", "pull", image["ref"]], check=True)'
```

This pulls core, sim and tools at the exact digests in the bundle. Keep the extracted
directory intact. Copy the example and pin that copy to the same platform.

```bash
cp -R platform/example_workspace pad-workspace
cp platform/.image-ref pad-workspace/.edra-platform
cd pad-workspace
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
To upgrade, finish the flight, run `down`, extract the new version in a fresh directory,
copy its `.image-ref` over the project lock and run the new launcher's `dev-build --clean`.
