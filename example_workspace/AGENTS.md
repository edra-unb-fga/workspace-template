# Working in this workspace

Read `README.md` here first. The platform's guides are in `../platform/docs/`: `mission-framework.md` for
tree nodes, `target-map.md`, `camera.md`, `detections.md` and `flight-behaviour.md`.

- Edit files in the workspace only. Leave `../platform` as it is and keep `.edra-platform` with the project.
- In each new Bash shell: `pad_demo() { ../platform/launcher/edra "$@"; }`
- After changing packages or C++: `pad_demo down`, then `pad_demo dev-build`.
- After adding a system dependency: `pad_demo down && pad_demo deps && pad_demo dev-build --clean`.
- Before a flight: `pad_demo check`, `pad_demo test`, `pad_demo up <scenario> --check --software`.
  Trust the exit code and the last line of `check`. `--check` does not apply the flight node's limits.
- `pad_demo test` runs `tests/` only, not the packages' own tests.
- Fly: `pad_demo up <scenario> --software --shadows off`, `pad_demo camera`, `pad_demo mission`.
  Success is two camera lines with `errors=[]`, then `status=4` with landing and disarming confirmed.
- Read `pad_demo logs --no-follow core` before `down`. `pad_demo land` in a second shell lands now.
- Always end with `pad_demo down`, also after a failure and before another scenario.
- A marker is named in `detections[].results[].hypothesis.class_id`, such as `DICT_4X4_50:7`,
  not in `detections[].id`. Counted images are not confirmed targets: ask the target map.
