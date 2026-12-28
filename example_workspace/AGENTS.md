# Visit a landing pad in simulation

This copy is the team's ROS 2 workspace. Edit it here. Read this workspace's
README for the mission. With published images the platform is in `../platform/`:
keep it and the version pin in `.edra-platform` intact, and read its `README.md`
for setup, system packages and upgrades. A copy made from a source checkout has
no `../platform/`: define `pad_demo` as this workspace's README says. Either
platform's `docs/` has the guides on missions, vehicles, cameras and the flight
control boundary.

Start with `scenarios/pad_visit.yaml` and `vehicles/x500_survey.yaml`.
In `src/`, `pad_flight` owns the mission tree and conditions, `pad_watch`
checks the front camera and `pad_sim` supplies the Gazebo model.

## Build, test and fly without windows

From this directory in Bash, define the function again in each terminal.
Run one command at a time. Stop on failure and clean up.

```bash
pad_demo() { ../platform/launcher/edra "$@"; }  # source checkout: see README.md
pad_demo dev-build
pad_demo test
pad_demo up pad_visit --check --software
pad_demo up pad_visit --software --shadows off
pad_demo camera
pad_demo mission
pad_demo down
```

The first up only checks the setup. The second starts the simulator.
Require two camera reports with `errors=[]`, one for `camera_optical_frame`
and one for `front_optical_frame`. Require mission `status=4` and
`landed and disarmed confirmed`. Coming home after missing the pad is a
failed visit, even if the drone lands safely.

If the mission hangs or the flight is unsafe, run `pad_demo land` in a
second terminal. Wait for landing and disarming before teardown.
Always run `pad_demo down` after a session, including on failure, and
before rebuilding. Never leave containers running.

Never import `px4_msgs`, publish to `/fmu/in/*`, use evaluation ground truth
in flight code, or block callbacks or tree ticks with sleeps or spins.
Use platform actions and camera topic helpers. Never edit generated
`.runtime/` files or run the launcher with sudo.
