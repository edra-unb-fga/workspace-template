# Verification and evidence

PX4 writes its own ULog files (`*.ulg`) under `artifacts/px4-logs-*/` while flying.
Each simulator start reserves a fresh directory and keeps the previous nine runs.
PX4 begins a new file at every takeoff. It deletes the earlier files of the same run only
when less than 1 GiB of the disk is free.
If the mount is unwritable, PX4 uses temporary storage and the logs disappear on shutdown.

## Flight behaviour report

Use a fresh, isolated simulator for each trial. The `flight_report`
scenario supplies the x500 ground-truth pose bridge. The probe flies its own
actions, so do not run a mission alongside it.

```bash
tools/demo up flight_report --software
tools/demo flight-report leg  # or cancel, climb, descend
tools/demo down
python3 tools/flight_report.py artifacts/flight-leg.json
```

Add `--max-rtf 0.5` to `up` to repeat at half speed. Each trial overwrites
its own JSON file. Replay needs only Python. A failed check, missing stream,
interrupted recording or incomplete flight returns nonzero.

On `flight_report`, `tools/demo verify` flies three trials one after another in place of
a mission, and fails with the first one that fails. CI does that too. Ctrl-C stops the
trials and asks for a landing, but does not wait for it.

| Trial | What it shows |
| --- | --- |
| `tour` | The 12 m leg with the heading kept, a turn by 90° on the spot, a hold, a cancel at 3 m/s on the way back, and the next goal after it. The drone keeps the new heading |
| `leg` | The 12 m leg with the heading set, against all limits of the report |
| `cancel` | A cancel at 3 m/s that stops and holds for the rest of 10 s, against all limits of the report |

The recorder waits for a nonzero simulation clock and advancing pose, PX4
local position, status, land detection and a drone that can be prepared. Only the
clock watchdog uses wall time. The recording contains ENU positions, xyzw
attitudes, velocities, estimates, goals, control state, and command source
and receipt times. The recorder rotates the vehicle's `shape.body_height_m` before
differencing positions so tilt alone adds no speed.

Either `GotoSetpoint` or `TrajectorySetpoint` provides movement evidence.
Every trial requires control through the trial's Land action. An earlier
loss of control fails even if the adapter stays silent. After an observed
takeover, either a later command stamp or a later receipt counts against
silence. Older recordings have only source stamps. The first PX4 Land command
after takeoff must be the final output. ROS can deliver different topics in
either order on the same clock tick, so a heartbeat or a goal may still be
seen up to 0.05 s after Land. Commands share one topic with Land, so no
command at all may follow it. The observer cannot know when the adapter processed
a status or detect every DDS loss.

Flight behaviour §§3, 4 and 7 supply the contract limits. The leg goes 12 m
east at the default 2 m/s, and the trial asks for heading east. Heading error uses PX4's estimate relative
to east during the final settle second. The distance to the target counts for
that whole second, and so does PX4's estimate of the speed, sideways and
vertical together. The true speed counts at the moment of arrival. Cancellation triggers at 3 m/s
horizontal speed. The report says whether the drone flew at steady speed then
or was still speeding up. It believes the second only if the speed grew by more
than 0.3 m/s² over the last 0.4 s, by the medians of the two halves: one odd or
missing sample proves nothing. The speed at the cancel is the median of the last
five samples. The speed may then rise by 0.6 m/s after the
cancel, otherwise by 0.2 m/s. The 5 m to stop count always. Its time is the later of the simulation clock and the
triggering sample's stamp. Landing status uses the later of its source and
receipt times. The climb and descent change height by 5 m over 12 m,
requiring 1.25 m/s vertically on the line. The vertical speed may be a fifth
above the one that the trial asks for: 1.4 m/s when it is cancelled, otherwise
1 m/s. Height and target must be the ones of the trial. A leg that will be
cancelled is twice as long with the same slope, so that the speed can become steady. The report checks the direction
at cancel in those two cases.
Landing in response to cancellation fails.

### PX4's estimate against the truth

This report and both checks of a [pad landing](#pad-landing-and-return-home) compare what PX4
believed in flight with the simulator's position. They use the times when PX4 reports that
it is off the ground.

| Printed name | What it is | Fails |
| --- | --- | --- |
| `vertical_speed_wrong_s` | The longest time that PX4's vertical speed was wrong by more than 0.4 m/s | above 5 s |
| `heading_wrong_deg` | The largest error of PX4's heading | above 10° |
| `height_wrong_m` | The largest error of PX4's height since the start. Older recordings do not have it | never |

A drone whose vertical speed is wrong for long sinks or climbs without noticing. In more than
300 recordings the time was at most 1.1 s, except in one flight that sank onto a pad (11.5 s) and
when the simulator had only three or four processors (up to 3.8 s). There PX4 misses samples of
its sensors, so repeat such a flight on a faster computer before you look for a fault. The
heading was wrong by up to 7.3°.

### Proposed report tolerances pending approval

These checks supplement the contract. They are grouped in `tools/flight_report.py`.

- At takeoff allow 0.4 m of sideways drift. A height error over 1 m at
  handoff flags a gross error. Measure the distance from the line, 0.4 m for a
  level leg and 0.5 m for a sloped one, from the actual position at GoTo to
  the requested target.
- During braking allow 6° from the heading estimate at cancel. This is
  independent of the contract's 6° tolerance for a requested heading.
- From the first speed below 0.3 m/s until the trial requests Land, stay
  within 0.4 m of that first slow position. For level cancellation also
  keep height within 0.4 m of the height at cancel during braking. For climb
  and descent the sideways tolerance still applies, and height may range
  between the cancel and first slow heights with 0.4 m beyond either end.
  While braking from a climb or descent, height may change by 1.5 m. This
  is loose, because it has not been measured: it catches a drone that goes
  on to its old target.
- Use the position at the earlier of the Land goal and PX4 Land command.
  Stay within 0.4 m in 3D until the command. From touchdown to the end stay
  within 0.4 m horizontally of the same position. On flat ground the first
  descent to within 5 cm of the initial height approximates contact. The
  body up axis must point upward at the end.
- Count any output received more than 0.5 s after receipt of Land, even
  with an old source stamp. This requires a recording with receipt times.
- Allow at most 0.1 s between truth samples during the flight and 1 s between
  heartbeats from the earlier of the first heartbeat and arming through Land or takeover. Gaps before
  takeoff do not count.

### Results, 2026-12-24

All four trials passed, each in a fresh simulator at full speed with software rendering and without wind.

| Trial | Highest speed (m/s) | Largest tilt | Off the line (m) | Distance to stop (m) | Speed gained after the cancel (m/s) | Touchdown down / sideways (m/s) |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Leg | 2.17 | 8.7° | 0.15 | – | – | 0.70 / 0.02 |
| Cancel, level | 3.39 | 13.2° | 0.25 | 3.40 | 0 | 0.71 / 0.03 |
| Cancel, climbing | 3.40 | 12.9° | 0.40 | 3.65 | 0 | 0.69 / 0.01 |
| Cancel, descending | 3.41 | 14.3° | 0.22 | 3.39 | 0 | 0.70 / 0.04 |

The leg ended 0.07 m from its target with a heading error of 0.3°. No output followed Land.

## Pad landing and return home

`round_trip` runs the existing `MultiFlight` tree on the x500 with the downward camera.
It flies a fixed waypoint to test the judge. It does no search or visual guidance.

```bash
tools/demo up round_trip --software
tools/demo record-round-trip
# Wait for Ready. In another terminal run tools/demo verify (or tools/demo mission).
# After it finishes, press Enter in the recorder terminal.
tools/demo down
python3 tools/round_trip.py artifacts/flight-round-trip.json
```

The recorder starts no mission and sends no commands. It waits for advancing streams
and a landed, disarmed drone. It records until Enter, including the quiet time between
flights. Allow up to 600 simulated seconds. Copy the JSON before the next recording.
Replay needs Python and PyYAML, without ROS or a running simulator.

The report uses simulator time, the Gazebo body position and attitude, direct PX4
telemetry and observed commands. It ignores the target map, mission results and flight
node reports. The [arena](scenarios.md#true-positions) supplies the marked pad and
its geometry separately from the waypoint. The usual application launch receives
neither the answer nor a remap to a truth topic. As elsewhere, this protects against
accidental inputs. It does not sandbox code in the shared container or ROS domain.

- **0** means both flights passed. **1** means a failed check or missing evidence.
  Missing stages stop the report. **2** means one flight came home safely without a
  pad landing, for example after a refused approach. The recording cannot say why.
  A cancellation near home can produce the same physical result as a planned
  landing. Check the mission result separately to tell them apart.
- **Takeoff** requires arming and a true rise of at least 0.5 m. Home is where the
  drone stood at the first arm. Its resting body height relative to the arena takeoff
  surface sets the height reference.
- **Touchdown** uses the start of the first continuous 0.2 s within 5 mm of resting
  height on the ground or a nearby pad. A later hop cannot replace that contact.
  This is a pose-based approximation. A 5 cm band would include the ground under a
  2 cm pad. The flight report still measures impact speed on approach at 5 cm.
  At any other height, for example on the edge of a pad or on a box, a rest counts
  as contact when the body moves at most 0.3 mm and tilts at most 0.03° for 1.5 s.
- **Pad** requires at most 0.3 m horizontal error from the marker centre, the right
  object name, and the whole foot radius inside the rotated square on its top.
  PX4 must report landed and then disarmed during the contact, before another arm
  and departure. **Home** requires touchdown within 0.5 m, at the height of the start, and
  staying landed and disarmed. If home is itself a pad, coming back to it is no pad landing.
- **Each flight** reuses the flight report's stream, control, movement, landing and
  localization checks. The first disarm separates command windows. For `MultiFlight`
  the recorder also saves the configured route, independently of the arena. Horizontal
  speed reaching 0.3 m/s marks the start of travel. The judge checks the straight line
  and vertical speed until the PX4 Land command. It checks arrival, settling and
  heading in the final second before that command. For other trees there is no assumed straight route or cancellation trial.

The contact band, duration, rise and home radius are proposed simulation criteria.
To reproduce a miss in a source overlay, change the waypoint east from 3.0 to 3.6
in `scenarios/round_trip.yaml`, leave the arena alone, and repeat with
`tools/demo up round_trip --platform-dev --software`. Restore the waypoint afterwards.
The mission can finish successfully while the first touchdown fails.

### Check any number of landings

Use the same recorder. From a source checkout run

```bash
python3 tools/round_trip.py artifacts/flight-round-trip.json --many
```

Press Enter before 600 seconds of simulator time have elapsed since the recorder
announced readiness. On timeout the recording lacks `end`, so the judge rejects it.
The first sustained contact counts even if the drone bounces. Ground jitter or a
hop adds no new touchdown until a rise of at least 0.5 m from the previous contact.
Every touch until then must be as good as the first: a hop or a slide to another place fails,
even if the drone comes back.
It must end on the same pad, or within the home limit.

Each touchdown shows the time, physical pad name and centre error. A touchdown
at home or off all pads shows distance from launch. The check uses the same
contact, takeoff, pad, foot and home limits as above. Each flight must have
an arm, airborne evidence, a sustained contact, a landed report and a disarm.
A repeat, a landing beside a pad, a gap in truth or PX4 state, or failure to
stay home fails the check. A raised launch pad counts as home.
So do an impact above 1 m/s downwards or 0.3 m/s sideways (`hard-impact`), a drone on its
side or back after a landing (`tipped`), a PX4 failsafe (`failsafe`), an invalid estimate in flight
(`estimate`), and an [estimate that is far from the truth](#px4s-estimate-against-the-truth)
(`vertical-speed`, `heading`).

What the check still does not see:

- a touch of less than 0.2 s on the ground or a pad, and of less than 1.5 s on anything else
- a drone that slides, rocks or is dragged on something that is neither ground nor pad
- a collision in the air that the drone survives
- speed, tilt and the route in flight, who commanded the drone, and whether the mission told the truth
- how exactly PX4 knows its position sideways. Simulated GPS is steadier than a real one, so
  coming home by position alone is much harder outside the simulator

Use `--expect` followed by the exact sequence of pad names, excluding home,
to check for wrong or missing visits. Otherwise any distinct pads are accepted.
Exit code 0 means at least one pad and a return home, 1 means a failure, and
2 means only a return home. CI judges the pad landing of the `workspace` job this way.
The default two-flight report remains the check
for commands, motion and localization.

For analysis, `round_trip.many_landings(data, expected=None)` returns the
touchdowns and a list of failures. Each touchdown has `time`, `pad` (or
`None`), `home`, `distance_m` and `xy`. It uses no mission result or map ID.

## What a headless run verifies

Run `tools/demo up x500_down`, `tools/demo verify`, then `tools/demo down`.
Verification checks the selected world, vehicle, flight actions and camera
streams. The base `x500` must have no camera. The verifier also requires a
successful mission and, by default, evidence of flight for that execution.

1. The mission client waits for a fresh `/flight/state` of a drone that can be
   prepared, the action server and a matching idle `/mission/state` within a single
   deadline. The executor announces `ready` once after tree registration and flight
   readiness. Later runs can use the retained terminal state. Verification then
   requires an advancing flight timestamp and records the height of the landed and
   disarmed drone from `/flight/odometry` before dispatch.
2. The client checks message arrival with a monotonic clock and measures flight duration with odometry stamps. The adapter publishes at
   least 5 states a second. A gap over one wall second, a clock rewind or a change
   of mission ID fails verification. Active samples must show an armed vehicle
   that is not on the ground, that the mission flies, and that is at
   least `min(0.5 * takeoff_m, 1.0)` metres above the baseline, for one continuous
   flight second with advancing state and odometry stamps. Heights must be in `map`, within
   0.2 simulated seconds of the state and in the state's estimate epoch. When PX4 corrects its
   position in flight, the baseline moves by the same step, so a correction is not a climb.
   The last landing and a flight in
   the hands of a pilot do not count. A state that repeats a stamp neither proves
   flight nor ends it. Custom missions without `takeoff_m` use 0.5 m.
3. The mission ID in `/flight/state` must match the executor's `run-<uuid>` in the action result.
   The action goal UUID is separate. A tree that finishes on the ground between
   state publications cannot pass. Within three wall seconds after success,
   a new state with an advancing stamp must name that run in
   `last_mission_id`, with the phase idle and the drone landed and disarmed.

For an intentionally ground-only scenario, declare
`verification: {expect_flight: false, reason: "Ground-only diagnostics"}`.
Only the flight evidence check is optional. The reason must be a non-empty
string. `tools/demo mission` retains its normal action status and exit code.

When the selected vehicle sets `position: {sources: [sim_truth]}` (such as [`x500_vision`](localization.md#flying-without-gps-in-the-simulator-x500_vision)), `tools/demo verify` and every `tools/demo flight-report` case (`leg`, `cancel`, `climb`, `descend`, `up`, `down`, `flat`, `steep`, `tour`, `replace`, `takeover`, `killed`) also apply the shared check on PX4's ROS telemetry (`/fmu/out/estimator_status_flags`, `/fmu/out/vehicle_local_position`, and `/fmu/out/failsafe_flags`): from takeoff to landing, no stream may have a gap by message time, also not at the start and the end (at most 3.5 s for `estimator_status_flags`, 2.5 s for the others), and every sample must show vision fusion active with no GPS and no global position.

### Camera association on software rendering

The hosted `mission_multi_flight` failure on 2026-12-20 reported 152 images,
524 CameraInfo messages and 7.6 fps. The bridge delivers the two streams
independently over sensor-data QoS. A stock-resolution image can lag the much
smaller calibration message, and the subscriptions can discover publishers at
different times. A single image without a matching sample at either window edge
failed the whole probe. Aggregate counts alone cannot locate the missing pair.

The software-rendered CI job now requests `--camera-resolution 360p` for this
mission, as it does for ArUco. Later hosted failures (`downstream_example` at
1280×960 and `mission_multi_flight` at 640×360) each lost one interior
`CameraInfo` (132 ms and 164 ms gaps) on best-effort UDPv4, and an ArUco run with
`dropped_frames=0` matched only 165 of 278 observer frames. The cause was heavy
uncorrelated UDPv4 fragment loss under the default 208 KiB receive buffer, so
`docker/env.sh` now requests 4 MB Fast DDS sockets
(`UDPv4?sockets_size=4MB`, see [camera.md](camera.md#transport-and-qos)). The
bridge publishes `CameraInfo` as `RELIABLE`, `VOLATILE`, `KEEP_LAST(128)` and keeps
`SENSOR_DATA` for images.

The probe uses integer-nanosecond timestamps and subscribes to `CameraInfo` with a
`BEST_AVAILABLE`, volatile, depth-128 QoS profile, so it negotiates `RELIABLE` with
the bridge and `BEST_EFFORT` with a real camera. `BEST_AVAILABLE` resolves at
subscription time, so the probe subscribes only after the calibration publisher is
discovered. One five-second wall-clock deadline covers publisher discovery and the
first calibration messages. If either calibration publisher is not discovered or no
calibration arrives, the probe reports a readiness timeout without opening image
subscriptions. Otherwise, it buffers calibration for half a second before
subscribing to images and allows one second for calibration to catch up after
closing the image window. The ArUco evaluator waits up to five seconds for the
`CameraInfo` publisher before subscribing (it subscribes either way, so a missing
camera still fails through its normal report), then starts its measurement window.
It reads images with a depth-32 best-effort profile. Every
measured RGB and depth frame must still match its own calibration dimensions and
timestamp within `50_000_000` ns (inclusive); any failure emits bounded
per-stream diagnostics (`rgb_association_diag` / `depth_association_diag`). The
four-vehicle matrix retains stock resolution.

### Loss of the flight adapter

`tools/demo failsafe` pauses the adapter in flight on purpose and checks that PX4 lands the drone by itself. It prints how long PX4 took to leave Offboard, from PX4's own time stamps, and fails above 2 s. PX4 is set to wait 1 s. The test does not judge where or how hard the drone lands. Give it a fresh session, and start no mission beside it:

```bash
tools/demo up x500
tools/demo failsafe
tools/demo down
```

### Teardown and test isolation

`tools/demo down` shares the checkout lock with startup and verifies ownership.
It removes `.runtime/launch.json` only after successful teardown and a successful,
empty `docker compose ps -a -q sim core`. Failed or partial cleanup preserves the
record for retry. With no running service, plain core and sim tests use
`/opt/reference` and the local image defaults or caller-supplied image names.
`tools/demo test --dev` runs `/workspace`. Live tests retain the verified
stack's overlays and images. The repository suite always reads the checkout
through its read-only mount. Core and sim tests stop when the image or development
build they would use is older than the checkout ([which code runs](building.md#which-code-runs)).

## Selecting tests

Run `tools/demo test` for the three suites that need no flight (`-m core` in `core`, `-m sim` in `sim`, `-m repo` in `core` against the read-only checkout). Use `tools/demo test -m core` for application, ROS and checkout contract tests, `tools/demo test -m sim` for simulator assets, Gazebo environment and bridges, or `tools/demo test -m repo` for Dockerfile/Compose/CI/CLI checks. An empty suite is fine as long as another suite runs tests. If nothing matches anywhere the command returns 5. New tests default to `core`. Mark simulator tests with `pytest.mark.sim` and keep simulator-only imports and asset access inside test functions so `core` collection stays portable.

`tools/demo test -m core` runs cleanly inside `reference-core:local` without `/opt/px4`, `reference_sim`, or `reference_bringup`. The same suite runs on native ARM64 in CI, including `test_mission_executor`. Simulated flights on ARM run [after each merge](#flights-on-arm). The `sim` suite queries fixture poses in two isolated, paused Gazebo servers. The mission-node tests use stand-in servers that are missing, dead, slow or silent, so warnings about `/mock/...` servers are expected.

The core suite also sends [fixed PX4 messages](../tests/platform/flight_samples.py) on a separate ROS domain. It tests bad numbers, old stamps, clock stops and bursts of goals. The sender never reads flight commands.

### Flight programs on PX4

After building both images, run `tools/demo test --flight`. For a development build use `tools/demo test --flight --platform-dev`. Start with the checkout stopped. The command starts one headless x500 without a camera at up to three times real time, runs the `pytest.mark.flight` tests and shuts down the stack. Use `-k` to select cases. Each case starts its own programs and leaves PX4 landed and disarmed. Most starts request 0.5 s of silence. The killed-node test keeps the five-second default and checks both clocks.

[The flight client](../tests/platform/flight_sitl.py) watches PX4's own estimate, mode and land detector. It asks PX4 to switch to Hold or Land for pilot interventions. To interrupt telemetry it remaps only the topics of the node under test. A position reset shifts the estimate on the way in and shifts targets back on the way out. Route checks use the original PX4 estimate, which can itself drift.

### Trouble during a mission

[The mission runner and flight node](../tests/platform/test_mission_flight.py) run as separate processes. The tests wait for a flight phase before causing trouble.

| What happens | What must follow |
| --- | --- |
| The flight node dies during an indefinite hold | PX4 lands and disarms. The runner aborts. Without a new node to confirm the landing, it must report that it could not confirm it. |
| The runner dies during a hold, then a pilot interrupts the automatic landing | Loss of progress must trigger Land. The node must stop sending commands after handover. The final reason must be the takeover. |
| Positions stop for 0.15 s, one arrives out of order and the estimate shifts 0.7 m | The drone must slow below 0.3 m/s within 0.4 m of each point in order, then land and disarm. |

To replay these cases run `tools/demo test --flight -k 'flight_node_that_dies or pilot_takes_over_while or short_gap_in_positions'`.

### Checking the logic model

The [point mass](../tests/platform/flight_world.py) was written by hand from PX4 documentation and flight measurements. It lets the core suite try thousands of decisions without ROS. It cannot reproduce the estimator, motor dynamics, network timing or hardware. Use the [flight report](#flight-behaviour-report) for measured performance.

[Three comparison flights](../tests/platform/test_flight_model.py) climb to 3 m, travel 12 m at a requested 3 m/s, then land by request, loss of mission progress or loss of position. The model and PX4 must agree on the sequence of phases and armed modes, failsafe state, result codes and whether the node requested Land. At the end of each stage the positions must be within 0.6 m in three dimensions. The model moves faster. Elapsed times may differ by up to 4.5 s for takeoff, 4 s for the leg and 3.5 s for landing including any wait for a failsafe.

## What runs on hosted runners

Every CI run checks the repository without ROS. Ready code PRs, pushes to `main` and manual CI runs also build [the images](building.md), run the simulator tests and check the separate example workspace. Draft and docs-only PRs skip the Docker jobs. See the [CI tiers and gate](../.github/WORKFLOW.md#branching-and-ci-tiers).

Each native core image runs on two separate runners, one pytest process per group. `-m core --core-group missions` selects `test_mission_flight.py` and `test_flight_core_random.py`. `-m core --core-group other` gets everything else, including new files. Both reject missing listed files. The missions job also checks the full, unfiltered core inventory against the checkout on each architecture. Put new core tests under `tests/platform` or `tests/reference`. Only `test_collection.py` from `tests/repo` runs as part of the core and sim suites.

The amd64 desktop jobs split the flight tests between them and use the images built in that run. They fly with software rendering. They cover the default flight and camera, `mission_multi_flight`, `mission_route`, `downstream_example`, `aruco_inspection`, `aruco_absent`, `target_map`, `several_pads` with its [landings judged](#pad-landing-and-return-home), the [flight report](#flight-behaviour-report) and loss of the Offboard heartbeat. The separate four-vehicle matrix and release checks still run their own flights.
`desktop-core` also flies `first_hover` with the [start files of a drone's computer](deployment.md#the-computer-on-a-drone): the
unchanged `core` image without the simulator's clock, over a simulated serial cable. It shows nothing about real hardware.

## Flights on ARM

[ARM flight](../.github/workflows/arm-flight.yaml) builds `core` and `sim` on GitHub's ARM machine and flies `x500`, `flight_report` and the loss of the flight adapter at normal speed, because PX4 knows its height less well at 5× ([simulation speed](performance.md)). It runs after each push to `main` that is not only documentation, and by hand (**Actions → ARM flight → Run workflow**, with or without camera). A release runs it with a camera (`x500_down`) and publishes nothing if it fails. It is no check for pull requests: a failure shows as a red mark on the commit on `main`, names the failed flights on the run page, and keeps the logs as `arm-flight-logs-<attempt>`.

The camera is drawn by the processor, so the flight with it runs well below normal speed. The ARM `sim` image is never published. These flights show that the software works on ARM. They say nothing about a Raspberry Pi's speed, its camera or the wiring to a flight controller.

## Recorded results

Keep the image ID, the commit and the logs with each result. [Older results](verification-history.md) describe older code.

### CI wall time on GitHub-hosted runners (2026-12-28 UTC)

The baseline is a ready PR at `a21fd6b`. The next three runs were consecutive manual runs of the full workflow on standard public runners with warm build caches. The first two used `57c8aec` and the final one used `1d925b3`. The column labels refer to how each desktop job loads its two images. All three new runs execute the test jobs in parallel.

Each pair is **runtime / time including scheduling** in minutes and seconds. A job's scheduling wait starts at workflow creation or when its last dependency finishes. The full run compares the longest chain of job runtimes with actual elapsed time from creation to completion. Total runner time sums job durations, excluding scheduling. A dash means the work used to run inside another job.

| Job | [Before](https://github.com/edra-unb-fga/workspace-template/actions/runs/52186833983) | [Parallel 1](https://github.com/edra-unb-fga/workspace-template/actions/runs/52195193166) | [Parallel 2](https://github.com/edra-unb-fga/workspace-template/actions/runs/52197097432) | [Serial](https://github.com/edra-unb-fga/workspace-template/actions/runs/52198812844) |
| --- | ---: | ---: | ---: | ---: |
| `static-checks` | 3:26 / 3:29 | 0:15 / 0:18 | 0:15 / 0:19 | 0:12 / 0:16 |
| `host-repo` | — | 3:23 / 3:26 | 3:16 / 3:20 | 3:05 / 3:09 |
| `build-core` | 29:27 / 29:30 | 2:41 / 2:44 | 2:25 / 2:27 | 2:33 / 2:36 |
| `arm64` | 23:54 / 23:59 | 2:48 / 2:53 | 1:53 / 1:57 | 2:14 / 2:19 |
| `build-sim` | 3:25 / 3:27 | 3:57 / 4:00 | 3:34 / 3:36 | 3:32 / 3:35 |
| `core-tests (amd64, missions)` | — | 9:59 / 10:02 | 9:07 / 9:09 | 11:02 / 11:05 |
| `core-tests (amd64, other)` | — | 11:24 / 11:27 | 10:31 / 10:33 | 10:31 / 10:34 |
| `core-tests (arm64, missions)` | — | 9:37 / 9:43 | 9:48 / 9:52 | 8:29 / 8:34 |
| `core-tests (arm64, other)` | — | 9:22 / 9:27 | 10:02 / 10:06 | 9:59 / 10:04 |
| `desktop-core` | 10:09 / 10:11 | 7:56 / 7:58 | 6:41 / 6:43 | 7:38 / 7:41 |
| `desktop-missions` | 9:46 / 9:48 | 8:46 / 8:48 | 9:24 / 9:26 | 9:48 / 9:51 |
| `desktop-aruco` | 7:43 / 7:45 | 10:13 / 10:16 | 9:03 / 9:05 | 9:49 / 9:52 |
| `workspace` | — | 8:30 / 8:32 | 8:09 / 8:12 | 9:02 / 9:05 |
| `ci-gate` | 0:05 / 0:08 | 0:05 / 0:08 | 0:06 / 0:09 | 0:05 / 0:08 |
| **Full run** | **43:07 / 43:19** | **14:32 / 14:46** | **13:19 / 13:30** | **13:52 / 14:05** |
| Total runner time | 87:55 | 88:56 | 84:14 | 87:59 |

Each native architecture passed 58 missions cases and 2,461 other cases, matching the original 2,519. The simulator passed 280 tests and both repository environments passed 503. The new jobs overlapped on up to eight runners. These runs had little queueing and do not measure cold builds or a busy organization.

By 30 December 2026 a full run took 20 to 21 minutes, because flight tests had been added to the desktop jobs. Moving them to `flight-tests`, and the repository tests inside core to `repo-in-core`, brought [one run](https://github.com/edra-unb-fga/workspace-template/actions/runs/52866543455) to 15:42 with the same tests. `desktop-aruco` was the last job to finish.

We kept the serial image loader. Median load time was 115.5 s across eight parallel loads, 112 s across twelve earlier serial loads ([one](https://github.com/edra-unb-fga/workspace-template/actions/runs/52092112470), [two](https://github.com/edra-unb-fga/workspace-template/actions/runs/52087661553), [three](https://github.com/edra-unb-fga/workspace-template/actions/runs/52060843066) and the baseline) and 128 s across the final four serial loads. Across all sixteen serial loads the median was 121.5 s. The difference was small compared with the 69–138 s range across runners, and the jobs ran on different machines.

### ArUco corner refinement and per-camera recall gates (2026-12-23, Issue #84)

Source overlay (`--platform-dev --software`) on local `reference-core:local`
`sha256:319318e7d5de…` and `reference-sim:local` `sha256:d44d4f3ee097…`. Each run is one
flight ending in confirmed landing and disarm; recall is `matched/eligible` frames.

| Scenario and resolution | Runs: recall | Position / orientation error p95, worst run |
|---|---|---|
| `aruco_inspection` 360p | `439/439`, `444/445`, `447/447` | `0.032 m` / `5.0 deg` |
| `aruco_poses` 360p | `620/620`, `611/611`, `623/623` | `0.082 m` / `2.5 deg` |
| `aruco_front_inspection` stock | `658/658`, `662/662`, `642/642` | `0.084 m` / `0.24 deg` |
| `aruco_absent` 360p | no target decode in `1353` frames, distractor decoded `449` times | n/a |
| Refinement removed, `aruco_inspection` 360p | `397/444` (fails the gate) | `0.041 m` / `9.2 deg` |
| Refinement removed, `aruco_poses` 360p | `561/617` (fails the gate) | `0.116 m` / `20.5 deg` (fails) |
| Refinement removed, `aruco_front_inspection` stock | `672/672` (passes the gate) | `0.102 m` / `1.1 deg` |
| `aruco_front_inspection` 360p | no eligible frame in `2017` (`668` `out_of_margin`, `225` `steep_incidence`) | n/a |

Before the front fixture climbed to 2.4 m it produced no eligible frame at stock
resolution (`0` of `1912`; `865` rejected as `steep_incidence`). Not verified: hosted
runners, GPU rendering, or hardware at these gates. The three front runs were judged with
the old `0.60` limit; their recall of `1.0` is what set the new one.

### Walkthrough on two containers (2026-12-24, Issue #104)

Local images `reference-core` `sha256:41b12366e4a2…` and `reference-sim` `sha256:89d3888e9a16…`, which hold the code of `0ec68e9`; software rendering, all flights landed and disarmed.

- Without a screen, `x500_down` at stock resolution: every README command except the build. `verify` matched 375 images at 30 images per simulated second.
- Recording that flight with the [walkthrough](walkthrough.md#4-inspect-ros-and-record-a-bounded-run) command wrote all eight topics.
- GUI on a virtual X display, `x500_down --profile fast`: both windows opened, the RViz camera panel showed the marker during flight, and `gui x500_front --restart` changed the camera.

### Not verified

- Raspberry Pi, a real camera, a real flight controller, and any real flight.
- The GUI of the two-container system on a real desktop: Intel rendering, the 3D view of Gazebo, and using the windows with a mouse.
- AMD and NVIDIA graphics ([#18](https://github.com/edra-unb-fga/workspace-template/issues/18)).
- Publishing or downloading images of the two-container system ([#11](https://github.com/edra-unb-fga/workspace-template/issues/11)).
