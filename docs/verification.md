# Verification and evidence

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
interrupted recording or incomplete flight returns nonzero. This is separate
from `verify` and CI.

The recorder waits for a nonzero simulation clock and advancing pose, PX4
local position, status, land detection and a drone that can be prepared. Only the
clock watchdog uses wall time. The recording contains ENU positions, xyzw
attitudes, velocities, estimates, goals, control state, and command source
and receipt times. The recorder rotates the x500's 0.24 m body offset before
differencing positions so tilt alone adds no speed.

Either `GotoSetpoint` or `TrajectorySetpoint` provides movement evidence.
All four trials require control through the trial's Land action. An earlier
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
  heartbeats from the first heartbeat through Land or takeover. Gaps before
  takeoff do not count.

### Known results with the current adapter

All four software-rendered x500 trials failed. The 12 m leg reached 7.212 m/s
and 43.098° of tilt, with 90.621° heading error. The adapter sent seven more
commands after Land. Earlier 1× and 0.5× recordings both fail on replay.

| Cancel | PX4 speed (m/s) | True vertical speed (m/s) | Horizontal excursion (m) | PX4 speed rise (m/s) | Touchdown sideways (m/s) | Outputs after Land |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Level | 3.088 | +0.134 | 45.115 | 8.137 | 4.802 | 10 |
| Climbing | 3.127 | +3.465 | 37.357 | 6.610 | 0.304 | 20 |
| Descending | 3.131 | −1.318 | 50.874 | 8.499 | 2.812 | 10 |

All cancels triggered landing and continued acceleration. A small displacement
after slowing can reflect a vehicle already on the ground. An earlier descent
trial with a 7 m height change ended upside down (179.949° final tilt).
The 5 m descent ended upright. These observations are for isolated simulation.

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
2. The client times samples with a monotonic clock. The adapter publishes at
   least 5 states a second. A gap over one wall second, a clock rewind or a change
   of mission ID fails verification. Active samples must show an armed vehicle
   that is not on the ground, that the mission flies, and that is at
   least `min(0.5 * takeoff_m, 1.0)` metres above the baseline, for one continuous
   wall second with advancing simulation stamps. The last landing and a flight in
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

## Recorded qualification

### Wave 1.6 closing qualification (2026-12-21, PR #73 / Issue #63)

Wave 1.6 completed with squash-merge `d4bcc4b698a95f23ab3e8e730d7f18e31430a9b4` ([PR #73](https://github.com/edra-unb-fga/workspace-template/pull/73), closing [#63](https://github.com/edra-unb-fga/workspace-template/issues/63)) after Codex Astra R4 `PASS` on `bcfc23a`. Hosted Tier 1 CI [Run 50762141504](https://github.com/edra-unb-fga/workspace-template/actions/runs/50762141504) passed `7/7` jobs plus `ci-gate`:

- `mission_multi_flight` (`360p`): `image=772 info=880 depth=0 depth_info=0 fps=26.4 errors=[]`, `airborne for 9.2 s above 1 m, safe release confirmed`.
- `aruco_inspection` (`360p`): `visible_target_recall=0.7387` (`294/398`), `pos p95=0.0395 m`, `ori p95=9.14 deg`, `aligned_observer_frames=1393/1615`, `truth_coverage=1.0`, `decoded_marker_counts={"7": 370, "8": 354}`, `raw_target_decode_frames=370`, `errors=[]`.
- `aruco_absent` (`360p`): `aligned_observer_frames=1476/1567`, `target_detection_frames=0`, `raw_target_decode_frames=0`, `false_positive_frames=0`, `decoded_marker_counts={"8": 389}`, `errors=[]`.
- Hosted `reference-core:ci`: `sha256:8c25f356289cf1f0ce4ee5a17784530043a4fd80f349dad6ad60a045edf571ee` (fingerprint `sha256:5c6e9754aa065cb98a534256dbfeaf90976ea5981c9c6d14e360a477195dc025`).
- Hosted `reference-sim:ci`: `sha256:616cbbbb9a511527ba0635ac993bae397df38f3c166afa8e9331970549ffc7b8` (fingerprint `sha256:bb37d59a12f651c2cd40bd871cbd2e3bbff357dcd2fba11488518db6dda850cd`).
- Local `reference-tools:61e5ae1de329`: `sha256:4af47b6aa42530133afb498c68a1d22a356a274ca6657667250fee0b1809f15b`.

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

### ArUco visible-target recall & absent-target negative control (2026-12-21, Issue #64)

Live headless `--dev` 360p qualification on split `core` + `sim` overlays (`evaluate-aruco --seconds 60` + `mission`):

| Scenario & Profile | Camera / Observer / Truth | Recall / Accuracy / False Positives | Flight |
|---|---|---|---|
| `aruco_inspection --software --camera-resolution 360p` | `camera_frames=1349`, `received_frames=1338` (`ratio=0.992`), `truth_coverage=1.0` | `eligible_frames=438`, `matched_eligible_frames=395`, `visible_target_recall=0.9018` (`0.8665` on initial software qualification); `401` unique poses (`pos p95=0.0400 m`, `ori p95=9.17 deg`, `duplicates=0`, `visible_ids=[7, 8]`, `errors=[]`) | `status=4: landed and disarmed confirmed` |
| `aruco_inspection --camera-resolution 360p` (DRI) | `camera_frames=1794`, `received_frames=1775` (`ratio=0.989`), `truth_coverage=1.0` | `eligible_frames=441`, `matched_eligible_frames=401`, `visible_target_recall=0.9093` (`0.8941` on initial DRI qualification); `405` unique poses (`pos p95=0.0389 m`, `ori p95=9.25 deg`, `duplicates=0`, `visible_ids=[7, 8]`, `errors=[]`) | `status=4: landed and disarmed confirmed` |
| `aruco_absent --software --camera-resolution 360p` | `camera_frames=1405`, `received_frames=1396` (`ratio=0.994`), `truth_coverage=0.9993` | `expect_target=false`, `false_positive_frames=0`, `target_detection_frames=0`, `visible_ids=[8]`, `errors=[]` (distractor ID `8` actively decoded) | `status=4: landed and disarmed confirmed` |

Based on the software-rendered 360p measurements (`0.8665`–`0.9018`), `--min-visible-recall` defaulted to `0.60` (superseded above), leaving margin for hosted-CI CPU jitter and planar IPPE ambiguity while rejecting selective reporting. Negative-control mode also requires configured same-dictionary `expected_distractor_ids` to appear in `observed_visible_marker_ids` and rejects `target_id` in `observed_visible_marker_ids` when `max_false_positive_frames == 0` (catching unseen distractors and pose-rejected false decodes).

Latest status (2026-12-19, merged `main` at `8eeca7afcc599cc41848593202cff70edeecc724`, [PR #56](https://github.com/edra-unb-fga/workspace-template/pull/56) / [issue #24](https://github.com/edra-unb-fga/workspace-template/issues/24)): hosted GitHub Actions CI passed across PR #56 final [Run 50406944327](https://github.com/edra-unb-fga/workspace-template/actions/runs/50406944327) (`43d62da`, `5/5`: `17/17` C++ gtests, `195/195` split pytests, `x500_down`, `downstream_example`, `mission_route`, `mission_multi_flight`, calibrated `aruco_inspection --camera-resolution 360p`, native `arm64`), push-to-`main` [Run 50431945930](https://github.com/edra-unb-fga/workspace-template/actions/runs/50431945930) (`8eeca7a`, `5/5`), and manual `matrix.yaml` [Run 50439963529](https://github.com/edra-unb-fga/workspace-template/actions/runs/50439963529) (`8eeca7a`, `13m 50s`: `x500`, `x500_front`, `x500_down`, `x500_depth`, and `x500` failsafe with `gateway_mode_ipv4: isolated`). Prior local status (2026-12-18, PR 24b post-Astra Review v6 remediations): on the clean `52f5757` split images `reference-core:local` (`sha256:319318e7d5de005b7d4e111c54fa673324d23012ea1986db52e1c5614edad466`, `900,323,198` bytes content / `4.22 GB` disk) and `reference-sim:local` (`sha256:d44d4f3ee0978fff534019097fc24acf6b25185c4165db3c7f0cf8a2396e24af`, `3,761,406,192` bytes content / `12.3 GB` disk; identical `src/`, `docker/`, `scenarios/`, `profiles/`, and runtime stack), the post-v6 changes passed `tools/demo dev-build`, **`tools/demo test --dev` 182/182** (`96` `-m core` including `/workspace/build-core/mission_executor/test_mission_executor`, `44` `-m sim` against `/workspace/tests` and `/workspace/tools/benchmark_sim_sample.py`, `42` `-m repo` against `/workspace:ro`), clean `x500_down` (`29.5 fps`, `status=4`) plus standalone `bash tools/measure.sh` (`sim 180.63% / 852.6MiB`, `core 66.61% / 218.8MiB`, `RTF=0.998–1.000`) and `tools/demo logs` with shared ownership checks, and the live `--dev` 5s benchmark smoke exercising full-precision coverage fields (`RTF p10=0.999`, `camera=29.8 wall Hz`, `elapsed_s=4.9748s`, `rtf span=4.9071s / max_gap=0.1041s`, `gazebo_wall_hz span=4.3969s / max_gap=0.4096s`, `goal_status=5`). The clean `52f5757` build also passed fail-closed `dpkg-query -W` core isolation (`CORE_ISOLATION_OK`), `13/13` gtests, `x500_down --dev`, and independent `tools/demo restart-core`; the preceding `ec63762` images (identical `src/`, `scenarios/`, `profiles/`, and `compose*.yaml` runtime) passed the full 4-vehicle headless matrix, `x500` failsafe, calibrated `aruco_inspection --camera-resolution 360p`, and the clean-commit (`dirty: false`) 8-trial interleaved monolith-vs-split `benchmark_yard` comparison ([performance](performance.md#interleaved-monolith-bf4d445-vs-split-n2-ec63762-headless-benchmark)).

## Core + Sim Split Qualification (2026-12-18, PR 24b)

- **Clean built image digests (`52f5757`; identical `src/`, `docker/`, `scenarios/`, `profiles/`, and runtime stack):**
  - `reference-core:local`: `sha256:319318e7d5de005b7d4e111c54fa673324d23012ea1986db52e1c5614edad466` (`900,323,198` bytes content / `4.22 GB` disk)
  - `reference-sim:local`: `sha256:d44d4f3ee0978fff534019097fc24acf6b25185c4165db3c7f0cf8a2396e24af` (`3,761,406,192` bytes content / `12.3 GB` disk)
- **Post-Astra Review v6 offline & live checks (`tools/demo dev-build` + `tools/demo test --dev`):**
  - `tools/demo test --dev`: **182/182 passed** (`96 passed in 7.15s` `-m core` running `/workspace/build-core/mission_executor/test_mission_executor`, `44 passed in 6.74s` `-m sim` running against `/workspace/tests` + `/workspace/tools/benchmark_sim_sample.py`, `42 passed in 16.74s` `-m repo` against `/workspace:ro`).
  - Live `--dev` benchmark smoke (`tools/demo benchmark --headless --repeats 1 --warmup 5 --seconds 5 --dev`, `launch.overlays=['compose.dev.yaml', 'compose.dri.yaml']`): `RTF p10=0.999, median=1.000`, `CPU median=338.1%`, `RAM max=1332 MiB`, `camera=29.8 wall Hz`, full-precision `gazebo_coverage` (`elapsed_s=4.97482919000322`, `rtf`: `49` samples / `span_s=4.907074096030556` / `max_gap_s=0.10414749203482643` / `last_gap_s=0.03994972899090499`; `gazebo_wall_hz`: `12` samples / `span_s=4.39688200497767` / `max_gap_s=0.4095673479605466` / `last_gap_s=0.31686027301475406`), `unix_segments=1`, `complete_ticks=4`, `fallback_ticks=0`, `cancel_to_landed_wall_s=8.75s`, `goal_status=5`.
  - Clean `tools/demo up x500_down` + `verify` + standalone `bash tools/measure.sh` + `tools/demo logs --no-follow --no-color` + `down`: `Healthy 15.8s`; `image=879 info=895 depth=0 depth_info=0 fps=29.5 errors=[]`; `status=4: landed and disarmed confirmed`; `sim cpu=180.63% mem=852.6MiB`, `core cpu=66.61% mem=218.8MiB`, `real_time_factor=0.9981–1.0001`.
- **Prior post-v4 / clean `52f5757` checks (same `src/`, `docker/`, `scenarios/`, `profiles/`):**
  - Post-v4 `tools/demo test`: single-nodeid positional checks (`1 passed` each via unfiltered `tools/demo test` and `-m=repo`).
  - `CORE_ISOLATION_OK` via fail-closed `inside.sh` + `dpkg-query -W -f="${db:Status-Status}"` check inside `reference-core:local` (zero `/opt/px4`, `/opt/microxrce-install`, `reference_sim`, `reference_bringup`, `gz`, `rviz2`, `MicroXRCEAgent`, `ros-lyrical-rviz2`, `ros-lyrical-ros-gz-bridge`, `ros-lyrical-vision-msgs-rviz-plugins`, or `gz-jetty`).
  - `test_mission_executor`: **13/13 passed** (`2718 ms`); `tools/demo test`: **175/175 passed** (`96` core, `44` sim, `35` repo); cross-suite `-k` (`test_dri_on_supported_host`: `4 passed`; `test_benchmark_sim_sample`: `1 passed`).
  - `tools/demo dev-build` (`install-core`: 7 core packages, `install-sim`: 2 sim packages, `log-core`, `log-sim`), `x500_down --dev` (`Healthy 15.7s`, `29.1 fps`, `status=4`), `tools/demo restart-core` (`sim` `08615342ab96` `StartedAt` unchanged, `29.3 fps`, `status=4`), clean `x500_down` (`29.7 fps`, `status=4`), and 5s clean benchmark smoke (`RTF p10=0.999`, `camera=29.8 wall Hz`, `goal_status=5`).
- **Full live headless matrix, failsafe, and ArUco on `N2` (preceding `ec63762` images `d651974cfc07` / `fc6b7fad1196`, identical `src/`, `scenarios/`, `profiles/`, and `compose*.yaml` runtime):**

| Check / Scenario | Camera / Evaluation / Stats | Flight & Completion |
|---|---|---|
| `x500_down` (`verify` + `measure`) | `Healthy 13.7s`; `image=884 info=895 depth=0 depth_info=0 fps=29.6 errors=[]`; `sim cpu=182.18% mem=800MiB`, `core cpu=64.84% mem=241.5MiB`, `RTF=0.9994–0.9999` | `status=4: landed and disarmed confirmed` |
| `x500` (`verify`) | `Healthy 11.8s`; no camera expected or observed | `status=4: landed and disarmed confirmed` |
| `x500` (`failsafe`) | Heartbeat pause on `core` PID | `PX4 heartbeat loss observed nav_state=18; landed=True, armed=False, adapter_released=True` |
| `x500_front` (`verify`) | `Healthy 13.8s`; `image=880 info=895 depth=0 depth_info=0 fps=29.5 errors=[]` | `status=4: landed and disarmed confirmed` |
| `x500_depth` (`verify`) | `Healthy 13.8s`; `image=880 info=897 depth=891 depth_info=896 fps=29.5 errors=[]` | `status=4: landed and disarmed confirmed` |
| `aruco_inspection --camera-resolution 360p` (`evaluate-aruco --seconds 60` + `mission`) | Re-run passed (`Healthy 13.8s`) after an initial startup `mission rejected: active execution or scenario mismatch`; `390` aligned poses, `pos p95=0.0387 m` (`mean=0.0246 m`), `ori p95=9.29 deg` (`mean=3.69 deg`), `received_frames=1765`, `empty_frames=1375`, `coverage=0.221`, `unmatched=0`, `errors=[]` | `status=4: landed and disarmed confirmed` |

- **Prior pre-remediation `bb35eb2` check not re-run since `bb35eb2`:** `mission_multi_flight` (`29.6 fps`, `status=4`) passed on the prior images (`210ebeded901` / `a454a73546aa`).
- **Hosted GitHub Actions CI & manual matrix (`ubuntu-24.04` + `ubuntu-24.04-arm`, `gateway_mode_ipv4: isolated`):**
  - PR #56 final CI [Run 50406944327](https://github.com/edra-unb-fga/workspace-template/actions/runs/50406944327) (`43d62da`, `5/5` passed): `desktop-build` (`9m 17s`), `arm64` (`3m 58s`: `17/17` gtests, `96` `-m core`), `desktop-core` (`10m 36s`: `17/17` gtests, `96` `-m core`, `44` `-m sim`, `55` `-m repo` = `195/195` split pytests, `x500_down` `image=160 info=185 fps=25.8 errors=[]`, `status=4`), `desktop-missions` (`11m 58s`: `downstream_example`, `mission_route`), and `desktop-aruco` (`11m 07s`: `mission_multi_flight`, calibrated `aruco_inspection --camera-resolution 360p`, `status=4`).
  - Push-to-`main` CI [Run 50431945930](https://github.com/edra-unb-fga/workspace-template/actions/runs/50431945930) (`8eeca7a`, `5/5` passed): `desktop-build` (`51m 21s`, cold `main` split cache), `arm64` (`13m 25s`), `desktop-core` (`12m 57s`), `desktop-missions` (`10m 35s`), and `desktop-aruco` (`12m 08s`).
  - Manual `matrix.yaml` [Run 50439963529](https://github.com/edra-unb-fga/workspace-template/actions/runs/50439963529) (`8eeca7a`, `13m 50s` job duration): `x500` (`status=4`), `x500_front` (`image=47 info=237 fps=6.0 errors=[]`, `status=4`), `x500_down` (`image=37 info=219 fps=5.2 errors=[]`, `status=4`), `x500_depth` (`image=22 info=163 depth=50 depth_info=163 fps=4.1 errors=[]`, `status=4`), and `x500` failsafe (`PX4 heartbeat loss observed nav_state=18; landed=True, armed=False, adapter_released=True`).
- **Remaining unverified paths:** release tag publication (`release.yaml`) and live `tools/image_fingerprint.py verify-registry` / fresh GHCR digest consumption ([issue #11](https://github.com/edra-unb-fga/workspace-template/issues/11)), GUI/DRI/RViz visual inspection on the split `core` + `sim` containers, physical Raspberry Pi / ARM64 hardware deployment, AMD and NVIDIA GPU host paths, and 2-class synthetic reference-pad detection ([issue #31](https://github.com/edra-unb-fga/workspace-template/issues/31)).

## Historical single-container qualification (2026-12-17, Issue #48 migration)

Latest local status (2026-12-17, Issue #48 post-v3 test-restoration rebuild): clean image `reference-starter:local` (`sha256:830d73b29ef04cfdbf964d31728878b548ba5fa72d41d5cddf563ef9c5bd5afc`, Ubuntu 26.04 / ROS 2 Lyrical / Gazebo Jetty `1.0.0-2~resolute` / PX4 `v1.18.0` / `px4_msgs` `v1.18.0` `df266a08` / isolated Micro-XRCE-DDS-Agent `2.4.x` with full-SHA superbuild pins / distro OpenCV `4.10.0` / `ros-lyrical-cv-bridge` / `ros-lyrical-behaviortree-cpp=4.11.1`) passed **12/12 C++ executor gtests**, **101/101 pytest tests** with duplicate-free `test_adapter_ros.py` recovery coverage (zero `rcl` timer callback teardown errors), and `x500_down` (`verify`: `status=4`, `image=231 info=871 depth=0 depth_info=0 fps=8.3 errors=[]`). Preceding builds `sha256:2731a785e0cbe392d4aaf6bf17f72c44f2e8e09a84028acb243d59e407464b36` (`194f0d7`, identical `src/` runtime: `x500 failsafe`: `nav_state=18; landed=True, armed=False, adapter_released=True`, `x500_down verify`: `status=4`, `image=221 info=890 depth=0 depth_info=0 fps=7.4 errors=[]`), `sha256:221c5cfd7d9a5de4a6ab3651ae068d8bcadb6534c7036564476421010b45be9b` (`b9ff03c`, `x500_down` `measure`: `RTF=1.0007`, `cpu=310.04%`, `mem=978.1MiB`), and `sha256:45054f8c10b923f9881d511b76f226377df321295a1de193e634514b620c224c` (`82758bd`, identical Gazebo/RViz rendering and mission packages) additionally passed the full four-vehicle matrix (`x500`, `x500_down`, `x500_front`, `x500_depth`), `downstream_example`, `mission_route`, `mission_multi_flight`, calibrated `aruco_inspection --camera-resolution 360p` (`269` aligned poses), live X11/DRI GUI verification (`Gazebo Jetty 10.7.0`, Intel `Mesa 26.2.4` DRI, `RViz2 15.3.1` at `31 fps`), and the transient `--rm` `cp314` `ai-edge-litert==2.5.0` `Interpreter.invoke()` + `ncnn==1.0.20261020` `Net.extract()` real inference smoke test. Documentation updates (`README.md`, `docs/`) are excluded from the Docker context via `.dockerignore`, preserving `sha256:830d73b29ef04cfdbf964d31728878b548ba5fa72d41d5cddf563ef9c5bd5afc`. Hosted PR #52 CI ([Run 50179050312](https://github.com/edra-unb-fga/workspace-template/actions/runs/50179050312) on `0db6f64`) passed all 5 jobs including native `ubuntu-24.04-arm` (`aarch64`) C++ executor tests and real `ai-edge-litert` / `ncnn` / `cv_bridge` inference smoke; [Run 50189792674](https://github.com/edra-unb-fga/workspace-template/actions/runs/50189792674) on `9cd6ae1` passed 4/5 jobs while `desktop-core` surfaced a slow-RTF (`~0.29`) `vehicle_land_detected` 1 Hz sim-time cutoff race fixed by `LANDED_MAX_AGE_S = 8.0`; hosted checks do not qualify GPU GUI or hardware operation.

PR checks build the desktop image, run scenario/bridge/frame/lifecycle unit and C++ executor tests, run default headless flight/camera plus mission/ArUco checks, and build the ROS companion image on a native ARM64 runner. The manual matrix (`workflow_dispatch`, single-build sequential job) repeats the flight on all four vehicles and runs the Offboard-loss test. The separate Offboard-loss test takes off, pauses the adapter process, and checks that PX4 leaves Offboard, lands, and disarms under `COM_OF_LOSS_T=1` and `COM_OBL_RC_ACT=4`.

Pass criteria: PX4 action servers accept a ready mission, the tree returns success, PX4 reports landed and disarmed, the configured Gazebo world appears in actual topics, and each expected camera produces nonempty Image/CameraInfo frames with valid dimensions, focal length, frame ID, and advancing timestamps. The base model expects no camera. `tools/demo verify` applies the same checks locally.

Record elapsed mission time, `docker stats --no-stream`, camera frame counts/rate, and Gazebo `/world/<name>/stats` real-time factor when comparing variants or container layouts. There is no performance threshold until a baseline is measured. Keep logs and image digests with each result. A successful source build alone does not establish flight or camera correctness.

## Ubuntu 26.04 / ROS 2 Lyrical / Gazebo Jetty / PX4 v1.18 migration qualification (2026-12-17)

Latest clean local image `reference-starter:local` (`sha256:830d73b29ef04cfdbf964d31728878b548ba5fa72d41d5cddf563ef9c5bd5afc`, identical `src/` runtime to `sha256:2731a785e0cbe392d4aaf6bf17f72c44f2e8e09a84028acb243d59e407464b36`, aligning `LANDED_MAX_AGE_S = 8.0` / `landed_fresh()` and `begin_execution` rejection logging in `px4_flight_adapter` with duplicate-free `tests/test_adapter_ros.py` coverage on top of cached PX4/Agent/BT layers) plus preceding images `sha256:221c5cfd7d9a5de4a6ab3651ae068d8bcadb6534c7036564476421010b45be9b` (`b9ff03c`) and `sha256:45054f8c10b923f9881d511b76f226377df321295a1de193e634514b620c224c` (`82758bd`) verified on branch `feat/stack-migration-lyrical-px4-1.18`:

- **Verified component versions & isolation:**
  - Base: `ros:lyrical-ros-base-resolute@sha256:2c189bf7c3778598c7e3146caaad8a5bef6c68a35994656ba1374248e8bab65f` (Python `3.14.4`, GCC `15.2.0`), `ros-lyrical-fastdds=3.6.2-1resolute.20260728.174239`, `ros-lyrical-behaviortree-cpp=4.11.1-1resolute.20261126.021605`, `ros-lyrical-cv-bridge=4.1.0-3resolute.20261126.013516`, `ros-lyrical-ros-gz-bridge=3.0.12-1resolute.20261126.014257`, `ros-lyrical-rviz2=15.3.1-1resolute.20261130.185223`, `ros-lyrical-vision-msgs=4.3.0-1resolute.20261125.005816`, `python3-opencv=4.10.0+dfsg-7ubuntu5`, `python3-numpy=1:2.3.5+ds-3ubuntu1` (desktop runtime `numpy 2.5.5` from PX4 requirements), `gz-jetty=1.0.0-2~resolute`, `libgz-sim10-dev=10.7.0-1~resolute`.
  - FastDDS isolation verified via `ldd`: `MicroXRCEAgent` links solely against `/opt/microxrce-install/lib` (`libmicroxrcedds_agent.so.2.4`, `libfastrtps.so.2.14.8`, `libfastcdr.so.2.2.9`); `/usr/local/lib` contains no FastDDS/FastCDR libraries; ROS 2 Lyrical nodes (`mission_runner`, `rclpy`) use `/opt/ros/lyrical/lib` FastDDS 3.x exclusively.
- **Unit & lifecycle suites (on latest `sha256:830d73b29ef0…`):**
  - `test_mission_executor`: **12/12 passed** (`2120 ms`).
  - `python3 -m pytest -q /opt/reference/tests`: **101 passed** (`6.74s`, zero duplicate test definitions, zero failures/skips, and **zero** `Failed to remove timer jump callback` stderr errors), including `test_vision_abi.py` (OpenCV `4.10.0`, NumPy `2.*`, `cv2.aruco` generate + `CvBridge` roundtrip + `ArucoDetector.detectMarkers`, float depth), `test_control_lease.py` (`landed_fresh()` slow-RTF window), `test_adapter_ros.py` (`VehicleStatus.MESSAGE_VERSION == 4`, `/fmu/out/vehicle_status_v4`, Offboard recovery assertions, slow-RTF `landed_at` cadence & expiration), `test_bridge.py`, `test_gz_env.py`, and `test_ci_docker.py`.
- **Transient throwaway `cp314` model-invocation smoke test (`amd64`, not baked into baseline image):**
  - `ai-edge-litert==2.5.0` (`cp314` manylinux wheel) and `ncnn==1.0.20261020` (`cp314` manylinux wheel) ran alongside `numpy 2.5.5`, `cv2 4.10.0`, and `ros-lyrical-cv-bridge` without conflict:
  - LiteRT built a valid TFLite v3 `RELU` FlatBuffer, ran `ai_edge_litert.interpreter.Interpreter.invoke()` on `[[-2.0, 0.0, 1.5, 3.0]]` → `[[0.0, 0.0, 1.5, 3.0]]`.
  - NCNN loaded `ReLU` graphs via `ncnn.Net()`, ran `Extractor.extract()` on cloned 1D `[-2.0, 0.0, 1.5, 3.0]` → `[0.0, 0.0, 1.5, 3.0]` and `ncnn.Mat.from_pixels` `(16, 16, 3)` RGB → `(3, 16, 16)` (owned NCNN buffers via `.clone()` or `from_pixels`; bare uncloned 1D NumPy views segfault in NCNN `extract()`).
- **Native ARM64 runtime & inference (`ubuntu-24.04-arm`, [Run 50179050312](https://github.com/edra-unb-fga/workspace-template/actions/runs/50179050312)):**
  - Verified on PR #52 temporary smoke commit `0db6f64` (subsequently reverted cleanly back to steady-state `load: false` in `.github/workflows/ci.yaml`): `uname -m` = `aarch64`, `/opt/reference/build/mission_executor/test_mission_executor` **12/12 passed** (`2413 ms`), and transient `cp314` `ai-edge-litert==2.5.0` + `ncnn==1.0.20261020` + `ros-lyrical-cv-bridge` + `px4_msgs` (`VehicleStatus.MESSAGE_VERSION == 4`) smoke produced `arch= aarch64 numpy= 2.3.5 cv2= 4.10.0 litert_out= [[0.0, 0.0, 1.5, 3.0]] ncnn_out= [0.0, 0.0, 1.5, 3.0] ncnn_img_shape= (3, 16, 16) aruco_ids= [7] ARM64_REAL_INFERENCE_OK`.
- **Latest headless verify & failsafe (`sha256:830d73b29ef0…`, `sha256:2731a785e0cb…` identical `src/` failsafe, and prior `sha256:221c5cfd7d9a…` measure):**
  - `sha256:830d73b29ef0…` `x500_down` (`verify`): `mission status=4: landed and disarmed confirmed`, `image=231 info=871 depth=0 depth_info=0 fps=8.3 errors=[]`.
  - `sha256:2731a785e0cb…` `x500` (`failsafe`) & `x500_down` (`verify`): `PX4 heartbeat loss observed nav_state=18; landed=True, armed=False, adapter_released=True`; `mission status=4: landed and disarmed confirmed`, `image=221 info=890 depth=0 depth_info=0 fps=7.4 errors=[]`.
  - `sha256:221c5cfd7d9a…` `x500_down` (`verify` + `measure`): `mission status=4: landed and disarmed confirmed`, `image=492 info=886 depth=0 depth_info=0 fps=16.7 errors=[]`, `cpu=310.04% mem=978.1MiB`, `real_time_factor=1.0007`.
- **Live X11/DRI GUI audit (`sha256:45054f8c10b9…`, `tools/demo gui`):**
  - Hardware DRI verified inside container (`glx`/Ogre2 `GL_VERSION=4.6 Mesa 26.2.4`, `Mesa Intel(R) Graphics (RPL-S)`, `RViz2 15.3.1` at `31 fps`, zero crashes): both `x500_down` (`image=99 info=289 fps=10.8 errors=[]`, `status=4`) and `aruco_inspection --camera-resolution 360p` (`image=239 info=388 fps=18.7 errors=[]`, `/diagnostics` `observed`, `/perception/aruco/markers` green 3D overlay visible over ID `7`, `status=4`) verified visually.
- **Full preceding headless four-vehicle & ArUco matrix (`sha256:45054f8c10b9…`):**

| Check / Scenario | Camera / Evaluation / Stats | Flight & Completion |
|---|---|---|
| `x500_down` (`verify` + `measure`) | `image=425 info=895 depth=0 depth_info=0 fps=14.3 errors=[]`; `cpu=197.27% mem=1.002GiB`, `real_time_factor=0.9997` | `status=4: landed and disarmed confirmed` |
| `x500` (`verify`) | No camera expected or observed | `status=4: landed and disarmed confirmed` |
| `x500_front` (`verify`) | `image=214 info=896 depth=0 depth_info=0 fps=7.3 errors=[]` | `status=4: landed and disarmed confirmed` |
| `x500_depth` (`verify`) | `image=93 info=868 depth=336 depth_info=868 fps=3.2 errors=[]` | `status=4: landed and disarmed confirmed` |
| `downstream_example` (`verify`) | `image=476 info=895 depth=0 depth_info=0 fps=16.0 errors=[]` | `status=4: landed and disarmed confirmed` |
| `mission_route` (`verify`) | `image=225 info=895 depth=0 depth_info=0 fps=7.5 errors=[]` | `status=4: landed and disarmed confirmed` |
| `mission_multi_flight` (`verify`) | `image=259 info=868 depth=0 depth_info=0 fps=8.9 errors=[]` | `status=4: landed and disarmed confirmed` |
| `aruco_inspection --camera-resolution 360p` (`evaluate-aruco --seconds 60` + `mission`) | `269` aligned poses, `pos p95=0.0443 m`, `ori p95=9.22 deg`, `received_frames=978`, `empty_frames=709`, `detection_coverage=0.2751`, `unmatched_observations=0`, `errors=[]` | `status=4: landed and disarmed confirmed` |
| `x500` (`failsafe`) | N/A | `PX4 heartbeat loss observed nav_state=18; landed=True, armed=False, adapter_released=True` |

- **Remaining unverified paths:** physical Raspberry Pi / ARM64 hardware deployment (camera / flight-controller hardware), AMD and NVIDIA GPU host paths, and 2-class synthetic reference-pad detection ([issue #31](https://github.com/edra-unb-fga/workspace-template/issues/31)).

## Pre-merge audit hardening qualification (2026-12-16)

Latest clean local image `reference-starter:local` (`sha256:e5cee197d6ad60fb82db4be9830d8790c102b7856fd8b63f609ef405022dbfdf`, built with cached base layers 1–13 and verified `ros-jazzy-behaviortree-cpp=4.10.0-1noble.20260902.082337`) plus preceding hardening image `sha256:dccde64701fe30b90e66778a2bfae55a7f456e0a8c9fccd5f9569d86368fc125` qualified all pre-merge audit fixes before doc-only `docs/verification.md` finalization:

- **C++ & Python unit/lifecycle suites (inside clean container `sha256:e5cee197d6ad…`):** `test_mission_executor` **12/12 passed** (`2132 ms`); `python3 -m pytest -q /opt/reference/tests` **93 passed** (`6.32s`, zero failures/skips), adding regressions for post-heartbeat takeoff prestream gating, Offboard-loss vs. residual disarmed `OFFBOARD` handoff in `mission_multi_flight`, transient recovery nav-state latching and pending takeoff success override, cancellation overriding pending target hold deferred until `is_cancel_requested`, nonfinite position telemetry safety, pre-assigned goal-UUID submission/result timeout/interrupt cancellation requiring fresh post-cancel `/flight/state` and preserving unresolved warnings across interrupts, verifier recovery-wait budget scaling, `benchmark.py` per-trial `reference.trial_id` label ownership and fail-closed container-ID binding with `tmp_path` isolation, ArUco `optical_frame` and `CameraInfo` validation, parameterized 6-DoF transform-direction tests across all three `cameras.yaml` mounts, and `docker/check-bt-version.sh`.
- **Headless live checks on latest clean image `sha256:e5cee197d6ad…`:**
  - `x500_down` (`verify`): `mission status=4: landed and disarmed confirmed`, `image=594 info=904 fps=19.9 errors=[]`.
  - `mission_multi_flight` (`verify`): `mission status=4: landed and disarmed confirmed`, `image=547 info=904 fps=18.3 errors=[]`.
  - `x500` (`failsafe`): `PX4 heartbeat loss observed nav_state=18; landed=True, armed=False, adapter_released=True`.
  - `benchmark` (`--headless --repeats 1 --warmup 5 --seconds 5`): `cancel response=0`, `RTF p10=0.999`, `median=1.000`, `CPU median=439.6%`, `RAM max=1280 MiB`, `camera=19.2 wall Hz`, owned container stopped and removed cleanly.
- **Full four-vehicle & ArUco qualification on preceding `sha256:dccde64701fe…` (same camera/BT/world stack):**

| Check / Scenario | Camera / Evaluation | Flight & Completion |
|---|---|---|
| `x500_down` (`verify` + `measure`) | `image=559 info=882 fps=19.2 errors=[]`; `gazebo-stats.txt` (`sim_time 40.332s–44.120s`, RTF `0.997–1.001`) | `status=4: landed and disarmed confirmed` |
| `x500` (`verify`) | No camera expected or observed | `status=4: landed and disarmed confirmed` |
| `x500_front` (`verify`) | `image=654 info=903 fps=21.9 errors=[]` | `status=4: landed and disarmed confirmed` |
| `x500_depth` (`verify`) | `image=490 info=901 depth=611 depth_info=900 fps=16.5 errors=[]` | `status=4: landed and disarmed confirmed` |
| `mission_multi_flight` (`verify`) | `image=540 info=894 fps=18.3 errors=[]` | `status=4: landed and disarmed confirmed` |
| `aruco_inspection` (`evaluate-aruco --seconds 60` + `mission`) | `217` aligned poses, `pos p95=0.02232 m`, `ori p95=6.962 deg`, `received_frames=748`, `empty_frames=531`, `detection_coverage=0.2901`, `unmatched_observations=0`, `errors=[]` | `status=4: landed and disarmed confirmed` |
| `x500` (`failsafe`) | N/A | `PX4 heartbeat loss observed nav_state=18; landed=True, armed=False, adapter_released=True` |

### Prior stabilization baseline (`b0df5e2`, `sha256:08a6a820a256…`)

The immediately preceding stabilization image (`sha256:08a6a820a25608f4d1c74785040c2d8ccf74dea9a642d285b70a7654fea9ec5c`, committed at `b0df5e2`) also verified `mission_route` (`status=4`), `mission_hover` (`status=4`), `x500_down --mission hover` (`status=4`), `downstream_example` (`status=4`, log `Downstream example execution ... (downstream-scenario)`), `x500_down --dev` (`dev-build` + `62 passed` + `verify`), and the `--software` `apt-drift-probe` (`libgz-sim8`/`gz-sim8-cli` `8.16.0-1~noble`, `libgz-transport13`/`gz-transport13-cli` `13.7.1-1~noble`, `ros-jazzy-ros-gz-bridge=1.0.25-1noble.20261105.093704`, Mesa `25.2.8-0ubuntu0.24.04.5`).
- **Remaining unverified paths:** refreshed GitHub Actions desktop + native ARM64 runs on the final hardening commit, AMD and NVIDIA GPU host paths, Raspberry Pi camera / flight-controller hardware, GPU inference, and 2-class synthetic reference-pad detection (deferred from this PR to [issue #31](https://github.com/edra-unb-fga/workspace-template/issues/31)).

## Historical Jazzy clean-image qualification (2026-10-01)

Source `22cd03c` built desktop image
`sha256:7faf786fb222149216982e269d886556847d4e0a609cd51a36352feee17fb60c`.
It passed 45 tests and the default unmounted headless flight/camera gate:
579 RGB frames / 894 CameraInfo messages, no probe errors, mission success and
fresh landed/disarmed confirmation. That historical Jazzy vision stack used OpenCV 5
and NumPy 2; color, PNG and float-depth ABI round trips are included in the suite.

The four-vehicle matrix used `9f6b32a`, image
`sha256:fde071e9541d0d4d8e32a865044b9e5e147da7e3a9d4ebbf6a937b46ba95ed20`,
and passed 42 tests plus these 30-wall-second actual-camera checks:

| Scenario | RGB / RGB CameraInfo | Depth / depth CameraInfo | Flight |
|---|---:|---:|---|
| x500_down | 583 / 875 | — | Success, landed/disarmed |
| x500_front | 606 / 881 | — | Success, landed/disarmed |
| x500_depth | 499 / 895 | 579 / 894 | Success, landed/disarmed |
| x500 | No camera expected or observed | — | Success, landed/disarmed |

Subsequent changes centered the RViz view, kept the BT transition publisher
available between executions, isolated Gazebo CLI/`px4` runtime environments from ROS
`gz_*_vendor` drift, fixed adapter/executor completion ownership, added mission-owned
blackboard parameter forwarding, and removed the broken stock-COCO YOLO example in favor of
synthetic reference-pad detection ([issue #31](https://github.com/edra-unb-fga/workspace-template/issues/31)).
Camera mappings, transforms and stock models
are unchanged. Camera probes check their actual dimensions, calibration,
frame IDs and advancing timestamps; topic names alone do not qualify a camera.

## Selecting tests

Run `tools/demo test` for the full split suite (`-m core` in `core`, `-m sim` in `sim`, `-m repo` in `core` against the read-only checkout). Use `tools/demo test -m core` for application, ROS and checkout contract tests, `tools/demo test -m sim` for simulator assets, Gazebo environment, bridges and benchmarks, or `tools/demo test -m repo` for Dockerfile/Compose/CI/CLI checks. New tests default to `core`. Mark simulator tests with `pytest.mark.sim` and keep simulator-only imports and asset access inside test functions so `core` collection stays portable.

`tools/demo test -m core` runs cleanly inside `reference-core:local` without `/opt/px4`, `reference_sim`, or `reference_bringup`. The native ARM64 CI job also builds and loads `--target core` and runs `test_mission_executor` plus `pytest -m core`. The `sim` suite queries fixture poses in two isolated, paused Gazebo servers. The mission-node tests use stand-in servers that are missing, dead, slow or silent, so warnings about `/mock/...` servers are expected.

## Runtime and graphical checks

The latest `22cd03c` clean image passed downstream-plugin and repeated multi-flight
checks, including a second whole execution, plus the Offboard-loss test. Route
execution passed in clean image `c29a2cff…` at `ec0b4a2`. An independent observer
measured 2.949 m above ground for the route's second 3 m waypoint. The multi-flight
tree completed two takeoff/land segments, then a second whole execution. Earlier
busy/overlap and airborne cancellation checks rejected competing ownership and
confirmed safe landing. The corrected heartbeat-loss harness observed PX4 leave
Offboard into `nav_state=18` (AUTO_LAND), land and disarm, then release adapter
ownership after resuming it. The earlier harness failure occurred before takeoff
because it reserved execution ahead of public adapter readiness.

Full restart preserved the running container/configuration on invalid input,
accepted active cancellation across clean→development and development→clean
source-root changes, and recreated a SIGSTOP-stalled mission process despite
unavailable cancellation. Recreation took 4–7 wall seconds on this host, followed
by fresh readiness. Land success now requires the same fresh landed/disarmed confirmation as execution
completion. A regression reproduces stale landed telemetry, keeps the action
pending, then accepts fresh confirmation; it prevents a successful tree from
being reported failed during delayed telemetry delivery. Completion diagnostics
distinguish an unavailable service, a deadline and an unsafe response.

The suite separately exercises timeout, estimator reset,
recovery-unconfirmed rejection and paused-simulation safety timers in an isolated
ROS domain. Fake telemetry never enters the real simulator.

The clean `ec0b4a2` fast-profile yard passed GUI flight and camera checks.
The final saved RViz view was visually checked in `01ae421`, image
`sha256:e71a2f35575736fb27d7da477502114c88b372c05250d8460f58801a11fdedf7`:
Gazebo showed the spawned stock model and distinct marker/distractor, while RViz
painted the real front image, TF axes and green body-relative target geometry.
An airborne MarkerArray subscriber received the target pose; 385 paired optical/body
observations arrived with no probe errors, followed by confirmed landing.
The [camera guide](camera.md#inspect-the-fiducial-pose-in-rviz) includes the screenshot
and runnable probe/mission sequence. The obsolete MarkerArray property and view
framing failures were found by inspection, not by a topic-presence check.

The [front/downward accuracy fixtures](camera.md#known-fixtures-and-their-limits)
remain source-overlay accuracy evidence, separately from clean transport/GUI gates.
Front position error p95 was 0.109 m, downward 0.0215 m. These are calibrated
simulated fixtures; arbitrary view angles, depth pose accuracy, world-frame
localization and hardware accuracy are unqualified.

A bounded rosbag check at `b2f91a3` captured all 15 node transitions observed by
an independent subscriber, with one execution ID, after keeping the transition
publisher alive between missions. The second explicit mission also succeeded.
Its 45-wall-second bag was finalized after SIGINT; an earlier per-execution
publisher had caused the recorder to miss the first two transitions. This checks
a pre-discovered recorder, not replay for late volatile subscribers.

## Synthetic reference-pad detection follow-up

The legacy stock-COCO YOLO example (`yolo_perception`) was removed before merging so
unqualified general-object detection artifacts do not ship with the core baseline.
2-class synthetic reference-pad detection (`ref_pad_target` and `ref_pad_base`)
and its shared LiteRT/NCNN manifest are tracked separately in
[issue #31](https://github.com/edra-unb-fga/workspace-template/issues/31).

## CI and reproducibility

On merged `main` (`8eeca7afcc599cc41848593202cff70edeecc724`, [PR #56](https://github.com/edra-unb-fga/workspace-template/pull/56) / [issue #24](https://github.com/edra-unb-fga/workspace-template/issues/24)), all split-container hosted CI checks and the manual scenario matrix passed on `ubuntu-24.04` and native `ubuntu-24.04-arm` (`gateway_mode_ipv4: isolated`):

- **PR #56 final CI [Run 50406944327](https://github.com/edra-unb-fga/workspace-template/actions/runs/50406944327)** (`43d62da`, `5/5` passed): `desktop-build` (`9m 17s`), `arm64` (`3m 58s`: `17/17` C++ gtests, `96` `-m core`), `desktop-core` (`10m 36s`: `17/17` C++ gtests, `96` `-m core`, `44` `-m sim`, `55` `-m repo` = `195/195` split pytests, `x500_down` `status=4`), `desktop-missions` (`11m 58s`: `downstream_example`, `mission_route`), and `desktop-aruco` (`11m 07s`: `mission_multi_flight`, calibrated `aruco_inspection --camera-resolution 360p`).
- **Push-to-`main` CI [Run 50431945930](https://github.com/edra-unb-fga/workspace-template/actions/runs/50431945930)** (`8eeca7a`, `5/5` passed): `desktop-build` (`51m 21s`, cold `main` split cache), `arm64` (`13m 25s`), `desktop-core` (`12m 57s`), `desktop-missions` (`10m 35s`), and `desktop-aruco` (`12m 08s`).
- **Manual `matrix.yaml` [Run 50439963529](https://github.com/edra-unb-fga/workspace-template/actions/runs/50439963529)** (`8eeca7a`, `13m 50s` job duration): `x500`, `x500_front` (`6.0 fps`), `x500_down` (`5.2 fps`), and `x500_depth` (`4.1 fps`) all confirmed `status=4: landed and disarmed confirmed`, and `x500` failsafe confirmed `PX4 heartbeat loss observed nav_state=18; landed=True, armed=False, adapter_released=True`.

Historically, on PR #52 ([Run 50179050312](https://github.com/edra-unb-fga/workspace-template/actions/runs/50179050312), `0db6f64`, `63m11s` total across cold Ubuntu 26.04 / Lyrical / Jetty / PX4 v1.18 caches), all five CI jobs passed: `arm64` (`19m11s`: native `ubuntu-24.04-arm` companion build, `12/12` C++ executor tests, and `ai-edge-litert` / `ncnn` / `cv_bridge` inference smoke), `desktop-build` (`52m02s`), `desktop-core` (`8m15s`: `12/12` C++ tests, `99 passed in 5.86s`, `x500_down` `status=4`), `desktop-missions` (`10m52s`: `downstream_example` and `mission_route`), and `desktop-aruco` (`11m05s`: `mission_multi_flight` and calibrated `aruco_inspection` `status=4`). Temporary CI `load: true` instrumentation (`0db6f64`) was reverted back to steady-state `load: false` (`2ce1b91`). Steady-state [Run 50189792674](https://github.com/edra-unb-fga/workspace-template/actions/runs/50189792674) on `9cd6ae1` passed `arm64`, `desktop-build`, `desktop-missions`, and `desktop-aruco` (`4/5`), while `desktop-core` surfaced a slow-RTF (`~0.29`) blink-out between PX4's 1 Hz sim-time `vehicle_land_detected` topic and `FlightAdapter.safe()`'s previous `3.0s` wall-clock cutoff; aligning `LANDED_MAX_AGE_S = 8.0` (`landed_fresh()`) fixes that race and was re-verified locally on `sha256:2731a785e0cbe392d4aaf6bf17f72c44f2e8e09a84028acb243d59e407464b36` (`src/` runtime) and `sha256:830d73b29ef04cfdbf964d31728878b548ba5fa72d41d5cddf563ef9c5bd5afc` (with duplicate-free `tests/test_adapter_ros.py`). Current Lyrical/PX4 v1.18 migration review and check status are tracked in [PR #52](https://github.com/edra-unb-fga/workspace-template/pull/52) (alongside historical Jazzy qualification in [PR #46](https://github.com/edra-unb-fga/workspace-template/pull/46)).

[Run 36918430021](https://github.com/edra-unb-fga/workspace-template/actions/runs/36918430021)
passed desktop build/tests, default flight/camera, downstream/route/multi-flight,
calibrated ArUco and native ARM64 build at `9f6b32a`. Its headless 360p ArUco evaluator
matched 98 poses, position error p95 0.03495 m, orientation p95 8.20 degrees, no
unmatched poses or evaluator errors. This checks the software-rendered hosted path,
not a GPU GUI. The [next run](https://github.com/edra-unb-fga/workspace-template/actions/runs/36921876000)
at `e0c3153` passed its build, 44 tests, default flight and native ARM64 build,
but the downstream mission reported failure after its tree succeeded. A local
regression reproduced the stale-Land completion boundary; `22cd03c` fixes it and
adds completion diagnostics. The [current run](https://github.com/edra-unb-fga/workspace-template/actions/runs/36927010601)
passed the desktop build, 45 tests, default flight/camera, selectable mission and
calibrated ArUco gates, plus the native ARM64 companion build at `22cd03c`.
Its 360p evaluator matched 177 poses, with position error p95 0.04085 m, orientation
p95 9.23 degrees and no unmatched poses or errors. This qualifies the fix on the
software-rendered hosted path; GPU GUI checks remain local.
A prior image import ran out of disposable-runner disk; the checked-in hosted-only
SDK cleanup and Buildx cache path subsequently passed.

Local evidence was retained under `artifacts/` alongside controlled graphics measurements
committed under [benchmarks](performance.md#controlled-comparison-2026-10-01).
Source-mounted incremental colcon build/run and clean downstream-plugin execution
were both qualified. Documentation and Compose changes do not rebuild the
unchanged PX4/Agent/message layers.

These are local image IDs, not published GHCR manifest digests. Review and current
merge/check status are tracked in [PR #46](https://github.com/edra-unb-fga/workspace-template/pull/46).
This qualification did not publish a new release or registry image. Fresh consumption of the older
private release remains pending separate Docker GHCR authentication (#11); GitHub
repository access works. AMD/NVIDIA GUI hardware, Pi camera/real flight and GPU
inference remain unvalidated. Later deployment/vision work is listed in the
[roadmap](roadmap.md). [Earlier qualification records](verification-history.md)
preserve the historical images, failed/throwaway trials and their limits.
