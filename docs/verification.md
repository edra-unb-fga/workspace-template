# Verification and evidence

Latest local status (2026-10-08): the OpenCV 5 / NumPy 2 implementation passed the four-vehicle headless flight/camera matrix, selectable missions, repeated multi-flight execution, cancellation, Offboard-loss recovery and bounded full restart. The expanded suite has 45 passing tests. The [GUI follow-up](gui-audit.md#completed-audit-2026-10-08) ran all 13 named scenarios plus three world/profile variants, repeated the default headless gate and demonstrated Offboard loss graphically. The sections below record image identities and remaining checks. CI provenance is recorded below; hosted checks do not qualify GPU GUI or hardware operation.

PR checks build the desktop image, run scenario/bridge/frame unit tests, run one default headless flight and camera probe, and build the ROS companion image on a native ARM64 runner. The weekly/manual matrix repeats the flight on all four vehicles. The separate Offboard-loss test takes off, pauses the adapter process, and checks that PX4 leaves Offboard, lands, and disarms under `COM_OF_LOSS_T=1` and `COM_OBL_RC_ACT=4`.

Pass criteria: PX4 action servers accept a ready mission, the tree returns success, PX4 reports landed and disarmed, the configured Gazebo world appears in actual topics, and each expected camera produces nonempty Image/CameraInfo frames with valid dimensions, focal length, frame ID, and advancing timestamps. The base model expects no camera. `tools/demo verify` applies the same checks locally.

Record elapsed mission time, `docker stats --no-stream`, camera frame counts/rate, and Gazebo `/world/<name>/stats` real-time factor when comparing variants or container layouts. There is no performance threshold until a baseline is measured. Keep logs and image digests with each result. A successful source build alone does not establish flight or camera correctness.

## Current clean-image qualification (2026-10-01)

Source `22cd03c` built desktop image
`sha256:7faf786fb222149216982e269d886556847d4e0a609cd51a36352feee17fb60c`.
It passed 45 tests and the default unmounted headless flight/camera gate:
579 RGB frames / 894 CameraInfo messages, no probe errors, mission success and
fresh landed/disarmed confirmation. The active Python vision stack is OpenCV 5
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

Subsequent changes centered the RViz view, normalized optional YOLO box sizes,
kept the BT transition publisher available between executions and required fresh
landed telemetry before a Land action succeeds. The last two changes passed the
new clean-image runtime gates below. Camera mappings, transforms and stock models
are unchanged. Camera probes check their actual dimensions, calibration,
frame IDs and advancing timestamps; topic names alone do not qualify a camera.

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

## Optional CPU inference

The warmed 320/640 observation and separate successful flights are archived in
[camera/perception](camera.md#warmed-cpu-processing-observation), with raw resource
samples and actual array headers. All model results in that scene were empty;
recognition accuracy is not inferred. The added deterministic consumer tests cover
nonempty ROS boxes in original pixels, preserved headers, latest-frame replacement
and stale input/result suppression. They found integer box sizes could abort the
native ROS serializer; `e0c3153` explicitly normalizes sizes to floats.
The final derived image
`sha256:302675f28ad03daedb60ba73655753f7459d3d71ac981b53f12c3640f1eda50b`
at `22cd03c` passed both clean headless 360p camera/inference cases and separate
successful hover/landing missions. The 30-wall-second functional probes, after fresh readiness and a camera check,
received 896 arrays at input 320 and 592 at 640, with no errors. These final gates
verify function after numeric normalization and the fresh-Land completion fix; use the separately warmed earlier
samples for performance comparisons.

## CI and reproducibility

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

Local evidence is retained in `artifacts/final-qualification`,
`artifacts/final-rviz-qualification`, `artifacts/final-view`,
`artifacts/restart-qualification`, `artifacts/camera-boundary`, and
`artifacts/yolo-contract-final`, `artifacts/persistent-transitions`, and
`artifacts/landing-freshness`. Controlled graphics measurements and provenance
are committed under [benchmarks](performance.md#controlled-comparison-2026-10-01).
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
