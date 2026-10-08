# Replay the graphical reference examples

Run these commands from the repository root on a Linux X11 desktop with Docker,
Compose and `xauth`. All ROS/PX4/Gazebo execution stays in containers. See the
[Compose walkthrough](walkthrough.md) for host checks and [graphics](graphics.md)
for Intel/AMD, software or NVIDIA setup.

## Start, inspect, fly and repeat

```bash
tools/demo build                         # cached clean build; no registry pull required
# Start without flying; --restart replaces any previous reference session.
tools/demo gui x500_down --restart
# Replace x500_down with a scenario from the table below.
# World alternative: append --world aruco or --world benchmark_yard.
# Graphics alternative: append --profile fast or --max-rtf 0.5.
# Intel/AMD rendering is automatic; --dri requires it, --software disables it.
tools/demo verify                        # waits for startup, flies, checks actual camera frames
# After confirmed landing:
tools/demo mission                       # another explicit mission, with a fresh execution origin
tools/demo down                          # stop Gazebo, PX4, Agent and ROS together
```

`gui` opens Gazebo and RViz but does not arm. `verify` starts the selected mission
and a 30-wall-second camera probe, checks the world/vehicle and confirms landing.
`mission` flies without the camera probe. Success prints
`mission status=4: landed and disarmed confirmed`. Do not start a second mission
while the first is active. To switch scenarios, use another `gui ... --restart`;
this retains old logs, attempts bounded cancellation and resets the whole simulator.

The RViz image panel shows the actual camera stream. Its 3D panel uses `base_link`,
so it shows aircraft-relative TF and, for ArUco scenarios, estimated target geometry.
The default flight examples have no perception node and should not show a green
ArUco target. A landed downward camera can look uniform because of its near clip;
inspect it during takeoff. Gazebo's entity tree identifies the world/model/assets.
Native GPU viewports may be omitted by X11 `xwd`; use the desktop compositor's
window screenshot facility for visual evidence.

## Select an example

Use each row's startup arguments in `tools/demo gui <arguments> --restart`, then
run `tools/demo verify`. The optional YOLO image needs the separate step below.

| Startup arguments | What to inspect |
|---|---|
| `x500_down` | Default waypoint; downward RGB; lands at the waypoint |
| `x500_front` | Same task with front RGB |
| `x500_depth` | Front RGB plus real depth and depth CameraInfo; RGB/depth are not pixel-aligned |
| `x500` | Camera-free vehicle; no image is expected |
| `mission_route` | Two waypoints, second at 3 m above captured origin, return and land at start |
| `mission_hover` | Takeoff, 8 simulated seconds of inspection hover, land at start |
| `mission_multi_flight` | Land/rearm/takeoff within one execution and one captured origin |
| `downstream_example` | Package-local BT plugin plus its own hover tree/configuration |
| `aruco_inspection` | Downward calibrated target observations and an ID 8 distractor |
| `aruco_front_inspection` | Front view at nonzero spawn, target/distractor and green body-relative pose |
| `x500_down --world default` | Pinned upstream PX4 world with the regular waypoint mission |
| `x500_down --world aruco` | Clearly renamed derivative world with the regular waypoint mission |
| `x500_down --world benchmark_yard --profile fast` | Yard walls, helipad and parked models; 360p/shadows off |
| `benchmark` | Stock-quality yard with a **200 simulated second** hover, followed by landing |

The long `benchmark` mission is deliberate. The separate benchmark harness measures
only a bounded portion of it and then cancels into confirmed landing. For a shorter
ordinary yard flight, select `x500_down --world benchmark_yard` instead. At 0.25x,
200 simulated seconds alone take 800 wall seconds, exceeding this scenario’s
600-second mission watchdog. Use the bounded benchmark harness or deliberately
adjust scenario deadlines before attempting that full slow-clock hover. The
[performance guide](performance.md) explains repeat trials and their tradeoffs.

## Check perception during flight

After starting an ArUco scenario and allowing Gazebo/PX4 to become ready:

```bash
tools/demo aruco --seconds 60 &           # actual paired optical/body poses and diagnostics
aruco_probe_pid=$!
tools/demo verify
wait "$aruco_probe_pid"
# Repeat with aruco_front_inspection to inspect the other camera mounting.
```

This is pose transport and rejection behavior, not world localization or
vision-directed flight. See [camera/perception](camera.md) for accuracy fixtures,
calibration, stale-target handling and a separate ground-truth evaluator.

For optional CPU YOLO:

```bash
tools/demo down
tools/demo build-yolo                     # derived image; pinned weights downloaded at build time
REFERENCE_IMAGE=reference-starter:yolo tools/demo gui yolo_320
# Replace yolo_320 with yolo_640 to compare inference input sizes.
# Sensor resolution is independent: optionally append --camera-resolution 360p.
tools/demo yolo --seconds 60 &
yolo_probe_pid=$!
tools/demo verify
wait "$yolo_probe_pid"
tools/demo down
```

The current RViz view shows the camera, not a detection-box overlay. The typed
`Detection2DArray` topic and diagnostics are the implemented output. Empty arrays
are valid; this scene does not qualify pretrained detection accuracy. Detections
never steer flight, and DRI acceleration for Gazebo is not GPU inference.

## Other checks

From the host terminal, with a session running:

```bash
tools/demo test                          # unit/ROS contract regressions in an isolated ROS domain
tools/demo camera --seconds 10           # actual images/calibration; includes depth where selected
tools/demo measure                       # one resource/RTF snapshot, not a controlled benchmark
tools/demo mission --cancel              # cancel an active tree; its client reports recovery outcome
tools/demo logs                          # Ctrl-C stops following logs, not the container
tools/demo shell                         # opens a container shell for ROS graph/topic inspection
```

Inside that container shell, inspect `ros2 node list`, `ros2 action list -t`,
`ros2 topic echo /mission/transitions` or the latest lifecycle with
`ros2 topic echo --once /mission/state --qos-durability transient_local`.
A cancelled mission normally exits its client with status 5 / shell exit 1;
check the detail for confirmed landing rather than treating cancellation as success.

For the default headless gate, first stop the GUI, then use
`tools/demo up x500_down`, `tools/demo verify`, and `tools/demo down`.
`tools/demo failsafe` deliberately pauses the adapter to test PX4's configured
Offboard-loss response; run it in a separate fresh default session with no
concurrent mission. A full controlled resource comparison uses
`tools/demo benchmark`; it takes three warm/measured trials by default and should
run without other builds/simulators. [Verification](verification.md) records the
qualified images and distinguishes these checks from unvalidated hardware paths.


## Graphical inspection evidence

The 2026-10-08 Intel desktop audit used the clean core/optional images recorded in
[verification](verification.md). Native compositor captures show actual GPU
viewports and camera pixels. These images are runtime evidence, not mockups.

![Downward camera with target/distractor and body-relative pose](images/aruco-down-gui-2026-10-08.png)

![Front camera at nonzero spawn and body-relative target pose](images/aruco-front-gui-2026-10-08.png)

![Fast-profile benchmark yard during flight](images/yard-gui-2026-10-08.png)


## Completed audit, 2026-10-08

All 13 named scenarios and three extra world/profile variants completed GUI
flight, confirmed landing and their expected actual camera streams. Base x500
correctly had no camera. The unit suite passed 45 tests. A separate default
headless gate received 548 RGB frames / 904 CameraInfo messages and landed.
The separate GUI heartbeat-loss test entered PX4 AUTO_LAND (`nav_state=18`),
landed, disarmed and released adapter ownership.

The 60-wall-second ArUco probes received 204 paired poses downward and 399 front,
with no errors. The CPU YOLO probes received 693 arrays at input 320 and 522 at
640, with no errors. These startup-inclusive stock-resolution GUI observations
are functional checks; they cannot be compared directly with the warmed 360p
headless throughput benchmark or used as recognition accuracy.

[Machine-readable results](evidence/gui-2026-10-08.json) record each case, exact
image/application source and verification counts. Full local logs remain in
`artifacts/gui-audit-2026-10-08/`. The audit checkout was `4e96b67` with only the
new documentation/workflow edits; runtime images have application source
`22cd03c`. No application implementation was changed in this GUI follow-up.
