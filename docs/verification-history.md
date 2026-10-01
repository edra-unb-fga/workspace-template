# Qualification history

These records describe earlier images and exploratory checks. Use
[current verification](verification.md) for the implementation branch's status;
old image IDs, unit counts and unverified paths do not describe the current image.

## Local snapshot: 2026-09-26

On one Linux x86-64 desktop (Intel i7-13700T, 24 logical CPUs, 14.87 GiB visible to Docker), the single-container checks completed as follows. Each camera probe checked actual frame contents, frame ID, calibration, and advancing timestamps; counts vary with load.

| Scenario | Mission and landing | Observed 30-second camera probe |
| --- | --- | --- |
| `x500` | Passed | No camera expected or observed |
| `x500_front` | Passed | 163 RGB frames, 276 camera-info messages |
| `x500_down` | Passed | 223 RGB frames, 445 camera-info messages |
| `x500_depth` | Passed | 123 RGB, 290 camera-info, 189 depth frames |

The separate heartbeat-loss run entered PX4's landing response and reached `landed=True, armed=False` while the adapter was paused. The final unmounted desktop image passed 12 unit tests and the default flight/camera check. One post-mission resource sample was 517.97% Docker CPU and 912.3 MiB memory; adjacent Gazebo real-time-factor samples were 0.126 and 0.165. These are observations from this host, not acceptance thresholds. The local test used direct Docker commands because this host does not have the Compose plugin; the GitHub workflow exercises the Compose entrypoint.

## Shared-clock regression: 2026-09-26

The later shared-clock image passed 14 unit tests and all four missions. The base x500 had no camera. The front camera yielded 344 RGB and 528 camera-info messages; the depth model yielded 256 RGB, 470 camera-info, and 313 depth messages. The default downward model also passed with a two-CPU Docker limit, yielding 61 RGB and 136 camera-info messages in the 30-second wall-clock probe. Its mission completed despite slow simulation, after a prior two-second status freshness rule had caused an unnecessary Land request. The separate heartbeat-loss test again ended `landed=True, armed=False`. PX4 reported `UXRCE_DDS_SYNCT=0`, and the ROS adapter reported `use_sim_time=true`.

In the optional X11 GUI profile, Gazebo's GUI process and RViz remained running, and a ten-second camera probe observed 101 RGB and 179 camera-info messages. Mesa reported a driver warning on this host; visual rendering quality was not inspected. Raspberry Pi camera operation and real flight remain unverified.

## GUI walkthrough check: 2026-09-28

The test host still had Docker Engine but no Compose plugin. Using `reference-starter:local` (`sha256:dbfe0021dc4b7b2340eb0abadef8e0b5a0ecd73db0153fdfdd7803ec3db4029b`) with the Compose GUI profile's X11 mounts and environment, Gazebo logged `Starting gz gui`, X11 listed a `Gazebo Sim` window and an `rviz2` window, and both processes stayed alive. A ten-second ROS probe received 68 RGB images and 155 camera-info messages with `errors=[]`; the explicit waypoint tree returned `mission status: SUCCESS`. The image's 14 unit tests passed. A separate default headless verification on the same image passed the project-world, flight, landing, and camera checks, with 287 RGB images and 442 camera-info messages. Mesa printed DRI/`iris` warnings, and later visual inspection found RViz was not painting correctly in that mode. The current [Docker-only walkthrough](docker-only-walkthrough.md) adds the tested render-device option.

## Graphics and speed investigation: 2026-09-29

The [performance guide](performance.md) records the warm-run RTF, CPU, and RAM comparison for GUI without `/dev/dri`, GUI with `/dev/dri`, and GPU-backed GUI capped to 0.5×. With `/dev/dri`, Gazebo rendered its project marker and RViz painted its panels; the ROS image publisher and RViz subscriber both used best-effort QoS. A saved airborne frame at approximately 1 m altitude showed the marker, while several landed frames were uniformly colored because of the stock camera near clip. These observations distinguish camera transport from meaningful image content and explain why the earlier window/process check was insufficient.

The rebuilt local image `sha256:6f4db81b31f7478ab58ecf34f068fa9360d67e86d0cfb66fb252832c0208ce05` passed 15 unit tests. In a `/dev/dri` GUI run with `--max-rtf 0.5`, the entrypoint reported the applied cap, Gazebo stats stayed around 0.5×, and the world, waypoint mission, landing, and camera verification passed with 191 RGB images and 455 camera-info messages. The default headless scenario without a cap passed the same verification with 640 RGB images and 880 camera-info messages. In a separate capped run, interrupting the adapter heartbeat led to `nav_state=14, landed=True, armed=False`.

After excluding documentation from the Docker build context, the final image was `sha256:3655a5613313ee3058e48c87d0705b163f499a4876e42478b67c42033097a2b1`. It passed 15 unit tests. A headless `x500_down` run at the supported lower cap of 0.25× showed Gazebo stats near 0.250, received 138 RGB images and 227 camera-info messages with no probe errors, and completed the waypoint mission and landing. The final default headless run also passed, with 579 RGB images and 903 camera-info messages and no probe errors. These runs used direct Docker commands before Compose was installed on this host. NVIDIA graphics remain unverified.

The [manual CI run on `docs/gui-walkthrough`](https://github.com/edra-unb-fga/workspace-template/actions/runs/36523483181) later completed successfully: the desktop clean build, 15 unit tests, Compose default headless flight/camera check, and native ARM64 companion build all passed. This validates the Compose headless path on a GitHub runner; it does not validate a graphical session or the NVIDIA profile.

## Local Compose check: 2026-09-29

The Linux Mint 22.3 test host had Docker Engine 29.1.3 but no Compose plugin. Installing the checksum-verified official Compose v5.5.0 binary in the user's Docker CLI plugin directory made `docker compose version` work. The Ubuntu/Mint package `docker-compose-v2` was available, but package installation required a sudo password; the per-user path avoided a system package change. Compose warned that Buildx was absent and used Docker's classic builder; `tools/demo build` completed with the pinned PX4 layers cached. The built image ID was `sha256:1e84ef5c4281b9358333e1af796cce2c7a2deccfee50159bd816d525e371dee2`.

The real `tools/demo gui x500_down --dri --max-rtf 0.5` command opened Gazebo Sim and RViz X11 windows, applied the cap, and bridged actual stock-camera topics. The GUI session passed 15 unit tests and `tools/demo verify`: waypoint mission and landing succeeded; the camera probe received 277 RGB images and 452 camera-info messages with `errors=[]`. One `tools/demo measure` snapshot reported 361.87% Docker CPU and 1.752 GiB memory, and adjacent Gazebo stats stayed near 0.500 RTF. After shutdown, `tools/demo up x500_down --dri` and `tools/demo verify` passed the default headless world, mission, landing, and camera checks with 694 RGB images and 904 camera-info messages. The AMD and NVIDIA graphics profiles remain unverified on hardware.

## Vision and execution qualification: 2026-10-01

The clean desktop image `sha256:bdb0cbd0f629284e20248d1f9d901c28d71d3ae98c1e626c90eac349eda37c2f` passed 31 unit tests and `pip check` reported no broken requirements. Its active Python stack is OpenCV 5.0.0 / NumPy 2.5.3 with source-built native OpenCV 5 and a rebuilt, patched Jazzy cv_bridge. Color conversion, lossless PNG and float-depth round trips passed. Pytest 9 and setuptools 84 were tried; the concrete ROS/colcon incompatibilities and retained versions are recorded in [dependencies](dependencies.md).

The clean headless four-vehicle matrix passed world loading, mission success and landed/disarmed confirmation. Downward RGB produced 565 images and 905 CameraInfo messages; front RGB produced 459/905; depth produced 382 RGB, 903 CameraInfo and 512 depth images. All camera probes reported no errors and the canonical optical frame. Base x500 exposed no camera. These counts are verification observations, not a controlled performance comparison.

The isolated heartbeat-loss test observed PX4 leave Offboard and reach landed/disarmed, then confirmed adapter execution release after resuming it. The multi-flight tree completed two takeoff/landing segments and a second whole execution without restarting. An overlapping mission was rejected; airborne cancellation returned ROS status 5 with landed/disarmed confirmed. The steady-clock safety timers also passed the paused-simulation unit regression.

In a source-mounted ArUco hover, 198 paired optical/body observations were received. A separate timestamp-matched evaluation aligned 196 poses with Gazebo truth: position error p95 0.0211 m, orientation error p95 6.53 degrees, zero unmatched observations. This qualified the corrected base-link extrinsics for the downward fixture. The later front fixture is recorded below. Other sensor mounting transforms are audited from pinned SDF; equivalent pose-accuracy fixtures for depth/hardware cameras and world-frame flight remain unvalidated.

The isolated CPU environment uses the same OpenCV 5/NumPy 2 majors and hash-pinned current stable inference dependencies. Source-overlay probes delivered 307 messages in 20 seconds for input 320 and 375 in 40 seconds for input 640; both missions landed successfully. Startup was included in the latter window, so these are functional checks rather than a fair speed comparison. The clean optional image `sha256:e944192fe76abd9eac5ce2720b9cf9b86ed4978c4e07a1ea81aab8f0c536b3c1`, without a source overlay, delivered 533 messages in 40 seconds at input 320 and completed its hover/landing mission. Detection accuracy on Gazebo objects is not claimed.

These are local image IDs, not published GHCR manifest digests. No release or PR was created. A [clean desktop and native ARM64 CI run](https://github.com/edra-unb-fga/workspace-template/actions/runs/36898418199) passed on the OpenCV 5 / NumPy 2 implementation and downstream mission example. The [expanded workflow](https://github.com/edra-unb-fga/workspace-template/actions/runs/36901660347) completed its native ARM64 build and desktop compilation, but failed while importing the desktop image because the disposable runner ran out of disk. A hosted-runner SDK cleanup was added in `1a3cdf0`; [the corrected run](https://github.com/edra-unb-fga/workspace-template/actions/runs/36909285215) passed both desktop and native ARM64, including the expanded mission and fiducial runtime gates. The subsequent integrated qualification is recorded below; the expanded CI result is tracked separately from local checks. The repeatable graphics/world measurements are recorded separately in [performance](performance.md).

### Marker fixture follow-up

Source commit `9f7da8f` adds a front-camera fixture at nonzero spawn `(1,-2,0)`,
with the target at `(1,2,0.001)` and a distinct ID 8 distractor. Gazebo model-pose
queries confirmed the configured world positions. The front hover produced 377
matched observations: position error p95 0.109 m (maximum 0.249 m), orientation
error p95 1.24 degrees, no unmatched observations and confirmed landing.
The downward fixture with the same target/distractor identities matched 220 poses,
position p95 0.0215 m and orientation p95 6.98 degrees, with no unmatched poses.
Its diagnostics reported visible IDs `[7,8]`; only target ID 7 appeared in observations.
The source-mounted fixture suite passed 38 unit tests before integration with the
benchmark launcher regressions. These are source-overlay checks, pending final
clean-image qualification.

The initial front layout placed the marker east while the adapter held north-facing
NED yaw and produced no observations. After correcting placement, the first distractor
rendered the target texture through a basename collision. Unique generated texture
names fixed the scene; a duplicate-identity regression now rejects competing target
poses. Generated-file tests alone were insufficient to detect that rendering failure.


### Integrated clean-image and restart qualification

Source `8fe95fe`, image
`sha256:bf7dc9779d7c6674a6f1088a8ab288ff74a3768828e3d3641adc8f914177d151`,
passed 40 tests and all four headless flight/camera cases. Actual 30-wall-second
counts were downward 619 RGB / 905 CameraInfo, front 580 / 904, and depth
493 RGB / 902 RGB CameraInfo / 565 depth / 899 depth CameraInfo. Base x500
correctly had no camera. Every mission confirmed landing and disarming.

The failsafe harness initially reserved flight before the adapter's public readiness
had arrived. That trial failed before takeoff; it is not a failed Offboard recovery.
Commit `ec0b4a2` waits for fresh `/flight/state.ready`. Its clean image
`sha256:c29a2cffe4dbd8487fbbb09a614dfb88774c0428d4caf14fb1ca7445475be844`
passed the 40 tests, default flight/camera gate, route, downstream plugin and two
whole multi-flight executions. The corrected heartbeat-loss run observed PX4
`nav_state=18` (AUTO_LAND), then `landed=True`, `armed=False`; adapter ownership
was released after resuming it. An independent route-height observer measured
2.949 m above its initial ground for the second waypoint's 3 m target.

That image also passed the clean GUI fast-profile yard flight/camera check.
Restart tests preserved the running container/configuration after invalid input,
accepted active cancellation while switching clean→development and development→clean
source roots, and recreated a SIGSTOP-stalled mission process within seven wall
seconds despite unavailable cancellation. The three recreation times were 4–7
seconds, followed by fresh readiness. Preserved logs live under
`artifacts/restart-qualification`; these timings are host observations, not startup
service guarantees. The source-mounted incremental build succeeded in the same checkout.

The expanded ROS-node tests also exercise deadline expiry, recovery-unconfirmed
flight rejection and estimator-reset recovery. Tests use an isolated ROS domain;
fake telemetry never enters the real simulation. The suite passed 42 tests before
the final clean-image check. `artifacts/final-qualification` retains runtime logs,
image identities and route measurements; graphics/camera trace results are in
[performance](performance.md).


### Completion and ROS message regressions

Clean CI at `e0c3153` passed 44 tests, the default flight/camera gate and native
ARM64 compilation, but its downstream mission reported status 6 after all tree
actions succeeded. The tree took approximately 103 wall seconds, below its
300-second mission deadline. A local ROS-node regression reproduced the boundary:
Land accepted old landed telemetry while execution completion required freshness.
The red test failed at that boundary; `22cd03c` makes Land use the existing fresh
safety predicate and the expanded 45-test suite passed. Completion warnings now
identify service availability, timeout or unsafe confirmation separately. The
current CI outcome is recorded in [verification](verification.md).

A deterministic optional-YOLO consumer test supplied integer box widths/heights.
The native ROS serializer aborted instead of coercing those fields. Commit
`e0c3153` converts dimensions to floats, and both actual optional inference
configurations subsequently published valid arrays. Model results in the
benchmark scene were empty; nonempty serialization is qualified by the
deterministic ROS consumer rather than claimed as recognition accuracy.

An initial 45-second rosbag captured 13 transitions while an independent observer
saw 15. Keeping the transition publisher alive from executor startup (`b2f91a3`)
allowed a recorder discovered before execution to capture all 15. Volatile
transitions still do not offer replay to late subscribers.
