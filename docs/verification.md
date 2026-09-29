# Verification and evidence

PR checks build the desktop image, run scenario/bridge/frame unit tests, run one default headless flight and camera probe, and build the ROS companion image on a native ARM64 runner. The weekly/manual matrix repeats the flight on all four vehicles. The separate Offboard-loss test takes off, pauses the adapter process, and checks that PX4 leaves Offboard, lands, and disarms under `COM_OF_LOSS_T=1` and `COM_OBL_RC_ACT=4`.

Pass criteria: PX4 action servers accept a ready mission, the tree returns success, PX4 reports landed and disarmed, the configured Gazebo world appears in actual topics, and each expected camera produces nonempty Image/CameraInfo frames with valid dimensions, focal length, frame ID, and advancing timestamps. The base model expects no camera. `tools/demo verify` applies the same checks locally.

Record elapsed mission time, `docker stats --no-stream`, camera frame counts/rate, and Gazebo `/world/<name>/stats` real-time factor when comparing variants or container layouts. There is no performance threshold until a baseline is measured. Keep logs and image digests with each result. A successful source build alone does not establish flight or camera correctness.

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

The test host still had Docker Engine but no Compose plugin. Using `edra-reference:local` (`sha256:dbfe0021dc4b7b2340eb0abadef8e0b5a0ecd73db0153fdfdd7803ec3db4029b`) with the Compose GUI profile's X11 mounts and environment, Gazebo logged `Starting gz gui`, X11 listed a `Gazebo Sim` window and an `rviz2` window, and both processes stayed alive. A ten-second ROS probe received 68 RGB images and 155 camera-info messages with `errors=[]`; the explicit waypoint tree returned `mission status: SUCCESS`. The image's 14 unit tests passed. A separate default headless verification on the same image passed the project-world, flight, landing, and camera checks, with 287 RGB images and 442 camera-info messages. Mesa printed DRI/`iris` warnings, so window appearance and visual quality still need a human check. The exact Docker-only commands are in the [walkthrough](walkthrough.md#docker-only-gui-on-a-host-without-compose).
