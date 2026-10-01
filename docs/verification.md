# Verification and evidence

Latest local status (2026-09-29): Docker Compose GUI and default headless flights passed on the Intel `/dev/dri` desktop; the separate [CI run](https://github.com/edra-unb-fga/workspace-template/actions/runs/36523483181) passed its clean desktop Compose flight and ARM64 build. The AMD Mesa and NVIDIA profiles are configuration-validated but have no hardware run yet. The dated sections below retain the image IDs and observations for each check.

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

The test host still had Docker Engine but no Compose plugin. Using `reference-starter:local` (`sha256:dbfe0021dc4b7b2340eb0abadef8e0b5a0ecd73db0153fdfdd7803ec3db4029b`) with the Compose GUI profile's X11 mounts and environment, Gazebo logged `Starting gz gui`, X11 listed a `Gazebo Sim` window and an `rviz2` window, and both processes stayed alive. A ten-second ROS probe received 68 RGB images and 155 camera-info messages with `errors=[]`; the explicit waypoint tree returned `mission status: SUCCESS`. The image's 14 unit tests passed. A separate default headless verification on the same image passed the project-world, flight, landing, and camera checks, with 287 RGB images and 442 camera-info messages. Mesa printed DRI/`iris` warnings, and later visual inspection found RViz was not painting correctly in that mode. The current [Docker-only walkthrough](docker-only-walkthrough.md) adds the tested render-device option.

## Graphics and speed investigation: 2026-09-29

The [performance guide](performance.md) records the warm-run RTF, CPU, and RAM comparison for GUI without `/dev/dri`, GUI with `/dev/dri`, and GPU-backed GUI capped to 0.5×. With `/dev/dri`, Gazebo rendered its project marker and RViz painted its panels; the ROS image publisher and RViz subscriber both used best-effort QoS. A saved airborne frame at approximately 1 m altitude showed the marker, while several landed frames were uniformly colored because of the stock camera near clip. These observations distinguish camera transport from meaningful image content and explain why the earlier window/process check was insufficient.

The rebuilt local image `sha256:6f4db81b31f7478ab58ecf34f068fa9360d67e86d0cfb66fb252832c0208ce05` passed 15 unit tests. In a `/dev/dri` GUI run with `--max-rtf 0.5`, the entrypoint reported the applied cap, Gazebo stats stayed around 0.5×, and the world, waypoint mission, landing, and camera verification passed with 191 RGB images and 455 camera-info messages. The default headless scenario without a cap passed the same verification with 640 RGB images and 880 camera-info messages. In a separate capped run, interrupting the adapter heartbeat led to `nav_state=14, landed=True, armed=False`.

After excluding documentation from the Docker build context, the final image was `sha256:3655a5613313ee3058e48c87d0705b163f499a4876e42478b67c42033097a2b1`. It passed 15 unit tests. A headless `x500_down` run at the supported lower cap of 0.25× showed Gazebo stats near 0.250, received 138 RGB images and 227 camera-info messages with no probe errors, and completed the waypoint mission and landing. The final default headless run also passed, with 579 RGB images and 903 camera-info messages and no probe errors. These runs used direct Docker commands before Compose was installed on this host. NVIDIA graphics remain unverified.

The [manual CI run on `docs/gui-walkthrough`](https://github.com/edra-unb-fga/workspace-template/actions/runs/36523483181) later completed successfully: the desktop clean build, 15 unit tests, Compose default headless flight/camera check, and native ARM64 companion build all passed. This validates the Compose headless path on a GitHub runner; it does not validate a graphical session or the NVIDIA profile.

## Local Compose check: 2026-09-29

The Linux Mint 22.3 test host had Docker Engine 29.1.3 but no Compose plugin. Installing the checksum-verified official Compose v5.5.0 binary in the user's Docker CLI plugin directory made `docker compose version` work. The Ubuntu/Mint package `docker-compose-v2` was available, but package installation required a sudo password; the per-user path avoided a system package change. Compose warned that Buildx was absent and used Docker's classic builder; `tools/demo build` completed with the pinned PX4 layers cached. The built image ID was `sha256:1e84ef5c4281b9358333e1af796cce2c7a2deccfee50159bd816d525e371dee2`.

The real `tools/demo gui x500_down --dri --max-rtf 0.5` command opened Gazebo Sim and RViz X11 windows, applied the cap, and bridged actual stock-camera topics. The GUI session passed 15 unit tests and `tools/demo verify`: waypoint mission and landing succeeded; the camera probe received 277 RGB images and 452 camera-info messages with `errors=[]`. One `tools/demo measure` snapshot reported 361.87% Docker CPU and 1.752 GiB memory, and adjacent Gazebo stats stayed near 0.500 RTF. After shutdown, `tools/demo up x500_down --dri` and `tools/demo verify` passed the default headless world, mission, landing, and camera checks with 694 RGB images and 904 camera-info messages. The AMD and NVIDIA graphics profiles remain unverified on hardware.
