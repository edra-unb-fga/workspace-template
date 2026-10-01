# Simulation speed and local benchmark

## What the controls mean

`tools/demo gui x500_down --dri --max-rtf 0.5` requests an upper target of roughly 0.5 simulated seconds per wall second. The launcher validates 0.25–1.0 and asks Gazebo's `/world/<world>/set_physics` service to change its real-time factor; it leaves the project's 4 ms physics step unchanged. The PX4, Gazebo, and ROS clocks remain synchronized through the simulation clock. This is a simulation-rate target, not a frame-rate limit or a promise that the GUI will look smooth. If rendering or CPU is too slow, the achieved factor can be lower. PX4 describes the [lockstep clock behavior](https://docs.px4.io/v1.17/en/sim_gazebo_gz/index#change-simulation-speed), and Gazebo exposes the [real-time-factor display](https://gazebosim.org/docs/harmonic/gui/) in its GUI.

No CPU, RAM, or GPU quota is set in `compose.yaml` or `compose.gui.yaml`. Docker's default is [unconstrained host scheduling](https://docs.docker.com/engine/containers/resource_constraints/); a Docker CPU reading of 500% means approximately five logical CPU cores, not five times the entire machine. `--max-rtf` does not enforce a container CPU quota. The flight adapter's timeouts are wall-clock bounded; if a very slow machine cannot finish the mission within its scenario timeout, raise `mission.parameters.timeout_s` and `mission.parameters.mission_timeout_s` deliberately and retest the failsafe behavior. The supported cap starts at 0.25 because substantially slower targets have not been validated against those deadlines.

## Measured on the EDRA desktop, 2026-09-29

Host: Intel Core i7-13700T (24 logical CPUs), UHD Graphics 770, 14.87 GiB visible to Docker, Linux X11. Scenario: `x500_down` in `marker`, one container with Gazebo GUI, RViz, PX4 SITL, XRCE Agent, and ROS 2. The image was `reference-starter:local` built before the new cap option; the 0.5× run used the same Gazebo physics service directly. Each real-time-factor median came from approximately 15–20 seconds of `/world/marker/stats`; CPU and RAM are five or four `docker stats --no-stream` snapshots. These are representative observations from one warm run, not performance guarantees.

| Runtime | Gazebo real-time factor median | Docker CPU snapshots | Docker RAM snapshots | Observation |
| --- | ---: | ---: | ---: | --- |
| GUI without `/dev/dri` | 0.136 | 710–789% | 1.74–1.75 GiB | Mesa DRI/`iris` errors; RViz window did not paint reliably |
| GUI with `/dev/dri` | 1.000 | 503–561% | 1.91–1.92 GiB | Gazebo and RViz rendered; camera ROS frames arrived |
| GUI with `/dev/dri`, 0.5× cap | 0.500 | 392–417% | 1.99 GiB | Physics service returned success; 4 ms step retained |

Exposing the Intel render device was the main improvement on this host. The [graphics setup guide](graphics.md) shows how to check and expose Intel/AMD render nodes and how the unverified NVIDIA runtime differs. The RAM snapshots rose during the longer-lived container; they do not establish that the cap itself costs more memory. In a fresh GPU-backed run, the downward camera showed the project marker at about 1 m altitude. Its ROS image can be nearly uniform while landed: the stock camera's 0.1 m near clip is close to the ground. Camera transport tests verify dimensions, frames, and timestamps, but do not guarantee useful scene content at every pose. The [camera guide](camera.md) describes the visual check.

## Repeat the measurements

With a Compose session running, `tools/demo measure` saves `artifacts/docker-stats.txt` and `artifacts/gazebo-stats.txt`. For a longer RTF observation inside `tools/demo shell`:

```bash
timeout 20 gz topic -e -t /world/marker/stats | grep real_time_factor
# If you selected --world aruco, replace marker with aruco.
```

In a host terminal, run `docker stats --no-stream` for the container identified by `docker compose ps -q reference`. Compare warm runs of the same scenario and camera, with and without `--dri`, before changing image resolution, sensor rate, physics step, or CPU quota. Headless mode is cheaper when no interactive view is needed; a CPU quota can make a saturated renderer less responsive. Hardware acceleration and the speed cap can be combined, but the cap cannot compensate for an unavailable graphics driver.

## Repeatable benchmark protocol

From the repository root, build once and close other reference simulations and heavy
local workloads. The baseline uses the accessible Intel/AMD render device automatically.
Keep the desktop/display setup fixed during comparisons.

```bash
tools/demo build
tools/demo benchmark
# Default: GUI + RViz, benchmark_yard, 1x, stock camera, shadows on, Gazebo 1280x720.
# Each trial waits for stable hover, warms up 30 wall seconds, measures 120 wall seconds,
# then cancels into confirmed landing and recreates the container. Three trials run.
# Ordinary marker world comparison: add --world marker.
# Change one setting per run: --camera-resolution 720p or --camera-resolution 360p
# Other ablations: --shadows off, --gui-size 960x540, --no-rviz, or --headless.
# Combined lower-cost graphics: --profile fast.
# Slow the simulated clock if needed: --max-rtf 0.5 (0.25..1 supported).
```

Results go to a fresh timestamped `artifacts/benchmark-*/` directory with trial JSON,
mission/container logs, and `summary.json`/`summary.md`. Use `--output artifacts/<new-name>`
to choose an evidence directory. `--dev` measures a source overlay after `tools/demo dev-build`;
the report identifies that path, source commit and dirty state. Preserve a patch for any dirty source used in a measurement; the commit alone cannot reconstruct it. Use a clean image for release evidence.
`--repeats`, `--warmup` and `--seconds` can shorten a smoke check; label it as exploratory.
Warmup plus measurement is bounded to 180 seconds by the current extended-hover fixture.

The report contains requested settings, local image ID, host CPU/kernel and PCI driver
metadata where available, RTF p10/median, total ROS-clock advancement per wall second,
cgroup CPU percentages (100% is one logical CPU), peak cgroup memory including file cache,
actual Gazebo publication-rate windows, ROS subscriber wall/simulation rates, frame age
in simulation seconds and image dimensions. GPU utilization/VRAM counters are currently
explicitly unavailable. The collector itself adds subscribers and consumes CPU; keep it
identical across comparisons. Per-trial variations matter: do not hide a poor p10 behind
a good median or infer GPU headroom from low CPU usage alone.

## Choose settings for your workload

1. Establish working hardware rendering and a useful airborne RViz image first. Software
   rendering cannot be repaired by imposing a simulation-rate cap.
2. Measure the actual world/vehicle/sensors at the desired rate, initially 1x. If total clock
   advancement and lower-percentile RTF remain near the target over repeat trials, keep
   the image quality you need. Extra optimization is optional headroom, not a prerequisite.
3. If saturated, compare lower sensor resolution, shadows, Gazebo window size and RViz
   overhead independently. The fast profile combines 360p and disabled shadows,
   retaining the normal Gazebo window and RViz; it preserves the flying vehicle and physics.
4. If acceptable graphics changes cannot sustain the desired rate, lower `--max-rtf` and
   repeat. Sensor update rates are in simulated time, so camera wall FPS falls as the
   clock slows. A lower cap can reduce contention but does not guarantee display smoothness.
5. Recheck the intended mission, image/calibration contract and perception fixture after
   selecting a profile. Lower resolution changes visible detail and calibration; it can
   make distant or small fiducials unsuitable even when execution becomes faster.

The yard is a controlled small mixed geometry/textured fixture derived from pinned PX4
assets. It does not predict forest/city or arbitrary future mission performance. Keep
its content revision fixed, then establish a separate baseline for a more demanding map.
The flying drone's graphical geometry is not simplified in this milestone.

## Controlled comparison: 2026-10-01

On the same Intel UHD 770 / i7-13700T desktop, each condition used three fresh
containers, stable ground-relative hover, 30 seconds of warmup and 120 wall seconds
of measurement. Gazebo GUI and, except for the RViz ablation, RViz stayed open at a requested 1x. The yard adds
four walls, a textured helipad and twelve parked mower visuals to the marker scene.
No second reference simulator or local build ran during measurement.

| Condition | Total clock RTF range | CPU median range | ROS RGB wall FPS range | Peak cgroup RAM range |
| --- | ---: | ---: | ---: | ---: |
| Marker world, stock 1280×960 | 0.999–1.000 | 419–428% | 15.7–16.3 | 2014–2070 MiB |
| Yard, stock 1280×960 | 0.996–0.997 | 459–464% | 14.3–15.1 | 2265–2530 MiB |
| Yard, 720p | 0.993–0.994 | 435–445% | 15.8–16.2 | 2174–2452 MiB |
| Yard, 360p | 0.998 | 379–383% | 29.7–30.0 | 2249–2444 MiB |
| Yard, shadows off | 1.000 | 401–407% | 16.0–16.3 | 2156–2162 MiB |
| Yard, Gazebo 960×540 | 0.996–0.997 | 453–467% | 14.9–15.8 | 2430–2474 MiB |
| Yard, RViz off | 0.995–0.996 | 441–446% | 14.4–15.2 | 2078–2338 MiB |
| Yard, fast (360p + shadows off) | 1.000 | 345–359% | 29.5–29.8 | 2119–2494 MiB |

The final fast profile retains RViz and the normal 1280×720 window. Its median CPU
use is about 24% lower than normal graphics while delivering close to the camera’s
30 FPS source rate. Flight/camera correctness gates remain separate from performance.

These rows report ranges across trials, not confidence intervals. Gazebo RTF p10
was at least 0.998 in these comparisons. Gazebo's source camera published about
30 wall FPS even when the Python ROS consumer received fewer frames. The gap is
therefore downstream of source publication; it does not identify bridge, DDS or
Python deserialization as the sole cause. At 360p, frame-age p95 improved from
48 ms to 28–32 ms in simulation time.

This host already sustains the desired simulation rate in the yard at stock
quality. Keep that baseline when image detail matters. The 360p option provides
CPU and camera-delivery headroom; 720p produces a smaller CPU reduction and no
comparable frame-delivery improvement. Disabled shadows also reduce CPU use on
this yard. The smaller Gazebo window shows no clear benefit beyond run variation;
it is not a recommended performance fix for this host. Removing RViz reduces CPU
modestly but does not close the ROS image-rate gap, so RViz stays in the fast profile. Memory includes cache and varies across
fresh containers; these measurements do not establish a monotonic resolution/RAM
relationship or quantify GPU headroom. Camera aspect ratio also changes from
stock 4:3 to 16:9, so the comparisons include a changed vertical field of view.

The measurements used local image
`sha256:b54b9b9609b310018cfb6511e79e41989756a03232c04e10b14d8687a027fa5b`
with a source overlay. The original trial reports and launch logs are in
`artifacts/baseline-marker-relative`, `artifacts/yard-normal`,
`artifacts/yard-720p` and `artifacts/yard-360p` in the benchmark checkout.
The marker/yard stock runs used the ground-relative hover correction later committed
as `a739434`; the 720p run used that commit directly. The 360p series used that commit
plus the launcher/profile patch preserved in
`artifacts/benchmark-series-source.patch`. This patch does not change image transport,
physics or the measurement callbacks.
The fast-profile runs used the normal window size after the window ablation showed
no clear benefit; [their source patch](benchmarks/fast-profile-source.patch) records
that choice. [Archived trial reports](benchmarks/2026-10-01-intel.json) retain every
condition’s resolved scenario and measured distributions. These measurements qualify
the experimental configuration, not an unmounted release image or another GPU.
