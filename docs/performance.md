# Simulation speed and local benchmark

## What the controls mean

`tools/demo gui x500_down --dri --max-rtf 0.5` requests an upper target of roughly 0.5 simulated seconds per wall second. The launcher validates 0.25–1.0 and asks Gazebo's `/world/<world>/set_physics` service to change its real-time factor; it leaves the project's 4 ms physics step unchanged. The PX4, Gazebo, and ROS clocks remain synchronized through the simulation clock. This is a simulation-rate target, not a frame-rate limit or a promise that the GUI will look smooth. If rendering or CPU is too slow, the achieved factor can be lower. PX4 describes the [lockstep clock behavior](https://docs.px4.io/v1.18/en/sim_gazebo_gz/index#change-simulation-speed), and Gazebo exposes the [real-time-factor display](https://gazebosim.org/docs/jetty/gui/) in its GUI.

No CPU, RAM, or GPU quota is set in `compose.yaml` or `compose.gui.yaml`. Docker's default is [unconstrained host scheduling](https://docs.docker.com/engine/containers/resource_constraints/); a Docker CPU reading of 500% means approximately five logical CPU cores, not five times the entire machine. `--max-rtf` does not enforce a container CPU quota. The flight adapter's timeouts are wall-clock bounded; if a very slow machine cannot finish the mission within its scenario timeout, raise `mission.parameters.timeout_s` and `mission.parameters.mission_timeout_s` deliberately and retest the failsafe behavior. The supported cap starts at 0.25 because substantially slower targets have not been validated against those deadlines.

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
and actual Gazebo and ROS camera rates. Schema 2 adds startup and cancellation times,
PX4 command acknowledgments, and fresh camera Hz. Fresh frames have a newer timestamp
than every earlier frame in the window, a complete payload and estimated wall latency
of at most 250 ms. The estimate uses local receipt times of adjacent simulation clock
updates. Frames without a clock estimate do not count as fresh.

The host samples Docker during the measurement window and sums CPU and memory across
owned services at each tick before computing percentiles and peaks. CPU at 100% means
one logical core. Docker API memory includes file cache. The Docker CLI fallback
reports cache-adjusted memory and its use is counted in `resource_accounting`.
The original in-container cgroup readings remain in `sample_container_resources`.
GPU utilization and VRAM counters are unavailable. The collector itself adds subscribers and consumes CPU; keep it
identical across comparisons. Per-trial variations matter: do not hide a poor p10 behind
a good median or infer GPU headroom from low CPU usage alone.

Automated trials measure simulation speed, resource use and camera throughput.
They do not measure GUI input latency or displayed frame cadence. Check interaction
and rendering in Gazebo and RViz separately before drawing conclusions about responsiveness.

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


## Camera delivery boundary trace

A clean `ec0b4a2` image on the same Intel desktop, with Gazebo GUI and RViz open
at 1x, reproduced the large-image delivery gap. Each resolution used a fresh
marker-world hover, then sequential serialized and normal Python subscribers
with SensorDataQoS. Warmup was 20/10 seconds respectively; each sample lasted
60 wall seconds. Gazebo published approximately 30 wall FPS in both runs.

| Resolution | Serialized subscriber FPS | Decoded Image subscriber FPS | Subscriber CPU, serialized / decoded |
|---|---:|---:|---:|
| Stock 1280×960 | 15.32 | 15.82 | 29.2% / 33.3% |
| 360p 640×360 | 29.80 | 29.95 | 24.6% / 25.6% |

CPU refers only to the diagnostic Python process; 100% is one logical core.
Normal Image timestamps advanced, and the simulation clock advanced about 60
seconds per sample. The stock decoded payload rate was 55.6 MiB/s versus
19.7 MiB/s at 360p. These are received payloads, not total DDS/network traffic.
[Complete trace reports](benchmarks/2026-10-01-camera-boundary.json) preserve
settings, image identity, byte scope and results.

The serialized subscription bypasses normal Python Image conversion through
[rclpy's `raw` subscription option](https://github.com/ros2/rclpy/blob/lyrical/rclpy/rclpy/node.py).
It did not recover the stock frames. This narrows the gap to the large-image
bridge/DDS/reception path before normal decoded callbacks; it does not isolate
one component or establish a universal bandwidth limit. RViz removal in the
repeated ablation also failed to recover the stock frame rate. No QoS change or
middleware replacement is recommended from this evidence. Lower resolution is
the measured workaround when camera delivery matters more than image detail.
Raw reception itself does not validate image content or calibration; retain
`tools/demo camera` as a separate correctness gate.

Reproduce from the repository root, after starting a warmed hover:

```bash
tools/demo gui benchmark --world marker --camera-resolution stock
# For the second run, replace stock with 360p and use distinct artifact names.
tools/demo mission > artifacts/trace-mission.log 2>&1 &
trace_mission_pid=$!
# Wait until the aircraft is hovering; then run these sequentially, not together.
tools/demo camera-trace --raw --warmup 20 --seconds 60 --output /artifacts/raw.json
tools/demo camera-trace --warmup 10 --seconds 60 --output /artifacts/decoded.json
tools/demo mission --cancel
wait "$trace_mission_pid"            # expected exit 1 for the cancelled mission
# trace-mission.log must confirm landing/disarming; keep scenario, source and image ID.
tools/demo down
```


## Earlier graphics-access investigation

The short warm-run comparison below motivated automatic DRI access. It is
exploratory context; use the repeated protocol and 2026-10-01 reports above for
configuration decisions.

### Short warm run, 2026-09-29

Host: Intel Core i7-13700T (24 logical CPUs), UHD Graphics 770, 14.87 GiB visible to Docker, Linux X11. Scenario: `x500_down` in `marker`, one container with Gazebo GUI, RViz, PX4 SITL, XRCE Agent, and ROS 2. The image was `reference-starter:local` built before the new cap option; the 0.5× run used the same Gazebo physics service directly. Each real-time-factor median came from approximately 15–20 seconds of `/world/marker/stats`; CPU and RAM are five or four `docker stats --no-stream` snapshots. These are representative observations from one warm run, not performance guarantees.

| Runtime | Gazebo real-time factor median | Docker CPU snapshots | Docker RAM snapshots | Observation |
| --- | ---: | ---: | ---: | --- |
| GUI without `/dev/dri` | 0.136 | 710–789% | 1.74–1.75 GiB | Mesa DRI/`iris` errors; RViz window did not paint reliably |
| GUI with `/dev/dri` | 1.000 | 503–561% | 1.91–1.92 GiB | Gazebo and RViz rendered; camera ROS frames arrived |
| GUI with `/dev/dri`, 0.5× cap | 0.500 | 392–417% | 1.99 GiB | Physics service returned success; 4 ms step retained |

Exposing the Intel render device was the main improvement on this host. The [graphics setup guide](graphics.md) shows how to check and expose Intel/AMD render nodes and how the unverified NVIDIA runtime differs. The RAM snapshots rose during the longer-lived container; they do not establish that the cap itself costs more memory. In a fresh GPU-backed run, the downward camera showed the project marker at about 1 m altitude. Its ROS image can be nearly uniform while landed: the stock camera's 0.1 m near clip is close to the ground. Camera transport tests verify dimensions, frames, and timestamps, but do not guarantee useful scene content at every pose. The [camera guide](camera.md) describes the visual check.

### Quick running-session inspection

With a Compose session running, `tools/demo measure` saves `artifacts/docker-stats.txt` and `artifacts/gazebo-stats.txt`. For a longer RTF observation inside `tools/demo shell sim` (`sim` owns Gazebo):

```bash
timeout 20 gz topic -e -t /world/marker/stats | grep real_time_factor
# If you selected --world aruco, replace marker with aruco.
```

In a host terminal, inspect the running containers (`docker ps -q --filter label=reference.stack=edra-reference`) or run `docker stats --no-stream` alongside `tools/demo measure`. Compare warm runs of the same scenario and camera, with and without `--dri`, before changing image resolution, sensor rate, physics step, or CPU quota. Headless mode is cheaper when no interactive view is needed; a CPU quota can make a saturated renderer less responsive. Hardware acceleration and the speed cap can be combined, but the cap cannot compensate for an unavailable graphics driver.

## Monolith Schema-2 Headless Baseline (PR 24a)

Measured on the same i7-13700T / Intel UHD 770 host (`/dev/dri/renderD128` via `compose.dri.yaml`) using clean image `sha256:8a974d244d4c0ef301f1540aebfb5cf885de5ebe4277dc9c7bf67f9611ee89ef` at commit `525284dbf0e8b54489db04409ff991e02d335b9e` (`dirty: false`) before the container split. Both runs used `tools/demo benchmark --headless --repeats 2 --warmup 10 --seconds 30` in `benchmark_yard` with Docker Unix-socket host resource sampling (`docker_host_contemporaneous`, `0` CLI fallback samples) and confirmed `goal_status=5` (`CANCELED`) landings across all trials.

| Condition | Trial | RTF p10 / median | Host CPU median | Host RAM max MiB | Gazebo Hz median | ROS / Fresh Hz | Wall latency med / p95 ms | Command ACK med ms | Startup ready / hover s | Cancel s |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| Stock 1280×960 | 1 | 0.218 / 1.000 | 319.5% | 1181 | 29.8 | 12.4 / 12.4 | 38.7 / 103.6 | 15.9 | 14.22 / 17.51 | 8.85 |
| Stock 1280×960 | 2 | 0.999 / 1.000 | 337.8% | 1236 | 29.8 | 10.0 / 10.0 | 34.4 / 46.0 | 10.3 | 17.17 / 14.97 | 8.45 |
| 360p (640×360) | 1 | 0.999 / 1.000 | 252.5% | 1157 | 29.7 | 23.4 / 23.4 | 22.7 / 30.1 | 5.8 | 14.07 / 15.20 | 9.25 |
| 360p (640×360) | 2 | 0.999 / 1.000 | 255.8% | 1056 | 30.1 | 22.6 / 22.6 | 23.0 / 30.2 | 15.8 | 13.84 / 14.90 | 8.20 |

This bounded `2 × (10s warmup + 30s)` headless series establishes the single-container control baseline for comparing the `core` + `sim` split on stock `1280×960` and `360p` streams (`freshness_threshold_s = 0.25`, `fresh_fraction = 1.0` on all four trials). Note that `3×120s` GUI baselines were not re-run in this slice and remain comparable to the earlier schema-1 runs only within protocol differences.

## Interleaved Monolith (`bf4d445`) vs. Split `N2` (`ec63762`) Headless Benchmark

Measured on the same i7-13700T / Intel UHD 770 host (`benchmark_yard`, `--headless --repeats 1 --warmup 10 --seconds 30`, strictly interleaved `M1, S1, M2, S2` per resolution, `source.dirty: false` on all 8 trials, `freshness_threshold_s = 0.25`, `docker_host_contemporaneous` with `0` CLI fallback samples across `29` complete ticks per trial, `fresh_fraction = 1.000`, `rtf.count = 293–294`, `gazebo_wall_hz.count = 75–76`, and `goal_status = 5` confirmed landings across all 8 trials). Raw trial JSONs are stored in session scratch (`benchmark-24b-clean/`).

- **Baseline substitution (`bf4d445` vs. `d93c035`):** Issue #24 originally cited `d93c035`; this comparison substitutes `bf4d445` (PR `24a` `main` HEAD) because `d93c035` lacked the schema-2 Docker Unix-socket host resource accounting and fresh-frame metrics required for an apples-to-apples comparison.
- **Monolith baseline (`bf4d445`, `dirty: false`):** `reference-starter:pr24a-monolith` (`sha256:1d9f5a684050cf2d38d2a72078805a6da49b3a4e30e9cf5aa0de1bbe21fc37c7`, `12.8 GB`).
- **Split `N2` (`ec63762`, `dirty: false`):** `reference-core:local` (`sha256:d651974cfc0799882d300fedbca9e9ca136b758339a5bd70d47aa98fd209095e`, `4.22 GB`) + `reference-sim:local` (`sha256:fc6b7fad1196b27bf33669d4b441c5510b4d01be62898eeb9c2eb4e0f4202b47`, `12.3 GB`) over `sim_bus` (`internal: true`, `gateway_mode_ipv4: isolated`, `ipc: private`, `SUBNET`, `UDPv4`).

| Condition | Trial | RTF p10 / median | Host CPU med (core / sim) | Host RAM max MiB (core / sim) | Gazebo Hz med | ROS / Fresh Hz | Wall lat med / p95 ms | ACK med ms (n=2) | Startup ready / hover s | Cancel s |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| Stock 1280×960 | `M1` | 0.999 / 1.000 | 357.9% (—) | 1606 (—) | 30.2 | 12.7 / 12.70 | 41.0 / 51.8 | 13.6 | 19.98 / 14.44 | 8.29 |
| Stock 1280×960 | `S1` | 0.999 / 1.000 | 354.9% (114.4% / 241.0%) | 1278 (310 / 970) | 30.0 | 29.2 / 29.23 | 40.1 / 52.7 | 16.0 | 21.00 / 14.73 | 8.40 |
| Stock 1280×960 | `M2` | 0.999 / 1.000 | 348.7% (—) | 1342 (—) | 30.2 | 11.3 / 11.27 | 39.6 / 49.8 | 3.2 | 14.50 / 14.79 | 8.65 |
| Stock 1280×960 | `S2` | 0.999 / 1.000 | 342.8% (105.1% / 239.5%) | 1231 (296 / 935) | 30.1 | 29.4 / 29.39 | 43.0 / 54.7 | 14.1 | 22.32 / 14.96 | 8.40 |
| 360p (640×360) | `M1` | 0.999 / 1.000 | 262.0% (—) | 1317 (—) | 30.1 | 22.5 / 22.50 | 25.2 / 28.6 | 2.5 | 14.03 / 14.97 | 8.75 |
| 360p (640×360) | `S1` | 0.999 / 1.000 | 272.6% (111.2% / 162.3%) | 1142 (288 / 856) | 30.0 | 29.9 / 29.86 | 26.8 / 31.6 | 4.5 | 22.30 / 14.15 | 8.35 |
| 360p (640×360) | `M2` | 0.999 / 1.000 | 260.5% (—) | 1323 (—) | 30.1 | 20.6 / 20.57 | 26.0 / 30.1 | 17.6 | 14.18 / 15.54 | 8.95 |
| 360p (640×360) | `S2` | 0.999 / 1.000 | 265.2% (110.3% / 158.2%) | 1132 (288 / 845) | 29.8 | 29.8 / 29.76 | 26.3 / 30.6 | 12.1 | 17.96 / 14.31 | 8.15 |

**Observed camera goodput non-inferiority gate:** `N2` **passed**. On stock `1280×960`, split `N2` delivered `29.31 Hz` mean `camera.fresh_wall_hz` (`29.23` / `29.39 Hz`) versus `11.98 Hz` (`12.70` / `11.27 Hz`) for the monolith (**2.446×** goodput; threshold `>= 0.95`). On `360p`, split `N2` delivered `29.81 Hz` (`29.86` / `29.76 Hz`) versus `21.53 Hz` (`22.50` / `20.57 Hz`, **1.385×**). Because `N2` passed the goodput gate, the `N1` shared-namespace fallback was not needed.

**Limits and trade-offs (do not read as blanket "zero regression"):** Only 2 repeats per resolution and 2 command ACK pairs per trial were collected. Per-trial p95 frame latency was slightly higher on split `N2` (`52.7–54.7 ms` vs. `49.8–51.8 ms` on stock; `30.6–31.6 ms` vs. `28.6–30.1 ms` on `360p`), startup-to-ready was longer on split (`17.96–22.32 s` vs. `14.03–19.98 s`, reflecting bridge-gated `sim` healthchecks before `core` starts), median command ACK varied across the 2-pair samples (`14.1–16.0 ms` vs. `3.2–13.6 ms` on stock; `4.5–12.1 ms` vs. `2.5–17.6 ms` on `360p`), and `360p` CPU median was slightly higher (`265.2–272.6%` vs. `260.5–262.0%`). Because moving `gz topic` sampling and `ros_gz_bridge` into `sim` changed alongside `ipc: private` and `UDPv4`, these trials do not isolate a single causal factor behind the camera goodput improvement.
