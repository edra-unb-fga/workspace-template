# Simulation speed and local benchmark

## What the controls mean

Run `tools/demo up x500 --max-rtf 5` to ask for five simulated seconds per real second.
Use `tools/demo measure` to see the speed reached and what you requested. It divides the time that passed in Gazebo by the real time over the same sample.
The range is 0.25 to 5.0, with 1.0 the default. The physics step stays at 4 ms.
The cap leaves time for the 30 ms gap on each side of a PX4 command, which always counts in real time.
At 5×, those two gaps alone take 0.3 s of PX4's 1 s Offboard timeout.

The PX4, Gazebo, and ROS clocks remain synchronized through the simulation clock. This is a simulation-rate target, not a frame-rate limit or a promise that the GUI will look smooth. If rendering or CPU is too slow, the achieved factor can be lower. PX4 describes the [lockstep clock behavior](https://docs.px4.io/v1.18/en/sim_gazebo_gz/index#change-simulation-speed), and Gazebo exposes the [real-time-factor display](https://gazebosim.org/docs/jetty/gui/) in its GUI.

No CPU, RAM, or GPU quota is set in `compose.yaml` or `compose.gui.yaml`. Docker's default is [unconstrained host scheduling](https://docs.docker.com/engine/containers/resource_constraints/); a Docker CPU reading of 500% means approximately five logical CPU cores, not five times the entire machine. `--max-rtf` does not enforce a container CPU quota. Flight limits, `mission_timeout_s` and `recovery_timeout_s` count simulated seconds.
The mission client waits in wall time. It allows the mission and recovery limits plus 25 s.
Below 1× it divides both limits by the requested speed. Asking for more than 1× never shortens the wait.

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
# Slow the simulated clock if needed with --max-rtf 0.5.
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
   overhead independently ([earlier results](#measurements)). The fast profile combines 360p and disabled shadows,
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

## Measurements

All on one desktop (Intel i7-13700T with UHD Graphics 770, hardware rendering). They describe that machine and the code of their day. None was repeated after the [receive buffers were enlarged](camera.md#transport-and-qos) on 2026-12-22.

**Graphics settings and processor use, 2026-10-01.** Three trials of 120 s each, with GUI and RViz unless noted, when everything still ran in one container. 100% is one logical core:

| Condition | Processor use, median of each trial |
| --- | ---: |
| Yard, stock 1280×960 | 459–464% |
| Yard, 720p | 435–445% |
| Yard, 360p | 379–383% |
| Yard, shadows off | 401–407% |
| Yard, Gazebo window 960×540 | 453–467% |
| Yard, RViz off | 441–446% |
| Yard, `fast` profile (360p, shadows off) | 345–359% |

Simulation ran at 0.99 to 1.00 of real speed in every condition, so on such a machine `fast` buys headroom, not speed. The [raw reports](benchmarks/2026-10-01-intel.json) are kept, with patches of the code they measured ([series](benchmarks/benchmark-series-source.patch), [fast profile](benchmarks/fast-profile-source.patch)).

**One container against `sim` and `core`, 2026-12-18.** Two trials of 30 s each, without GUI. The raw reports were not kept:

| Condition | Camera images received per second | Delay that 95% of images stayed under | Processor use | Ready after |
| --- | ---: | ---: | ---: | ---: |
| 1280×960, one container | 11.3–12.7 | 50–52 ms | 349–358% | 14–20 s |
| 1280×960, two containers | 29.2–29.4 | 53–55 ms | 343–355% | 21–22 s |
| 360p, one container | 20.6–22.5 | 29–30 ms | 261–262% | 14 s |
| 360p, two containers | 29.8–29.9 | 31–32 ms | 265–273% | 18–22 s |

Gazebo's camera makes 30 images per second. With two containers nearly all of them arrive at stock resolution too, so with hardware rendering, lower the resolution to save processor time, not to receive more images. Several things changed together with the split, so these trials do not say which one helped.

**Without hardware rendering**, the GUI ran at about 0.14 of real speed on the same machine (2026-09-29).

The [older version of this page](https://github.com/edra-unb-fga/workspace-template/blob/0ec68e9/docs/performance.md#controlled-comparison-2026-10-01) has every trial and the tests that located the camera loss.

## Where camera images get lost

`tools/demo camera-trace` counts what one subscriber receives: decoded images or, with `--raw`, undecoded bytes. If both counts are low, images are lost before they reach the program ([traces of 2026-10-01](benchmarks/2026-10-01-camera-boundary.json), one container). Start a hover first:

```bash
tools/demo gui benchmark --world marker --camera-resolution stock
tools/demo mission > artifacts/trace-mission.log 2>&1 &
trace_mission_pid=$!
# Once the drone hovers, one after the other:
tools/demo camera-trace --raw --warmup 20 --seconds 60 --output /artifacts/raw.json
tools/demo camera-trace --warmup 10 --seconds 60 --output /artifacts/decoded.json
tools/demo mission --cancel
wait "$trace_mission_pid"            # expected exit 1 for the cancelled mission
tools/demo down
```

## A quick look at a running session

`tools/demo measure` saves `artifacts/docker-stats.txt` and `artifacts/gazebo-stats.txt`. For a longer look at the speed, inside `tools/demo shell sim`:

```bash
timeout 20 gz topic -e -t /world/marker/stats | grep real_time_factor
# If you selected another world, replace marker with its name.
```
