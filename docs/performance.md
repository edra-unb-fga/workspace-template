# Simulation speed and local benchmark

## What the controls mean

`tools/demo gui x500_down --dri --max-rtf 0.5` requests an upper target of roughly 0.5 simulated seconds per wall second. The launcher validates 0.25–1.0 and asks Gazebo's `/world/<world>/set_physics` service to change its real-time factor; it leaves the project's 4 ms physics step unchanged. The PX4, Gazebo, and ROS clocks remain synchronized through the simulation clock. This is a simulation-rate target, not a frame-rate limit or a promise that the GUI will look smooth. If rendering or CPU is too slow, the achieved factor can be lower. PX4 describes the [lockstep clock behavior](https://docs.px4.io/v1.17/en/sim_gazebo_gz/index#change-simulation-speed), and Gazebo exposes the [real-time-factor display](https://gazebosim.org/docs/harmonic/gui/) in its GUI.

No CPU, RAM, or GPU quota is set in `compose.yaml` or `compose.gui.yaml`. Docker's default is [unconstrained host scheduling](https://docs.docker.com/engine/containers/resource_constraints/); a Docker CPU reading of 500% means approximately five logical CPU cores, not five times the entire machine. `--max-rtf` does not enforce a container CPU quota. The flight adapter's timeouts are wall-clock bounded; if a very slow machine cannot finish the mission within its scenario timeout, raise `mission.timeout_s` deliberately and retest the failsafe behavior. The supported cap starts at 0.25 because substantially slower targets have not been validated against those deadlines.

## Measured on the EDRA desktop, 2026-09-29

Host: Intel Core i7-13700T (24 logical CPUs), UHD Graphics 770, 14.87 GiB visible to Docker, Linux X11. Scenario: `x500_down` in `edra_marker`, one container with Gazebo GUI, RViz, PX4 SITL, XRCE Agent, and ROS 2. The image was `edra-reference:local` built before the new cap option; the 0.5× run used the same Gazebo physics service directly. Each real-time-factor median came from approximately 15–20 seconds of `/world/edra_marker/stats`; CPU and RAM are five or four `docker stats --no-stream` snapshots. These are representative observations from one warm run, not performance guarantees.

| Runtime | Gazebo real-time factor median | Docker CPU snapshots | Docker RAM snapshots | Observation |
| --- | ---: | ---: | ---: | --- |
| GUI without `/dev/dri` | 0.136 | 710–789% | 1.74–1.75 GiB | Mesa DRI/`iris` errors; RViz window did not paint reliably |
| GUI with `/dev/dri` | 1.000 | 503–561% | 1.91–1.92 GiB | Gazebo and RViz rendered; camera ROS frames arrived |
| GUI with `/dev/dri`, 0.5× cap | 0.500 | 392–417% | 1.99 GiB | Physics service returned success; 4 ms step retained |

Exposing the Intel render device was the main improvement on this host. The [graphics setup guide](graphics.md) shows how to check and expose Intel/AMD render nodes and how the unverified NVIDIA runtime differs. The RAM snapshots rose during the longer-lived container; they do not establish that the cap itself costs more memory. In a fresh GPU-backed run, the downward camera showed the project marker at about 1 m altitude. Its ROS image can be nearly uniform while landed: the stock camera's 0.1 m near clip is close to the ground. Camera transport tests verify dimensions, frames, and timestamps, but do not guarantee useful scene content at every pose. The [camera guide](camera.md) describes the visual check.

## Repeat the measurements

With a Compose session running, `tools/demo measure` saves `artifacts/docker-stats.txt` and `artifacts/gazebo-stats.txt`. For a longer RTF observation inside `tools/demo shell`:

```bash
timeout 20 gz topic -e -t /world/edra_marker/stats | grep real_time_factor
# If you selected --world aruco, replace edra_marker with aruco.
```

In a host terminal, run `docker stats --no-stream` for the container identified by `docker compose ps -q edra`. Compare warm runs of the same scenario and camera, with and without `--dri`, before changing image resolution, sensor rate, physics step, or CPU quota. Headless mode is cheaper when no interactive view is needed; a CPU quota can make a saturated renderer less responsive. Hardware acceleration and the speed cap can be combined, but the cap cannot compensate for an unavailable graphics driver.
