# Simulation speed

## What the controls mean

`tools/demo gui x500_down --dri --max-rtf 0.5` requests an upper target of roughly 0.5 simulated seconds per wall second. The launcher validates 0.25–1.0 and asks Gazebo's `/world/<world>/set_physics` service to change its real-time factor; it leaves the project's 4 ms physics step unchanged. The PX4, Gazebo, and ROS clocks remain synchronized through the simulation clock. This is a simulation-rate target, not a frame-rate limit or a promise that the GUI will look smooth. If rendering or CPU is too slow, the achieved factor can be lower. PX4 describes the [lockstep clock behavior](https://docs.px4.io/v1.18/en/sim_gazebo_gz/index#change-simulation-speed), and Gazebo exposes the [real-time-factor display](https://gazebosim.org/docs/jetty/gui/) in its GUI.

No CPU, RAM, or GPU quota is set in `compose.yaml` or `compose.gui.yaml`. Docker's default is [unconstrained host scheduling](https://docs.docker.com/engine/containers/resource_constraints/); a Docker CPU reading of 500% means approximately five logical CPU cores, not five times the entire machine. `--max-rtf` does not enforce a container CPU quota. The flight limits and `mission.parameters.mission_timeout_s` count simulated time, so a slow machine does not shorten them. `recovery_timeout_s` counts wall time, and so does the time that `tools/demo mission` waits for the result: `mission_timeout_s` divided by the speed cap, plus `recovery_timeout_s`, plus 25 s. The supported cap starts at 0.25 because substantially slower targets have not been validated against those deadlines.

## Choose settings

Get hardware rendering working first: without it the GUI ran at about 0.14 of real speed (2026-09-29), and a speed cap does not repair that. If the computer then cannot keep the speed you want, try a smaller picture, shadows off or `--profile fast` (both), and after that a lower `--max-rtf`. A smaller picture shows less detail and changes the calibration, so check that your markers are still found.

## Measurements

One desktop (Intel i7-13700T with UHD Graphics 770, hardware rendering), yard world, GUI and RViz, 2026-10-01, when everything still ran in one container. 100% is one logical core. The code has changed since, so compare the rows with each other and do not expect these values:

| Setting | Processor use |
| --- | ---: |
| Stock 1280×960 picture | 459–464% |
| 720p (`--camera-resolution 720p`) | 435–445% |
| 360p (`--camera-resolution 360p`) | 379–383% |
| Shadows off (`--shadows off`) | 401–407% |
| Gazebo window 960×540 (`--gui-size 960x540`) | 453–467% |
| RViz off (`--no-rviz`) | 441–446% |
| `--profile fast` (360p, shadows off) | 345–359% |

The speed stayed at 0.99 to 1.00 of real speed in every row, so on such a machine a cheaper setting buys headroom, not speed. With `sim` and `core` in two containers (2026-12-18, without GUI) nearly all of Gazebo's 30 images a second arrived at stock size too, at 343–355% processor use against 265–273% for 360p.

Every trial and the raw results are in the [older version of this page](https://github.com/edra-unb-fga/workspace-template/blob/41baffb/docs/performance.md#measurements).

## Where camera images get lost

`tools/demo camera-trace` counts what one subscriber receives: decoded images or, with `--raw`, undecoded bytes. If both counts are low, images are lost before they reach the program. The camera also sends while the drone stands on the ground:

```bash
tools/demo gui x500_down --world marker --camera-resolution stock
# One after the other:
tools/demo camera-trace --raw --warmup 20 --seconds 60 --output /artifacts/raw.json
tools/demo camera-trace --warmup 10 --seconds 60 --output /artifacts/decoded.json
tools/demo down
```

## A quick look at a running session

`tools/demo measure` saves `artifacts/docker-stats.txt` and `artifacts/gazebo-stats.txt`. For a longer look at the speed, inside `tools/demo shell sim`:

```bash
timeout 20 gz topic -e -t /world/marker/stats | grep real_time_factor
# If you selected another world, replace marker with its name.
```
