# Every example and what to look for

The [walkthrough](walkthrough.md) explains how to start, fly and stop one scenario. This page lists all of them. From the repository root:

```bash
tools/demo gui <arguments> --restart     # replaces a running session; does not fly
tools/demo verify                        # flies, checks landing and camera
```

The RViz image panel shows the real camera stream. The 3D panel is drawn relative to the drone, not to the world.

| Startup arguments | What to inspect |
|---|---|
| `x500_down` | One waypoint, camera pointing down. Lands at the waypoint |
| `x500_front` | The same with a camera pointing forward |
| `x500_depth` | Forward colour and depth images. Their pixels do not line up |
| `x500` | The same without a camera |
| `mission_route` | Two waypoints, the second at 3 m, then back to land at the start |
| `mission_hover` | Hovers for 8 simulated seconds and lands at the start |
| `first_hover` | Hovers at 1.5 m for 10 s and lands, without a camera and with tight limits. For the [first flight of a real drone](first-real-flight.md) |
| `mission_multi_flight` | Flies, lands, takes off again and returns, in one mission |
| `downstream_example` | A mission and a tree node from a separate package |
| `aruco_inspection` | Marker 7 below the drone, with a second marker that must be ignored |
| `aruco_poses` | A route over a turned marker 7, seen from several places |
| `aruco_front_inspection` | Marker 7 in front of the drone, which starts away from the origin |
| `aruco_absent` | Only the wrong marker. No green square may appear |
| `landing_flat_pad`, `landing_raised_pad` | An [arena](scenarios.md#arenas) with two pads that carry the same marker; lands on one of them |
| `drawn_pads` | Two pads with [drawings](scenarios.md#pads-with-a-drawing) on textured ground; flies to the raised one and lands |
| `round_trip` | A fixed route in the arena with two pads: lands on one, takes off and lands back at the start ([check](verification.md#pad-landing-and-return-home)) |
| `rough_mission` | Searches for a hidden pad, lands on it, takes off and flies home ([mission](scenarios.md#find-a-pad-and-fly-home)) |
| `target_map` | Flies past three pads, then visits each one the [target map](target-map.md) remembers |
| `target_map_errors` | The same with a pad seen 0.4 m off in every hundredth image that shows a pad ([detection errors](detections.md#deliberate-errors-in-simulation)) |
| `x500_down --world default` | PX4's own world |
| `x500_down --world aruco` | PX4's marker world |
| `x500_down --world benchmark_yard --profile fast` | Walls, a helipad covered by parked mowers, small images, no shadows |
| `flight_report` | No camera. Meant for `tools/demo flight-report` and `verify` ([flight report](verification.md#flight-behaviour-report)) |

## Marker poses during a flight

After starting an ArUco scenario other than `aruco_absent`:

```bash
tools/demo aruco --seconds 60 &           # marker poses in the camera and body frame
aruco_probe_pid=$!
tools/demo verify
wait "$aruco_probe_pid"
```

RViz shows a green square where the marker is estimated to be. This checks that poses arrive, not how accurate they are; [the camera page](camera.md) covers that.

## Earlier review, 2026-10-08

**This review is of an older system**: one container, ROS 2 Jazzy, and two object-detection scenarios that no longer exist. All 13 scenarios of that time and three variants flew in the GUI on an Intel desktop, landed and delivered their camera images ([results](evidence/gui-2026-10-08.json)). The pictures show roughly what to expect:

![Downward camera with both markers and the estimated pose](images/aruco-down-gui-2026-10-08.png)

![Front camera and the estimated pose](images/aruco-front-gui-2026-10-08.png)

![The yard world with the fast profile](images/yard-gui-2026-10-08.png)
