# One mission walkthrough

1. Build and start with `tools/demo build` and `tools/demo up x500_down`. Inspect startup with `tools/demo logs`.
2. In another shell, `tools/demo shell`; run `gz topic -l`, `ros2 node list`, `ros2 action list -t`, and `ros2 topic hz /camera/image_raw`. Inspect `/clock` with `ros2 topic echo --once /clock`, confirm `ros2 param get /flight_adapter use_sim_time` is true, and inspect `/fmu/out/vehicle_status_v1` with `ros2 topic echo --once /fmu/out/vehicle_status_v1`.
3. Run `tools/demo mission` explicitly. It waits for the action servers, takes off, goes to the scenario waypoint, holds, and lands. `tools/demo verify` also checks the loaded world and actual camera frames.
4. For a visible view, stop with `tools/demo down`, then run `tools/demo gui x500_down` in an authenticated X11 session. Gazebo and the saved RViz camera view run in the container.
5. To record one bounded run, use `tools/demo shell` and start `timeout 45 ros2 bag record -o /artifacts/waypoint /fmu/out/vehicle_status_v1 /fmu/out/vehicle_local_position_v1 /camera/image_raw /camera/camera_info` before running `tools/demo mission` in another host shell. The bag is written to `artifacts/`.

Use PlotJuggler when comparing timed signals, diagnostics when adding health aggregation, QGroundControl when examining PX4 parameters or mode state, and Groot2 when the tree grows enough to warrant live BT inspection. These are optional follow-ups rather than requirements of the first demo.
