# Camera path

Gazebo publishes the stock model's RGB, CameraInfo, and optional depth streams. A runtime bridge maps the discovered Gazebo paths to stable ROS topics; a ROS observer and RViz consume those topics. Camera data is observational in this milestone and cannot affect flight actions. The downward camera can view the project marker world, but no fiducial pose estimate is used yet.

The public source contract is `sensor_msgs/Image` plus calibrated `sensor_msgs/CameraInfo`, coherent timestamps, and a documented optical frame. The demo verifies `camera_link` from the stock model; a real camera must use its actual calibration and frame ID. A later Raspberry Pi source can publish the same topics using the Pi camera stack or [`camera_ros`](https://github.com/christianrauch/camera_ros) with libcamera, while the downstream consumer code stays unchanged. The Raspberry Pi [camera documentation](https://www.raspberrypi.com/documentation/computers/camera_software.html) is the device-side starting point. Its Docker image needs device access and camera stack compatibility confirmed on chosen hardware; this project has not validated that hardware.

Gazebo camera rendering may need a usable EGL/OpenGL implementation even when the simulator has no visible GUI. The headless profile enables Gazebo headless rendering. A missing ROS topic may mean the sensor never rendered, the bridge selected the wrong Gazebo topic, or DDS QoS did not match. Use `gz topic -l`, `ros2 topic list -t`, and `tools/demo camera` in that order.

## What should be visible

In the saved RViz configuration, the live feed is the small **Camera image** panel on the left; the large gray center is an unused 3D view. On the 2026-09-29 Intel desktop run with `/dev/dri` exposed, RViz subscribed to `/camera/image_raw` with matching best-effort QoS. The stock downward camera captured the project marker while PX4 reported about 1 m of altitude:

![Downward stock camera view of the EDRA marker at about 1 m altitude](images/down-camera-at-1m.png)

The same camera may show only a uniform background when the aircraft is landed. Its stock SDF uses a 0.1 m near clip, and the camera can end up closer than that to the ground. The probe checks that real frames, timestamps, and calibration arrive; it does **not** assert that a marker or other visual detail is present in every frame. Watch RViz during takeoff for a meaningful view. On the test host, the GUI initially failed to paint correctly without `/dev/dri`; the [performance guide](performance.md) records the measured difference and the optional `--dri` run mode.
