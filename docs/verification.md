# Verification and evidence

PR checks build the desktop image, run scenario/bridge/frame unit tests, run one default headless flight and camera probe, and build the ROS companion image on a native ARM64 runner. The weekly/manual matrix repeats the flight on all four vehicles. The separate Offboard-loss test takes off, pauses the adapter process, and checks that PX4 leaves Offboard under `COM_OF_LOSS_T=1` and `COM_OBL_RC_ACT=4`.

Pass criteria: PX4 action servers accept a ready mission, the tree returns success, PX4 reports landed and disarmed, the configured Gazebo world appears in actual topics, and each expected camera produces nonempty Image/CameraInfo frames with valid dimensions, focal length, frame ID, and advancing timestamps. The base model expects no camera. `tools/demo verify` applies the same checks locally.

Record elapsed mission time, `docker stats --no-stream`, camera frame counts/rate, and Gazebo `/world/<name>/stats` real-time factor when comparing variants or container layouts. There is no performance threshold until a baseline is measured. Keep logs and image digests with each result. A successful source build alone does not establish flight or camera correctness.
