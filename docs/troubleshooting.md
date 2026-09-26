# Troubleshooting

- **PX4 never connects:** inspect the XRCE Agent process and `/fmu/out/vehicle_status_v1`; both PX4 and ROS use `ROS_DOMAIN_ID=0` by default in the container. PX4 v1.17 SITL starts its XRCE client from its init script. The pinned PX4 build publishes versioned status and position topics. The Agent is built against Jazzy's FastDDS libraries with its optional logger disabled; use `px4-uxrce_dds_client status` and `ros2 topic info -v /fmu/out/vehicle_status_v1` to check the link and DDS publisher.
- **Offboard request rejected:** wait for valid local position and armable state, then check adapter logs. The adapter prestreams setpoints before switching mode. Check the `COM_OF_LOSS_T` and `COM_OBL_RC_ACT` values in PX4 logs.
- **Mission stops after an action:** the adapter's handoff is five seconds. Inspect the action result and PX4 nav state; a stalled tree should cause Land through the configured failsafe.
- **Camera topic absent:** inspect `gz topic -l` for the selected model, check the runtime bridge mapping at `/tmp/edra-bridge.yaml` in the container, and ensure headless rendering works on the host graphics stack.
- **Camera frames empty or wrong frame:** run `tools/demo camera`; compare actual `Image.header.frame_id`, `CameraInfo`, and source SDF. Never change the expected frame string just to hide a real mismatch.
- **GUI fails:** use a working X11 session and `xauth`; run headless `tools/demo verify` first to isolate graphics display from simulation behavior.
- **Build fails:** save the first error and image/base digest. The PX4 checkout, `px4_msgs` checkout, and XRCE Agent commits are fixed in Dockerfiles. Do not replace them with their mutable main branches.
