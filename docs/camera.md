# Camera path

Gazebo publishes the stock model's RGB, CameraInfo, and optional depth streams. A runtime
bridge maps discovered paths to stable ROS topics; the observer and RViz consume those
topics. The optional ArUco observer estimates poses for inspection. Camera data cannot
affect flight actions in this milestone.

The public contract is `sensor_msgs/Image` plus calibrated `sensor_msgs/CameraInfo`,
coherent simulation timestamps and `camera_optical_frame` (right/down/forward).
The bridge overrides the stock Gazebo header with this optical frame, and `camera_frames`
publishes the audited static transform from body `base_link` (forward/left/up).
Stock camera translations and rotations are in `reference_missions/config/cameras.yaml`.
They include the sensor pose and subtract the merged base model's 0.24 m offset:
the SDF camera include pose and fixed joint anchor are different frames.
Front RGB and downward RGB have different mounting transforms. Depth/RGB use the same
mounting pose on this stock sensor but have different intrinsics and resolutions.

A real source must publish its actual calibration and a matching optical transform.
A Raspberry Pi source can supply the same topics using the Pi stack or
[`camera_ros`](https://github.com/christianrauch/camera_ros) with libcamera.
See the [Pi camera documentation](https://www.raspberrypi.com/documentation/computers/camera_software.html).
Its Docker device access and camera-stack compatibility remain unvalidated until hardware
is selected. Perception uses [OpenCV 5 and NumPy 2](dependencies.md#python-vision-stack-qualification).

## ArUco observation example

From the repository root, after building the current image:

```bash
tools/demo gui aruco_inspection       # auto-selects accessible DRI; does not fly
# Front-camera fixture with nonzero spawn: replace aruco_inspection with aruco_front_inspection.
tools/demo camera
tools/demo mission                    # hover above the marker, then land
tools/demo down
```

`/perception/aruco/optical` and `/perception/aruco/body` contain standard
`vision_msgs/Detection3DArray` observations at the original image timestamp.
`/perception/aruco/markers` supplies RViz geometry; `/diagnostics` reports observed,
missing, stale, mismatched calibration or rejected/ambiguous poses. The bounded worker
keeps only the latest image, pairs CameraInfo within 50 ms, checks calibrated PnP
reprojection/positive depth, and rejects ambiguous orientations or duplicate target IDs.
Diagnostics also list the last processed image’s visible marker IDs, including distractors. Marker size means the
coded square, excluding its white margin. Scores are identification indicators rather
than calibrated probabilities; pose covariance is not estimated.

Known marker placement is used to construct the scene, never to generate observations.
Missing observations do not command flight. World-frame fusion and flight based on
these observations remain separate work items.

Run `tools/demo evaluate-aruco` concurrently with `tools/demo mission` in
`aruco_inspection` to compare body observations with the evaluation-only Gazebo
PosePublisher. The evaluator interpolates stamped truth with gaps no larger than 50 ms;
it never substitutes estimator position for truth. A local 2 m hover comparison aligned
196 observations: position error p95 was 0.021 m and orientation error p95 was 6.53 degrees,
with no unmatched observations. Empty frames include startup/landing and rejected poses;
this is one simulation fixture, not a hardware accuracy guarantee. The starter gate
requires 20 aligned poses, p95 position below 0.15 m and orientation below 15 degrees.

## Optional CPU detection example

The stock depth vehicle also publishes `/camera/depth/camera_info`. Its pinned Gazebo
source is the global `/camera_info` topic (explicitly selected by the scenario), while RGB
calibration comes from the scoped IMX214 sensor topic. The stock RGB and depth sensors
share the same SDF pose and optical transform but have different intrinsics, fields of
view and resolutions. Depth pixels are not directly aligned with RGB pixels; unproject
using depth calibration and reproject with RGB calibration when relating them. The probe
checks each stream against its own calibration dimensions and timestamps within 50 ms,
finite intrinsics/distortion, advancing timestamps and actual nonempty image data.

Build the baseline first, then its derived image. From the repository root:

```bash
tools/demo build
tools/demo build-yolo
REFERENCE_IMAGE=reference-starter:yolo tools/demo gui yolo_320
# For the other qualified input size, replace yolo_320 with yolo_640.
tools/demo yolo                      # verifies actual processed messages
tools/demo mission                   # hover and land; detections never steer flight
tools/demo down
```

`/perception/yolo/detections` carries `vision_msgs/Detection2DArray` with the original
image header and bounding boxes in original image pixels. Empty detections are valid.
Only class ID, confidence and 2D box fields are meaningful; the result's 3D pose is unused.
PyTorch uses two intra-op threads; this is not a two-core cap for the whole process.
OpenCV preprocessing, ROS and the simulator can use additional threads. The latest-frame
worker uses inputs of 320 or 640 and drops stale
inputs/results rather than accumulating a queue. `/diagnostics` exposes inference time,
simulation frame age, replacement/stale counts and wall-clock throughput. The example
does not claim recognition accuracy on synthetic Gazebo objects. Weights are downloaded
and hash-checked during image construction; runtime does not download them.

Gazebo camera rendering may need a usable EGL/OpenGL implementation even when the simulator has no visible GUI. The headless profile enables Gazebo headless rendering. A missing ROS topic may mean the sensor never rendered, the bridge selected the wrong Gazebo topic, or DDS QoS did not match. Use `gz topic -l`, `ros2 topic list -t`, and `tools/demo camera` in that order.

## What should be visible

In the saved RViz configuration, the live feed is the small **Camera image** panel on the left; the center is a 3D view for body/camera TF axes and ArUco pose markers when the perception scenario is active. On the 2026-09-29 Intel desktop run with `/dev/dri` exposed, RViz subscribed to `/camera/image_raw` with matching best-effort QoS. The stock downward camera captured the project marker while PX4 reported about 1 m of altitude:

![Downward stock camera view of the reference marker at about 1 m altitude](images/down-camera-at-1m.png)

The same camera may show only a uniform background when the aircraft is landed. Its stock SDF uses a 0.1 m near clip, and the camera can end up closer than that to the ground. The probe checks that real frames, timestamps, and calibration arrive; it does **not** assert that a marker or other visual detail is present in every frame. Watch RViz during takeoff for a meaningful view. On the test host, the GUI initially failed to paint correctly without `/dev/dri`; the [performance guide](performance.md) records the measured difference and the optional `--dri` run mode.

## Known fixtures and their limits

The downward fixture puts the 0.5 m coded ID 7 square at the configured spawn,
plus a 0.3 m ID 8 distractor. The front fixture spawns at world `(1,-2,0)`,
puts ID 7 at `(1,2,0.001)` and ID 8 at `(1.8,2,0.001)`, and holds for 20
simulated seconds. Offsets follow world ENU axes, not body heading. The adapter’s
fixed NED yaw points the front camera toward world +Y during this fixture.
Actual Gazebo model-pose queries verify placement separately from observations.

The front source-overlay test matched 377 observations to stamped Gazebo truth,
with position error p95 0.109 m (maximum 0.249 m) and orientation error p95 1.24 degrees; no poses
were unmatched. This is a simulated fixture at stock resolution, not a
hardware or arbitrary view-angle accuracy claim. Near-horizon views, small markers
and reduced resolution can give poor conditioning even when reprojection error is low.

Run-local distractor textures use unique basenames. Reusing `marker.png` across
model directories caused a rendered texture alias in the tested Ogre2 path;
file-level marker-ID tests alone did not catch it. Duplicate target identities are
rejected as ambiguous instead of publishing several conflicting target poses.


### Inspect the fiducial pose in RViz

From the repository root:

```bash
tools/demo gui aruco_front_inspection
tools/demo aruco --seconds 40 &     # listen for actual optical/body pose pairs
aruco_probe_pid=$!
tools/demo mission                 # explicit hover while the probe listens
wait "$aruco_probe_pid"
tools/demo down                     # after inspection and confirmed landing
```

The probe runs in the background while the mission command waits for completion.
The front fixture looks toward the target while hovering. RViz's left panel shows
the real image; the center shows TF axes and a green 0.5 m square at the estimated
body-relative target pose. Expand **Camera and body frames** to inspect the frame
list. The fixed frame is `base_link`, so this view describes geometry relative to
the aircraft, not localization in a world map.

![Clean-image RViz front camera and body-relative ArUco pose](images/front-rviz-aruco.png)

This 2026-10-01 clean Intel GUI check also received actual airborne MarkerArray
messages and optical/body observations, then confirmed landing. The saved
MarkerArray configuration uses Jazzy's `Topic` property; the previous `Marker Topic`
key left the display unsubscribed even while pose messages arrived. The view
focus includes the body and ground target. Image/pose transport tests alone had
not exposed this display configuration bug.


### Warmed CPU processing observation

On the same Intel desktop as the [graphics benchmark](performance.md), the clean
optional image used a headless marker scene and the same 360p front camera for
all three conditions. Each fresh container warmed for 30 wall seconds, then ran
one 60-second stationary-camera sample. A separate explicit mission subsequently
confirmed landing. This is a bounded processing qualification, not a repeated
flight-load benchmark or recognition-accuracy test.

| Condition | Detection2DArray wall Hz | Diagnostic inference median / p95 | Delivered frame-age median / p95 | Container CPU median | Docker memory median |
|---|---:|---:|---:|---:|---:|
| Camera, no inference | — | — | — | 317% | 954 MiB |
| CPU input 320 | 29.3 | 21.1 / 28.9 ms | 32 / 40 ms | 954% | 1414 MiB |
| CPU input 640 | 19.0 | 52.9 / 58.5 ms | 76 / 96 ms | 1005% | 1300 MiB |

100% CPU is one logical core. The inference durations are samples from the 2 Hz
diagnostics, not a full per-inference latency distribution. Frame age uses the
shared simulation clock. The 640 run replaced 631 pending frames during the
sample, confirming that the queue stays bounded; the 320 run discarded ten stale
inputs/results. All delivered arrays were valid empty results in this scene;
no object-recognition result is claimed. Deterministic ROS contract tests cover
nonempty boxes in original pixels, headers, pending-frame replacement and stale
results independently of the model.

The CPU increase includes the complete container, conversion and observation
workload. PyTorch's thread limit does not limit other native thread pools.
Preprocessing/thread-pool tuning is a specific follow-up for the optional
[inference-runtime experiment](https://github.com/edra-unb-fga/workspace-template/issues/34).
Docker-reported memory excludes some cache and is a different metric from the
benchmark harness's cgroup peak; these single runs do not establish a monotonic
input-size/memory relationship. Auxiliary clock coverage included initial DDS
discovery and is not used as an RTF result.

[Raw observations, resource samples and provenance](benchmarks/2026-10-01-cpu-inference.json)
record image `sha256:ccc20f028d3d6c84765c8338197e20cec4779e81736e0ddec9e9446f7a19d70e`,
application source `9f6b32a` and the launcher revision. A later numeric-normalization
regression is separately qualified in [verification](verification.md); these timings
are retained for the image actually measured.
