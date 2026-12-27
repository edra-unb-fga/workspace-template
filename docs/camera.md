# Camera path

Gazebo publishes the stock model's RGB, CameraInfo, and optional depth streams. A runtime
bridge maps discovered paths to stable ROS topics; the observer and RViz consume those
topics. The optional ArUco observer estimates poses for inspection. Camera data cannot
affect flight actions in this milestone.

The public contract is `sensor_msgs/Image` plus calibrated `sensor_msgs/CameraInfo`,
coherent simulation timestamps and `camera_optical_frame` (right/down/forward).
The bridge overrides the stock Gazebo header with this optical frame, and `camera_frames`
publishes the static transform from body `base_link` (forward/left/up). Startup reads it from
the [vehicle's](vehicles.md#cameras) model and records it in `.runtime/scenario.json`. It includes
the sensor's own pose in its part, and `base_link` is `shape.body_height_m` above the model's origin, 0.24 m on the x500.
Front RGB and downward RGB have different mounting transforms. Depth/RGB use the same
mounting pose on this stock sensor but have different intrinsics and resolutions.

### Transport and QoS

`docker/env.sh` upgrades the bare compose default `FASTDDS_BUILTIN_TRANSPORTS=UDPv4` to
`UDPv4?sockets_size=4MB`; unset or custom values (for example `UDPv4?sockets_size=8MB` or
`LARGE_DATA`) are left untouched. Linux's default 208 KiB `net.core.rmem_default`
otherwise drops fragments of the 675 KiB (360p) to 3.5 MiB (stock 1280×960) `Image`
samples whenever several subscribers receive them, and also drops the tiny `CameraInfo`
packets sharing those sockets. Fast DDS clamps the request to `net.core.rmem_max`
without a warning if the kernel limit is smaller.

The bridge publishes `Image` streams with `SENSOR_DATA` QoS (`BEST_EFFORT`, `VOLATILE`,
`KEEP_LAST(5)`). It publishes `CameraInfo` with the `ros_gz_bridge` default profile
(`RELIABLE`, `VOLATILE`) and `publisher_queue: 128` (`KEEP_LAST(128)`). A `BEST_EFFORT`
subscriber such as RViz or a detector still matches it. `camera_probe` and
`evaluate_aruco.py` subscribe to `CameraInfo` with `BEST_AVAILABLE`, `VOLATILE`,
`KEEP_LAST(128)` after discovering the publisher, so they negotiate `RELIABLE` against
the bridge and `BEST_EFFORT` against a real driver. `BEST_AVAILABLE` resolves when the
subscription is created, which is why the discovery wait comes first. The evaluator reads
`Image` with `BEST_EFFORT`, `VOLATILE`, `KEEP_LAST(32)`; detectors keep
`SENSOR_DATA` and buffer the 64 most recent `CameraInfo` messages.

A real source must publish its actual calibration and a matching optical transform.
A Raspberry Pi source can supply the same topics using the Pi stack or
[`camera_ros`](https://github.com/christianrauch/camera_ros) with libcamera.
See the [Pi camera documentation](https://www.raspberrypi.com/documentation/computers/camera_software.html).
Its Docker device access and camera-stack compatibility remain unvalidated until hardware
is selected. Perception uses [distro OpenCV 4.10 and NumPy 2](dependencies.md#python-vision-stack-qualification).

## ArUco observation example

From the repository root, after building the current image:

```bash
tools/demo gui aruco_inspection       # auto-selects accessible DRI; does not fly
# Front-camera fixture with nonzero spawn: replace aruco_inspection with aruco_front_inspection.
tools/demo camera
tools/demo mission                    # hover above the marker, then land
tools/demo down
```

`/perception/aruco/optical` and `/perception/aruco/body` contain the markers it sees, by the
[rules for detections](detections.md). `/perception/aruco/markers` supplies RViz geometry;
`/diagnostics` reports observed, missing, stale, mismatched calibration or rejected poses, and
lists the last processed image’s visible marker IDs, including distractors.

The observer's own parameters say what it looks for: `dictionary`, `marker_size_m`, and
`target_id` or a list `target_ids`. All of them have the same size, which means the
coded square, excluding its white margin. Every marker with a wanted ID gives one detection with
the class `<dictionary>:<ID>`, also when several have the same ID. The score is always 1: a
decoded ID is not a guess. In a scenario, `kind: aruco` takes one `target_id`; for several, start
`aruco_node` as a `kind: custom` node with `target_ids`. That list then counts alone and must
include `target_id`, which the evaluator looks for; nothing checks this.

For a fisheye lens, publish `CameraInfo.distortion_model = equidistant` with the four
OpenCV fisheye coefficients in `d` (four zeros for an ideal equidistant lens).
The ArUco observer decodes the original image and straightens only the four corners
for pose fitting. It rejects rays outside the forward projection or with a failed
inverse. Reprojection error and corner uncertainty stay in original image pixels.
No mission setting changes. The spot example does not support this model.

The bounded worker keeps only the latest image, pairs CameraInfo within 50 ms, refines marker
corners to subpixel precision and fits the pose to them. A marker is rejected only when no pose
in front of the camera fits its corners within 2 pixels; `/diagnostics` lists it as
`rejected_marker_ids`.

**Where its uncertainty comes from.** The error of the corners in the image is carried to the pose
through the camera model. So distance, angle and size in the image count by themselves. Three
errors are counted: each corner by itself (`corner_error_px`, to be measured for a
[real camera](detections.md#real-cameras)), larger on small markers and along the sides of a corner
that looks flat or sharp; all four sides a little inside
the true square, which makes the marker look too far away; and half a pixel for the whole image,
because a calibration does not say whether it counts from the centre or the edge of a pixel. A flat
marker seen from the front fits two orientations almost equally well. The more plausible the second
one is, the larger the reported uncertainty of the orientation; the position stays good. A wrong
marker size, a wrong calibration or camera mount, and motion blur are not included. See
[how it compares with truth](detections.md#aruco-uncertainty-against-truth).

Known marker placement is used to construct the scene, never to generate observations.
Missing observations do not command flight. World-frame fusion and flight based on
these observations remain separate work items.

Run `tools/demo evaluate-aruco` concurrently with `tools/demo mission` in
`aruco_inspection` to compare body observations with the evaluation-only Gazebo
PosePublisher. It also reports how many of the true errors lie
inside the reported 95 % region, per distance and angle, as `reported_uncertainty`. That is
information, not a limit. The evaluator subscribes to `/evaluation/vehicle_pose`, `/flight/state`,
`/camera/image_raw`, `/camera/camera_info`, `/perception/aruco/body`, and `/diagnostics`.
It interpolates stamped truth with gaps no larger than 50 ms (never substituting estimator
position for truth) and computes timestamp-aligned visible-target eligibility independently
from the observer.

For each received camera frame timestamp `t_img` in positive-control mode
(`evaluation.expect_target: true`), the evaluator associates a valid calibrated
`CameraInfo` (matching dimensions/frame within 50 ms) and interpolated vehicle truth,
projects the 4 world-ENU coded square corners through `base_link` (`shape.body_height_m` above the
root-model origin) and the camera's recorded `extrinsics` into `camera_optical_frame`, and marks `t_img`
eligible iff all five conditions hold:

1. All 4 corners lie in front of the camera at stand-off depth `z >= 0.4 m`.
2. Marker normal faces the camera within `<= 60` degrees incidence.
3. All 4 projected corners fall inside `[0, width] x [0, height]` with an explicit margin of
   `max(12 px, 4% of min(width, height))`.
4. Minimum projected marker edge length is `>= 24 px` (resolvable at 360p).
5. The vehicle is airborne at `t_img`: `/flight/state` says that it is armed and not known to be
   on the ground, and ground truth is at least 5 cm above where it last stood.

Target observations and pose error samples are deduplicated by observation header timestamp
(zero duplicate credit) and matched 1-to-1 against eligible timestamps within `<= 1 ms` to
compute `visible_target_recall = matched_eligible_frames / eligible_frames`. The starter
positive-control gate requires `truth_coverage >= 0.8`, `observer_frame_ratio >= 0.25`,
`eligible_frames >= 20`, `visible_target_recall >= 0.95`, at least 20 unique aligned poses,
p95 position error `< 0.15 m`, and p95 orientation error `< 15` degrees.

The recall gate follows the camera mount: one value when the optical axis is within 60° of
body `+X` (front), another for every other mount (down). `--min-visible-recall` overrides both.
Both are 0.95, each from at least three software-rendered runs with at least 400 eligible frames:

| Camera, fixtures, resolution | Recall |
|---|---|
| Down, `aruco_inspection` and `aruco_poses`, 360p | 0.998 to 1.0 (eight runs) |
| Front, `aruco_front_inspection`, stock | 1.0 (four runs) |

Recall says whether the marker was seen, also when its orientation is uncertain. It does not show
how exact the corners are: on the same images without corner refinement it stays 1.0, while the
95th percentile of the position error rises from 0.03 to 0.04 m, 0.08 to 0.13 m and 0.08 to 0.10 m
(`aruco_inspection`, `aruco_poses`, front). That still passes every limit. The unit tests check
the refinement.

The 0.95 gate tolerates about one missed frame in twenty. It does not cover other hosts,
real lenses, motion blur or lighting. To repeat a measurement, require the frame count on
the command line, with a window long enough for the mission:

```bash
tools/demo up aruco_poses --camera-resolution 360p    # aruco_front_inspection: stock
tools/demo evaluate-aruco --seconds 110 --min-eligible-frames 400 &   # front: 120
evaluation_pid=$!
tools/demo mission
wait "$evaluation_pid"
tools/demo down
```

The front fixture needs stock resolution: at 16:9 its flat ground marker yields no eligible
frame (0 of 2017 camera frames at 360p), so the evaluator fails on the frame count.

Negative-control verification uses `scenarios/aruco_absent.yaml`, which runs the downward
ArUco observer (`target_id: 7`) in the marker-free stock `default` world with a visible
non-target distractor (`id: 8`, `DICT_4X4_50`) centered under the hover point and
`evaluation: {ground_truth: true, expect_target: false}`. `aruco_absent` relies on the
marker-free stock `default` world, while `tools/prepare_sim.py` guards against
`reference_marker` includes (by `<name>` or `<uri>model://reference_marker</uri>`) and
inline `reference_marker` models when `expect_target: false` and rejects distractor
`(dictionary, id)` collisions with `perception` (enforced in `tools/scenario.py` as well).
In negative-control mode, the evaluator gates on healthy camera/observer streams
(`camera_frames >= 20`, `observer_frame_ratio >= 0.25`, `received_frames >= 20`),
requires all configured same-dictionary `expected_distractor_ids` to appear in
`observed_visible_marker_ids` (so a black camera or dead detector cannot pass), requires
`target_id` to stay absent from `observed_visible_marker_ids` when
`max_false_positive_frames == 0` (catching pose-rejected false decodes), and requires
`false_positive_frames == 0` (`target_detection_frames <= max_false_positive_frames`),
without requiring pose accuracy or `eligible_frames`. Downstream [Issue #31](https://github.com/edra-unb-fga/workspace-template/issues/31)
evaluators inherit this same visible-target recall and absent-target negative-control contract.

## Depth camera contract and upcoming synthetic reference-pad detection

The stock depth vehicle also publishes `/camera/depth/camera_info`. Its pinned Gazebo
source is the global `/camera_info` topic (startup reads it from the model), while RGB
calibration comes from the scoped IMX214 sensor topic. The stock RGB and depth sensors
share the same SDF pose and optical transform but have different intrinsics, fields of
view and resolutions. Depth pixels are not directly aligned with RGB pixels; unproject
using depth calibration and reproject with RGB calibration when relating them. The probe
checks each stream against its own calibration dimensions and timestamps within 50 ms,
finite intrinsics/distortion and advancing timestamps. It checks color encodings
(`rgb8`, `bgr8`, `rgba8`, `bgra8`) separately from depth (`32FC1`, `16UC1`).
Rows may include padding. Each row must fit the encoded pixels and the buffer
must contain exactly `step * height` bytes.

The ArUco observer also accepts `mono8` at one byte per pixel. It checks layout
before replacing the pending image and again before decoding. The RGB probe
requires a color encoding.

[Issue #31](https://github.com/edra-unb-fga/workspace-template/issues/31) tracks
2-class synthetic reference-pad detection (`ref_pad_target` and `ref_pad_base`)
and a shared LiteRT/NCNN manifest.

Gazebo camera rendering may need a usable EGL/OpenGL implementation even when the simulator has no visible GUI. The headless profile enables Gazebo headless rendering. A missing ROS topic may mean the sensor never rendered, the bridge selected the wrong Gazebo topic, or DDS QoS did not match. Use `gz topic -l`, `ros2 topic list -t`, and `tools/demo camera` in that order.

## What should be visible

In the saved RViz configuration, the live feed is the small **Camera image** panel on the left; the center is a 3D view for body/camera TF axes and ArUco pose markers when the perception scenario is active. On the 2026-09-29 Intel desktop run with `/dev/dri` exposed, RViz subscribed to `/camera/image_raw` with matching best-effort QoS. The stock downward camera captured the project marker while PX4 reported about 1 m of altitude:

![Downward stock camera view of the reference marker at about 1 m altitude](images/down-camera-at-1m.png)

The same camera may show only a uniform background when the aircraft is landed. Its stock SDF uses a 0.1 m near clip, and the camera can end up closer than that to the ground. The probe checks that real frames, timestamps, and calibration arrive; it does **not** assert that a marker or other visual detail is present in every frame. Watch RViz during takeoff for a meaningful view. On the test host, the GUI initially failed to paint correctly without `/dev/dri`; the [performance guide](performance.md) records the measured difference and the optional `--dri` run mode.

## Jetty wide-angle experiment

In an isolated Ogre2 world, a `wideanglecamera` with lens type `equidistant`,
`scale_to_hfov=true`, 104° horizontal field of view and a 512-pixel environment
texture produced a curved image. At 640×480 a horizontal bar crossed row 90 at
the centre and row 122 at column 40. An ordinary camera kept it at row 127.
`ros_gz_bridge` delivered both RGB and calibration. **The calibration needs correction
before use.** Gazebo supplied focal lengths of 277 px, principal point (160, 120)
and five zero coefficients. ROS reported `plumb_bob`. For this ideal lens the expected
calibration is `equidistant` with four zeros, focal lengths of 640 / radians(104)
≈ 352.6 px and centre near (320, 240).

With llvmpipe and 4 MB Fast DDS sockets, both cameras delivered 30 frames per
simulated second. Over seven wall seconds each, the wide-angle run averaged
27.1 frames/s and 3.74 CPU cores, the ordinary camera 28.1 frames/s and 1.08 cores.
These counts include the simulator, bridge and subscriber in a minimal scene without
PX4. The ordinary camera bridge crashed on shutdown after the sample. No vehicle or
mission enables this experimental camera.

## Known fixtures and their limits

The downward fixture puts the 0.5 m coded ID 7 square at the configured spawn,
plus a 0.3 m ID 8 distractor. The front fixture spawns at world `(1,-2,0)`,
puts ID 7 at `(1,2,0.001)` and ID 8 at `(1.8,2,0.001)`, climbs to 2.4 m and holds
for 20 simulated seconds. `aruco_poses` is the downward fixture with a yawed marker and a
route through offset positions up to 3.8 m, so recall is not judged from one hover pose. Offsets follow world ENU axes, not body heading. The `hover`
mission turns the drone north, so the front camera points toward world +Y during this fixture.
Actual Gazebo model-pose queries verify placement separately from observations.

The front source-overlay test matched 377 observations to stamped Gazebo truth,
with position error p95 0.109 m (maximum 0.249 m) and orientation error p95 1.24 degrees; no poses
were unmatched. This is a simulated fixture at stock resolution, not a
hardware or arbitrary view-angle accuracy claim. Near-horizon views, small markers
and reduced resolution can give poor conditioning even when reprojection error is low.

Run-local distractor textures use unique basenames. Reusing `marker.png` across
model directories caused a rendered texture alias in the tested Ogre2 path;
file-level marker-ID tests alone did not catch it.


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
MarkerArray configuration uses the `Topic` property; the previous `Marker Topic`
key left the display unsubscribed even while pose messages arrived. The view
focus includes the body and ground target. Image/pose transport tests alone had
not exposed this display configuration bug.


See [roadmap](roadmap.md) and [verification](verification.md) for active perception gates and upcoming synthetic reference-pad detection work.
