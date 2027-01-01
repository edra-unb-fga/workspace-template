# Watch a flight in RViz

`tools/demo gui <scenario>` opens RViz with the mission in it. The same picture works for a [recording](#view-a-recording) and for a [drone elsewhere](#rviz-on-another-computer). RViz only listens: closing it changes nothing in a flight.

The fixed frame is `map`, so the world stands still and the drone moves. Before PX4 knows its position there is no drone in the picture, and the text at the origin says why.

## What the picture shows

Every program publishes what it knows itself, in a standard message. So RViz and a recording of these topics need none of our message types. Other viewers of standard messages, such as Foxglove, should work too, but were not tried.

| In RViz | Topic | Type | From |
| --- | --- | --- | --- |
| Drone and frames | `/tf`, `/tf_static` | TF | Flight node, camera frames |
| Flown path (blue) | `/flight/odometry` | `nav_msgs/Odometry` | Flight node. RViz keeps the last 2000 places, 0.1 m apart |
| Goal (axes) | `/flight/goal` | `geometry_msgs/PoseStamped` | Flight node, while a `Takeoff` or `GoTo` runs. RViz keeps showing the last one |
| Search area (yellow), search lanes (green) | `/search/area`, `/search/lanes` | `PolygonStamped`, `nav_msgs/Path` | [`SearchArea`](target-map.md#search-an-area) when it starts, for late programs too. Drawn at the height of the start |
| Targets and state | `/view/markers` | `visualization_msgs/MarkerArray` | `mission_view`, see below |
| ArUco detections | `/perception/aruco/optical` | `vision_msgs/Detection3DArray` | The [marker detector](detections.md), one message for each image |
| Pad detections | `/perception/pads/optical` | `vision_msgs/Detection3DArray` | A detector of drawn pads, if one runs |
| Camera image | `/camera/image_raw` | `sensor_msgs/Image` | The camera called `camera` |
| Team | `/view/team` | `visualization_msgs/MarkerArray` | Nobody yet: [yours](#add-something-of-your-own) |

A detection is a grey box at the place, in the size and with the turn that the detector reports, while it sees the object. One without a known orientation is drawn only if the detector gives the [turn of its outline](detections.md#rules-for-detections). Otherwise RViz refuses it and marks the display red; a target made from it is still drawn.

**To see whether a detection lies on the real object,** add RViz's own `Camera` display: **Add**, **By topic**, `/camera/image_raw`, **Camera**, and under its **Visibility** untick what would cover the picture: **Drone and frames**, **Flown path** and **Goal**. It draws the scene over the picture. The view keeps the plain image, because `Camera` stays blank without `/camera/camera_info` or a known position.

`mission_view` turns the topics `targets` and `flight/state`, which RViz cannot draw, into markers:

- **Each target:** a dot, its number and class, and how long ago it was seen. The disc is as wide and as high as 95 % of the errors. It fades for 30 s after the last sighting.
- **Whether a landing may begin now:** green is yes. Orange is no, and the text says why. Grey is visited or skipped.
- **Above the drone:** phase, reason and battery. Orange when a pilot or PX4 took over, or the battery is low.

It runs with every scenario, also without a target map, commands nothing and keeps nothing. If it stops, its markers vanish after 1 s and the flight goes on.

## Add something of your own

**Send markers to `/view/team`.** The view already shows that topic, so no file changes. The [example workspace](../example_workspace/src/pad_watch/pad_watch/front_camera.py) does it: its `front_camera` writes beside the drone whether the front camera works. Four things to copy:

- a frame such as `base_link` or `mission`, with no time stamp and `frame_locked`, so that it stays in place;
- a `lifetime` of about 1 s, so that it disappears when your program stops;
- the default quality of service (reliable), as the view expects;
- your own `ns`, so that two programs do not replace each other's markers.

**A detector of your own** shows up without a change if it publishes on one of the two detection topics. For another topic, add the display `Detection3DArray` with that topic to a view of your own.

**For other displays, keep a view of your own.** Copy [`mission.rviz`](../src/reference_bringup/config/mission.rviz) to `config/<name>.rviz` in a package with `<edra_service>sim</edra_service>` that installs `config`, change it in RViz, save it there, and name it in the scenario:

```yaml
rviz_config: {package: our_views, name: pads}
```

The view may name any camera topic, such as `/front/image_raw`. The older view `{package: reference_bringup, name: camera}` still exists. It turns with the drone and shows only the camera, frames and ArUco markers.

## View a recording

Start this in `tools/demo shell` before the mission. It keeps everything the picture needs:

```bash
timeout --signal=INT 300 ros2 bag record -o /artifacts/flight --topics \
  /clock /tf /tf_static /flight/state /flight/odometry /flight/goal \
  /mission/state /mission/transitions /targets /search/area /search/lanes \
  /view/markers /view/team /perception/aruco/optical /perception/pads/optical \
  /camera/image_raw /camera/camera_info
```

Images are nearly all of its size: 3.5 minutes took 1.8 GiB with `--camera-resolution 360p`, and full size takes many times more. For a small file, leave out the last line and the backslash before it. Then, with no simulator running, from the repository's folder, in two terminals of a computer or container that has RViz and the `reference_bringup` package (of our images only `sim`):

```bash
ros2 launch reference_bringup inspect.launch.py run_record:=none
ros2 bag play artifacts/flight
```

Start RViz first. The recording brings its own `/clock`; one from a real drone has none, so play it with `--clock`. After jumping back in the recording, press **Reset** in RViz.

## RViz on another computer

For a real drone, record on its computer and look at the [recording](#view-a-recording) afterwards. ROS has no password: everybody in an open ROS network can command the drone, so its messages should not leave its computer.

In a closed network with nobody else in it, RViz can also run on another computer with the same `ROS_DOMAIN_ID`, with no run record and no simulated clock:

```bash
ros2 launch reference_bringup inspect.launch.py use_sim_time:=false run_record:=none
```

For a view of your own, use `rviz2 -d <file>`. Both clocks must agree, or RViz drops what looks too old. This was tried only with recordings and in simulation, not with a drone.
