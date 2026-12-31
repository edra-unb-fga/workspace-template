# Rules for detections

Every detector that looks at a camera image reports in the same form, whether it decodes a
marker or runs a learned model. A consumer needs to know these rules, not the detector.
The messages are standard: `vision_msgs/Detection3DArray` on `/perception/<detector>/optical`.

| Rule | In the message |
|---|---|
| **Time and frame are those of the image** | `header` is copied from the image, in the array and in each detection. Never the time of processing |
| **An empty array means: looked and saw nothing** | One array for every image that was looked at |
| **Silence means: did not look** | No calibration, a wrong frame, a broken or stale image: publish nothing, and say why on `/diagnostics` |
| **One detection for each object seen** | Also when several look the same. `class_id` says what it is. `id` stays empty: it would claim that two sightings are the same object, which one image cannot know |
| **A position always comes with its uncertainty** | `results[0].pose.covariance`, first three rows, in m². Never zero |
| **Orientation has its own uncertainty** | Last three rows, in rad², about the fixed axes of the frame. An uncertain orientation is no reason to drop a good position |
| **An unknown orientation is said to be unknown** | All four quaternion values are not-a-number, and the three variances are infinite |
| **The score is about the class only** | Above 0 and up to 1. It says nothing about the position |

`bbox` holds the same pose and the known size, or 0 for a size that is not known. When the orientation
is unknown because the object looks the same after a turn, `bbox` may still say how its outline lies
(`make_detection(..., outline=(x, y, z, w))`), so that RViz can draw it. It is one of several turns that look
alike: never take a heading from it. What a
detector accepts as seen is its own decision. A candidate that it rejects is not reported, and
`/diagnostics` says that there was one. A
detector that cannot tell a distance has no position, so it does not use these messages.

**To read a detection**, check the uncertainty before using a value. Every comparison such as
`variance < limit` is false for an unknown orientation, and calculating with its quaternion
gives not-a-number or an error, never a plausible wrong heading.

The same detections in `base_link` are on `/perception/<detector>/body`, with the same time.
Their uncertainty does not include the camera mount. While the mount transform is missing, that
topic is silent, also for an image with nothing in it. `optical` goes on, at up to 10 images a
second because each one waits for the mount.

## Deliberate errors in simulation

Run `tools/demo up target_map_errors`, then `tools/demo mission`. In every hundredth
image that shows a pad, the pad appears 40 cm further along the camera's x axis. That can restart
the watch and make the mission fail.
See `tools/demo logs --no-follow core` for each change: image time, number of the
image, marker in it, error and shift.

```yaml
target_map: {}   # or set detections to another detector's Detection3DArray topic
detection_errors: {kind: offset, x_m: 0.4, every: 100}
```

Only this optional block starts the relay. The map reads the same topic with `/with_errors`
appended. The original stays available. Use the default launch and an isolated simulator.
The relay requires simulated time and a clock reading. ROS cannot prove that no real vehicle
shares that clock.

- Use `offset` with `x_m` (use `every: 2` to alternate between two places), `duplicate` with
  `x_m` for a second sighting, `drift` with `x_m_s` from the start of the window, `drop` or
  `no_orientation`. A dropped last sighting leaves an empty array.
- By default every image changes. `every: 100, burst: 5` selects the images 96–100, 196–200, and
  so on; only images that show something count, and all markers in one change together. For a
  random share of the sightings use `share: 0.01, seed: 42` instead (default seed 0).
- `between_s: [2, 5]` limits changes to seconds 2 through just before 5. Time, also that of
  `drift`, starts with the first sighting. The log says when that was, and warns if the window
  ended with nothing changed. If image time goes back, counting starts again, with a warning.
- For replay, feed the same arrays in the same order to `Errors(plan, print).change(message)` in
  `tools/detection_errors.py`. It returns the array and the changes.

## Write a detector

Detectors and `camera_frames` refuse unknown startup settings. Restart to change a fixed
setting such as `max_age_s` or `optical_frame`. In your detector's `setup()`, use
`node_tools.parameters.fixed(self, name, default)` for each value you read just once.

`camera_tools.detector.DetectorNode` takes care of time, frame, calibration, stale images,
silence and diagnostics. A detector says what to look for in `setup()` and returns what it saw
from `detect()`. `make_detection()` refuses a detection without uncertainty:

```python
from camera_tools.detections import make_detection
from camera_tools.detector import DetectorNode, Findings, run


class PadNode(DetectorNode):
    def __init__(self):
        super().__init__('pad_observer', '/perception/pad')

    def detect(self, frame, info):
        # A 3x3 covariance means that the orientation is not known. With orientation=(x, y, z, w),
        # give a 6x6 one.
        return Findings([make_detection('pad', 0.8, position, covariance)])


def main():
    run(PadNode)
```

Every detection is checked again before it is published, also one made without
`make_detection()`. If one breaks a rule, the whole image stays unanswered and `/diagnostics` says
`rejected: detection 2: ...`. If an image cannot be judged, raise an error, with the same effect.

Three things that are easy to miss:

- **Colour:** `detect()` gets a grey image, because `encoding` is `'mono8'`. Set
  `encoding = 'bgr8'` in the class for a detector that needs colour.
- **Slow detectors:** a result is dropped when its image is older than `max_age_s` (0.5 s) by then,
  and `/diagnostics` says `stale_result`. Set the parameter higher for a slow model.
- **Drawing:** `show(header, detections)` also gets an empty list to clear the drawing. `header`
  is `None` then, unless an image was just answered.

`aruco_perception/spot.py` is a complete example of about 60 lines: it finds bright round spots
of a known diameter and knows where they are, but not which way they face.

Give the uncertainty a reason, such as "the box is right to 2 pixels", and calculate what that
means in metres at this distance. Then compare it with truth, as below: about 95 % of the true
errors should lie inside the 95 % region. Fewer means that the detector claims too much.

## ArUco uncertainty against truth

How often the true error lies inside the reported 95 % region. It should be about 95 %. Under
90 % would be too confident; the limits were chosen before looking at results. The formula was
tuned on other recordings and other rendered images than these:

| | Simulator: position | orientation | Rendered: position | orientation |
|---|---|---|---|---|
| **All** (1731 and 3848 detections) | 99.7 % | 97.9 % | 100 % | 99.7 % |
| Closer than 2 m | 97.4 % | 98.7 % | 100 % | 99.8 % |
| 2 to 4 m | 99.1 % | 100 % | 100 % | 99.7 % |
| 4 to 6 m | 99.8 % | 97.3 % | 100 % | 99.8 % |
| Farther than 6 m | 100 % | 98.4 % | 100 % | 99.6 % |
| Seen at 0 to 15° from the front | 100 % | 99.7 % | 100 % | 100 % |
| 15 to 40° | 99.6 % | 99.6 % | 100 % | 99.9 % |
| 40 to 60° | 98.5 % | 100 % | 100 % | 99.9 % |
| 60 to 65° | 100 % | 96.6 % | 100 % | 100 % |
| 65 to 70° | 100 % | 94.4 % | 100 % | 99.1 % |
| Over 70° (51 and 317 detections) | 100 % | **82.4 %** | 100 % | 97.5 % |

Simulator: 0.5 m markers, two flights, down camera at 640x360 and front camera at stock
resolution, software rendering, truth from the simulator at the time of each image. Rendered:
0.2 to 0.6 m markers, focal length 300 to 650 px, with blur and noise.

**Too confident:** the orientation in the simulator when the marker is seen at more than 70° from
the front. There, half of the errors are above 2°. Do not rely on it.

**Too careful:** the position nearly everywhere, most of all in rendered images. In the simulator
every side of a marker appears about 0.4 pixels inside the true one, at any distance. That makes a
marker look 1 to 3 % too far away. The error always goes the same way, so averaging over many
images does not remove it, and the reported position has to be wide enough to hold it. Also too
careful is the orientation close to the front, because either of two orientations may be true.

**How much this proves:** less than the counts suggest. The 1731 detections come from 668 images of
two flights, with up to four markers in one image and much hovering, so neighbouring ones show
nearly the same view and err together. The rendered images are independent of each other.

`tools/demo evaluate-aruco` reports the same comparison for a flight.

### Real cameras

The numbers above are for sharp simulated images. Real cameras are not measured, and noise, blur and
compression make corners worse. If one corner is really off by 0.5 to 1 pixel, only 60 to 90 % of the
orientations lie inside the reported 95 % region, depending on the views. Measure before relying
on it:

1. Calibrate the camera. Show it one flat marker of the exact size, at least 100 pixels wide, from
   many distances and angles, moving as in a flight.
2. Take `reprojection_error_px` from `/diagnostics` for each image, and calculate the square root
   of the mean of the squares. Multiply by 1.4. That is the error of one corner.
3. Set the observer's parameter `corner_error_px` to it (default 0.1). With 0.5 and 1 pixel of added
   noise, this brings the orientation from 89 and 80 % back to 99 %.

This does not find errors that all corners share, because they fit a wrong pose perfectly. Compare
some distances with a tape measure: if they are off by more than the reported uncertainty, change
the 0.4 pixels for the sides of the marker, in `geometry.py`.
