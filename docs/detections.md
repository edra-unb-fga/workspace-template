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

`bbox` holds the same pose and the known size, or 0 for a size that is not known. What a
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


class GateNode(DetectorNode):
    def __init__(self):
        super().__init__('gate_observer', '/perception/gate')

    def detect(self, frame, info):
        # A 3x3 covariance means that the orientation is not known. With orientation=(x, y, z, w),
        # give a 6x6 one.
        return Findings([make_detection('gate', 0.8, position, covariance)])


def main():
    run(GateNode)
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

## Pads from their drawings

`pad_perception` says where a pad lies and which way it faces, from a picture of its drawing and its
real size. It does not look for pads: another detector gives it a box and a class for each one, such as a
[trained model](#boxes-from-a-trained-model). It
reports on `/perception/pads/optical` and `body` by the rules above, so the [target map](target-map.md)
takes it as it is.

```yaml
perception:
  kind: custom
  nodes:
    - package: pad_perception
      executable: pad_node
      parameters:
        classes: [pad_base, pad_target]
        drawings: [ref_pad_base.svg, ref_pad_target.svg]
        widths_m: [1.5, 1.0]
        heights_m: [1.0, 1.0]
target_map:
  detections: /perception/pads/optical
```

| Parameter | Meaning |
|---|---|
| `classes`, `drawings`, `widths_m`, `heights_m` | One entry for each pad. The drawings are [files in `scenarios/drawings/`](scenarios.md#pads-with-a-drawing) |
| `boxes_topic` | Default `/perception/pads/boxes`: `vision_msgs/Detection2DArray` |
| `level_frame` | Default `map`: a level frame. It gives the tilt of the camera, which makes the place much surer. `''` works without |

**The boxes** carry the stamp of the picture they were made from, and one array is sent for every
picture, also an empty one. A picture without boxes is not looked at. Each picture is looked at once, and
boxes that arrive after those of a newer picture are ignored. The best `class_id` of each box counts.
Box coordinates start at the outer edge of the first pixel of the camera's own picture, before any lens
correction. A box may be loose or tight by about 15 %.

Boxes are looked at from the best score down. When most of `max_age_s` has passed, the rest of the
picture's boxes are left out, so that what was found is still in time.

**Without a detection** in a picture that has a box: the drawing was not found in it, or the place was
doubtful. It is doubtful when two places fit about as well (as with one box over two pads that look
alike), or when the edges ask for another tilt than the level frame gives. A drawing that looks the same
after a half or quarter turn has an [unknown orientation](#rules-for-detections) every time, also when
the pad is seen well.

**On `/diagnostics`**, beside what every detector says:

| Value | Meaning |
|---|---|
| `rejected` | `class:why` for each box without a detection: `not_found`, `doubtful`, `no_time`, or `unknown_class` for a class not in `classes` |
| `tilt_known` | Whether the level frame gave the camera's tilt for this picture |
| `missing_input` | `pictures` or `boxes`: none for 5 s. `matching_stamps`: both arrive, but no boxes carry a picture's stamp |

**How it works.** `start.py` proposes places from features that the picture and the drawing share, and
from the box alone. `fit.py` moves each until the edges of the drawing lie on the edges in the picture,
using colours only inside the pad. `place.py` accepts or rejects the result and states how sure it is.
To try another way of finding a start, replace `start.first_poses`.

### Boxes from a trained model

`box_node`, also in `pad_perception`, runs a detector that you trained and exported to ONNX, and publishes the
boxes that `pad_node` reads. [`drawn_pads_detector`](../scenarios/drawn_pads_detector.yaml) flies the whole
chain: model, `pad_node`, [target map](target-map.md) and landing.

A model is two files in `models/` of your workspace, which `core` sees read-only as `/models`. No model is in
Git or in the images.

| File | What it holds |
|---|---|
| `pads.onnx` | A LibreYOLO26 or LibreYOLO9 detector, exported by LibreYOLO 1.10.0. It names its family, its classes, its input size and where the padding goes, and `box_node` reads them from it |
| `pads.yaml` | `sha256:` of that file and `confidence:`, the score a box must be above. Choose it on pictures that were not used for training |

There is no command to fetch a model. Put the file where your team can download it, commit `pads.yaml` (it pins
which model is meant), and download the file beside it:

```bash
curl -fL -o models/pads.onnx '<address of your file>'
tools/demo up drawn_pads_detector   # refuses a missing, damaged or unsuitable model
```

A team workspace keeps `models/**/*.onnx` in its `.gitignore`, and names its own model's classes in `pad_node`'s
`classes`. `tools/demo up` refuses a class there that the model does not have, and `pad_node` reports a box of a
class it does not look for as `unknown_class`. The model must take float32 pictures: export it without `half`.

| Parameter | Meaning |
|---|---|
| `model` | The ONNX file, such as `/models/pads.onnx` |
| `provider` | Default `CPUExecutionProvider`, the only one in the image. A provider that is missing stops the start; the CPU is never used in its place |
| `threads` | Default 1. Threads of ONNX Runtime and of OpenCV. A LibreYOLO26n at 320 took 22 ms a picture on one thread of a desktop PC; 2 and 4 threads took 18 and 17 ms and 1.5 and 2.4 times the processor time |
| `rate_hz` | Default 5. Pictures looked at in a second, by their stamps; always the newest one, the rest are left out. The target map counts a sighting at most every 0.2 s, and a descent wants one younger than 0.5 s |
| `max_age_s` | Default 0.5, as in the other detectors. A picture that is older, or has no time stamp, is not looked at; boxes that are older once the model has run are not published |
| `boxes_topic` | Default `/perception/pads/boxes` |

On `/diagnostics`, `box_detector` says `observed` or `missing`, `pictures_per_s`, `time_ms` for one picture,
`provider`, `threads`, `model`, `sha256` and `classes`. As in the other detectors, it says `stale` for a picture it
did not look at and `stale_result` when the model was too slow: raise `max_age_s` then, on a slow computer.

### Pad uncertainty against truth

Simulated and rendered pictures, boxes from truth:

| Pictures | Found | Reported but wrong | True place inside the 95 % region |
|---|---|---|---|
| 792 from simulated flights, seven drawings | 97.9 % | 1 | 99.2 % |
| 560 with blur, dark, sun or shadow, boxes shaken by 15 % | 86.1 % | 6 | 96.1 % |
| 330 rendered, hard: two drawings, 0.6 m and higher, small, cut or partly hidden | 69.4 % | 0 | 99.1 % |
| 384 without the named pad: empty ground, another pad, a mirrored copy | none reported | | |

Wrong means more than 10 cm off to the side from below 2 m, or 30 cm from higher. All seven wrong ones are one
drawing with little in it, a plain square with one stripe, at most 18 cm to the side. One of them was also placed
at a quarter of its distance, with an uncertainty of many metres that says so. Three more are off by these amounts
only in distance, all seen from 4.8 m or farther, at most 33 cm. The position inside the region by distance: 97.7 %
below 2 m, 98.4 % from 2 to 6 m, 100 % farther.

The limits were chosen on other pictures than these. One was changed, and the check for mirrored copies
added, after a first run on these. After a second run came another look a little nearer and farther when a place
does not explain the picture well: the outline may lie on the wrong edge of a wide rim, above all when the picture
cuts the pad. On 598 pads in pictures never used before it changed the wrong places, distance included, from 11 to 6
and the pads found from 70.1 to 69.9 %.

### What it cannot do

- **A far, blurred pad with a thin dark rim** looks smaller than it is when its rim cannot be told from
  the ground, and then seems farther away. The stated uncertainty grows with a poor fit, but not always
  enough.
- **A pad that slides out of the picture** can be placed too near just before it is gone. In two simulated
  landings this happened to the other pad for at most four pictures in a row, by about 45 cm, with a small stated
  uncertainty.
- **Drawings that differ only in small details** can be taken for each other. The box's class decides
  which drawing is tried. A mirrored copy is rejected when the drawing has no mirror axis.
- **A drawing with little in it**, such as a plain square with a stripe, is wrong more often than others.
- **A level frame that is off** by more than about 8 degrees gives no detection for a pad seen well. For a
  small or far pad the picture may not show it, and the place is then off as well.
- **Real cameras are not measured.** The pictures are simulated and rendered ones.
