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
detector accepts as seen is its own decision: a candidate that it rejects is not reported. A
detector that cannot tell a distance has no position, so it does not use these messages.

**To read a detection**, check the uncertainty before using a value. Every comparison such as
`variance < limit` is false for an unknown orientation, and calculating with its quaternion
gives not-a-number or an error, never a plausible wrong heading.

The same detections in `base_link` are on `/perception/<detector>/body`, with the same time.
Their uncertainty does not include the camera mount. While the mount transform is missing, that
topic is silent and `optical` goes on.

## Write a detector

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

If an image cannot be judged, raise an error. The image then stays unanswered.
`aruco_perception/spot.py` is a complete example of about 60 lines: it finds bright round spots
of a known diameter and knows where they are, but not which way they face.

Give the uncertainty a reason, such as "the box is right to 2 pixels", and calculate what that
means in metres at this distance. Then compare it with truth, as below: about 95 % of the true
errors should lie inside the 95 % region. Fewer means that the detector claims too much.
