# Target map

A camera sees the same pad many times, a little differently each time. The node `target_map` keeps **one entry for each real target**: its place in the frame `mission`, how sure that is, when it was last seen, and whether a landing may begin. It reports; the mission decides. It commands nothing.

A remembered place is good for flying there. It is **no permission to land**: for that, the drone watches the target again, from above, now.

## Smallest example

A scenario asks for the map with a `target_map` block. Without one, the node does not run.

```yaml
perception:
  kind: aruco
  dictionary: DICT_4X4_50
  target_id: 7
  marker_size_m: 0.5
target_map: {}   # the default numbers
```

```xml
<BeginMission/>
<TargetMapUsable/>
<Takeoff height="3"/>
<GoTo frame="mission" x="4" y="0" z="3"/>              <!-- fly where a target can be seen -->
<NextTarget target="{pad}"/>
<TargetPlace target="{pad}" remembered="true" x="{x}" y="{y}" z="{z}"/>
<Script code="above := z + 2"/>
<GoTo frame="mission" x="{x}" y="{y}" z="{above}" tolerance="0.15"/>
<Hold duration="7"/>                                   <!-- watch it -->
<TargetPlace target="{pad}" x="{x}" y="{y}" z="{z}"/>  <!-- fails if a landing may not begin -->
<MarkTarget target="{pad}" mark="visited"/>
```

The whole mission is [`targets.xml`](../src/reference_missions/trees/targets.xml). Run it with `tools/demo up target_map`, then `tools/demo mission`.

**Arrive closely.** `GoTo` is content 0.4 m from its goal unless it says otherwise, and the drone must be within `above_m` (0.5 m) of the target to watch it. A remembered place can be 0.3 m off, so approach it with a `tolerance` of 0.15 m. With a place more than 0.35 m off, the watch may not count: read the place again after a short hold and go there once more.

Mark a target that was landed on before the next takeoff. A position jump during the landing is noted with such a mark, as not `verified`.

## Nodes

| Node | Succeeds | Ports |
|---|---|---|
| `TargetMapUsable` | if the map is usable. Ask after `BeginMission` and before `Takeoff` | |
| `NextTarget` | with the nearest target that has no mark | out `target`; in `leave_out`, such as `"2;5"`, to put targets off without a mark |
| `TargetPlace` | with the place, **only if a landing may begin now** | in `target`; out `place`, `x`, `y`, `z`, `age` (s since last seen) |
| `TargetPlace remembered="true"` | with the last known place, for flying there | the same |
| `MarkTarget` | when the map has taken the mark | in `target`, `mark`: `visited` (for good), `skipped`, or `none` (takes a skip back) |

`TargetPlace` judges again each time it is asked, with the newest news of the drone. A permission is never stored.

The list is also the topic `targets` (`target_interfaces/TargetList`), at least five times a second, and the service is `targets/mark`. Other packages need only `target_interfaces`.

## What a target seen only in passing is worth

Good enough to fly there, and no more. In the simulator the drone's own position, tilt and heading were as good as the map assumes (95 % of sightings: 0.05 m, 0.5°, 1.2°). The detector was not, at the edge of the image: with a corner of the marker within a few pixels of the border, it reported the marker about 15 % too far away, up to 0.67 m off, and said it was sure. That was 8 of 3057 sightings in two flights, at the moments a target comes into view. So a place from passing flight can be 0.3 m off. Sideways the map states more than that while the drone moves fast; in height it states less than 0.1 m, which is too little. Watching from above corrects the place.

## When may a landing begin

All of this: the target was watched from above for about 5 s since the drone arrived over it and since the last position jump; it was seen in enough images, the last one at most 1 s ago; 95 % of errors are within 0.15 m sideways and in height; the drone is within the detector's reliable range, in the air, not landing, and knows its position; the target is not visited and cannot be taken for a visited one. No time involved is from the future.

**Clocks.** The camera, the drone and the map should run on one clock, or on clocks that are kept equal. A time more than 0.25 s after the map's clock never allows a landing. If a clock is set back, every target must be watched again, and the map goes on by itself.

## Settings

In the scenario or the mission file, without a rebuild. The scenario wins over the mission, and a class over `default`. A name that does not exist is an error. The full set of numbers is in the run record, `.runtime/scenario.json`. A number that makes a landing easier than the default gives a warning at the start.

```yaml
target_map:
  detections: /perception/aruco/optical   # one detector
  targets:
    default: {apart_m: 2.0}
    "DICT_4X4_50:7": {watch_s: 8.0}       # by class_id of the detections
  position_errors: {heading_deg: 5.0}     # what the map believes about the drone
```

| Per class | Default | Meaning |
|---|---|---|
| `apart_m` | 2.0 | Smallest distance between two targets. Half of it decides which target a sighting belongs to. Set it to the real smallest distance: the larger it is, the better the map bears a drifting position |
| `near_m`, `far_m` | 1.0, 6.0 | Where the detector is reliable |
| `confirm_looks`, `confirm_within_s`, `look_apart_s` | 4, 3.0, 0.2 | A target is listed after this many looks in this time, each this far apart |
| `forget_after_s` | 30 | Something seen less often than that is forgotten |
| `watch_s`, `watch_looks`, `watch_looks_found`, `watch_gap_s` | 5.0, 10, 7, 1.5 | How long to watch (80 % of it is enough), how many looks, how many must show it, and the longest pause |
| `found_share` | 0.7 | In how many images a visible target is found. `0`: an image without it means nothing, which gives up most of the protection against things that are only now and then taken for a target |
| `above_m` | 0.5 | Sideways distance within which the drone is above a target |
| `last_seen_s` | 1.0 | Oldest last sighting for a landing |
| `sideways_m`, `height_m` | 0.15, 0.15 | Largest 95 % error for a landing |
| `sighting_max_m` | 0.35 | A sighting less sure than this (one sigma) is not used |
| `visited_gate_m` | 1.0 | A sighting farther away never belongs to a visited target |
| `doubt_share` | 0.85 | Closer than this share of `apart_m` to a visited one, it may be that one |

| `position_errors` | Default | Meaning |
|---|---|---|
| `tilt_deg`, `heading_deg` | 0.5, 3.0 | How well the tilt and the heading of the camera are known |
| `delay_s` | 0.12 | How far the position runs ahead or behind while the drone moves |
| `drift_m` | 0.03 | Per √s: how fast an unseen place gets less sure |
| `jump_m` | 0.5 | How far off a place may be after a position jump |

A detector needs about 3 results a second, or a longer `watch_s`.

## When it refuses

The mission log and the mission's failure reason have the text.

| Text | What to do |
|---|---|
| no target list has arrived | Give the scenario a `target_map:` block. If it has one, read the log of `target_map` |
| the target map has sent nothing for more than 1 s | The node stopped; its log says why. It starts again, but is usable only from the next mission on |
| started in the middle of the mission | Start the mission again |
| images arrive with times far from the clock | Set the computers to the same clock. The log of `target_map` says by how much they differ |
| seen … s after this moment / two clocks differ | A clock was set back: watch the target again. If it stays, set the computers to the same clock |
| no image from above for … s | The detector paused or is too slow. Stay above the target |
| nothing heard from the drone | `flight/state` is missing: is the flight node running? |
| the mission is over | Marks and landings end with the mission. The list can still be read |
| there is no target / no target is left | Fly where it can be seen. It needs 4 looks in 3 s to be listed. Check `target_map.detections` and that the detector runs |
| not watched long enough / last seen … s ago | Hover above it, within `above_m`, for `watch_s` |
| images arrive … s after they were taken | Use a faster detector or a smaller image, or set the clocks alike |
| not seen often enough | Look at the camera image: light, size of the marker, something in the way |
| the drone is … m from it | Watch from between `near_m` and `far_m` |
| not sure enough where it is | Watch longer or from lower. If it stays, the detector's uncertainty is too large for the limits |
| it may be a visited one | It is too close to a visited target. If the two really are that close, `apart_m` is wrong |
| already visited | `visited` cannot be taken back in a mission |
| the position has jumped / does not know its position | Watch the target again once the position is good |

## What it cannot do

It cannot tell that a detector's stated uncertainty is too small, reject what looks like a target from everywhere, follow a target that moves, or notice that the position is off by a whole distance between two targets. Two confirmed entries close to each other stay two: merging them, for identical pads close together, is not built.

## What carries over to a real drone

| Carries over | Must be checked or measured first |
|---|---|
| The map, its messages and the BT nodes: they use no simulator | |
| Every detector that follows the [rules for detections](detections.md) | That its uncertainty is true. The map cannot notice if it is too small |
| The refusals, and that the map commands nothing | The image times and the camera mount, which decide where a sighting lands |
| The settings and their run record | Every number. `position_errors` is a belief about the drone, not a measurement of it |
| | The computer's load, and the detector's rate on it |

The numbers come from generated flights and a simulator. They say nothing about how often a real landing succeeds. The map's places move with the drone's own position error: if that drifts, so do they, until the target is seen again.
