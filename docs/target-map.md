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
target_map:
  detections: /perception/aruco/optical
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

**Arrive closely.** `GoTo` is content 0.4 m from its goal unless it says otherwise, and the drone must be within `above_m` (0.5 m) of the target to watch it. A remembered place can be 0.3 m off, so approach it with a `tolerance` of 0.15 m. With a place further off, the watch may not count. So the whole mission reads the place again after 2 s above it and goes there once more.

A pad that stays refused is not handled here: the mission then fails, and the drone lands where it is, on or beside the refused pad.

Mark a target that was landed on before the next takeoff. A position jump during the landing is noted with such a mark, as not `verified`.

## Nodes

| Node | Succeeds | Ports |
|---|---|---|
| `TargetMapUsable` | if the map is usable. Ask after `BeginMission` and before `Takeoff` | |
| `NextTarget` | with the nearest target that has no mark | out `target`; in `leave_out`, such as `"2;5"`, to put targets off without a mark |
| `TargetPlace` | with the place, **only if a landing may begin now** | in `target`; out `place`, `x`, `y`, `z`, `age` (s since last seen), `watch` |
| `TargetPlace continue_watch="{w}"` | when the same watch permits descent, even closer than `near_m` | in `target`, `continue_watch`, same outputs |
| `TargetPlace remembered="true"` | with the last known place, for flying there | same place and age outputs, no watch |
| `KeepAboveTarget` | when its first child, the flight, does. Stops it, climbs with the second child and fails if [the camera comes too close](#approach-a-target) above the target | in `target`, `min_m`, `back_to_m`; out `x`, `y`, `z`: where the second child, a `GoTo` in `mission`, climbs to |
| `DescendToTarget` | ready for `Land` after [following the pad down](#the-last-metres) | in `target`, `continue_watch`, `land_height_m`, optional `action_name` (default `flight/go_to`) |
| `MarkTarget` | when the map has taken the mark | in `target`, `mark`: `visited` (for good), `skipped`, or `none` (takes a skip back) |
| `SearchArea` | after flying lanes over a rectangle, see below | |

`TargetPlace` judges again each time it is asked, with the newest news of the drone. A watch number alone gives no permission. It ends by itself when the last sighting is too old or the place is no longer sure enough, whichever comes first, also between two lists. The position on the list can lag behind the drone. Before handing over to `Land`, `DescendToTarget` checks the distance to the pad using the latest mission pose.

The list is also the topic `targets` (`target_interfaces/TargetList`), at least five times a second, and the service is `targets/mark`. Other packages need only `target_interfaces`.

## Approach a target

[ApproachTarget](../src/reference_missions/trees/approach.xml) is a subtree in
`reference_missions`. In another package, add `packages: [reference_missions]` to
the mission file and an execution dependency on that package. Call it while airborne
with a usable map and a target ID from `NextTarget`.

```xml
<Sequence>
  <SubTree ID="ApproachTarget" target="{pad}" operating_m="{takeoff_m}"
           watch_s="{watch_s}" land_height_m="{land_height_m}"/>
  <Land/>
</Sequence>
```

The first goal is 2 m above the remembered surface. A positive `operating_m`
in the mission frame sets a floor for that goal. It defaults to zero.
Choose a clear route to it. After 2 s the tree reads the map again, centres 2 m above the new
place and holds for `watch_s`. This duration does not change the map's watch
requirements. Only a fresh permission can start the descent.

Until the watch is over, `KeepAboveTarget` guards the flight with a distance that does
not depend on PX4's height: how far the camera was above the target in each image
(`camera_above_m` and `camera_above_time` on the list). PX4's height can be wrong by a
metre, and a drone can then sink onto the pad while every number looks right. The map
then often believes none of the sightings, so this distance also comes from
[sightings that move nothing](#when-may-a-landing-begin).

- **Too low:** two images in a row show the camera less than 1.2 m above the target. The
  tree stops the flight, climbs straight up to 2 m by the camera, and the approach fails.
- **An approach that begins too low** climbs first and then goes on.
- **Only an image proves the climb.** If the images show less gain than PX4 reports, the
  climb aims higher. If it fails, or no image from high enough follows, the approach fails,
  and the next one to this target climbs before it flies, if it begins within 30 s of the
  last image. Once proven, the climb counts until two newer images say "too low" again.
- **The climb stays inside the mission's limits.** At `max_height` it cannot help. The
  approach then fails at once, and the reason names both.

Without a fresh image of the target there is no guard, and it looks at this one target only,
not at others or the ground. It needs two images before the target leaves the view, in one
flight at about 0.9 m. With 3 or 4 images a second it can miss a height that goes wrong by
1 m/s or more. With 10 it almost always stops in time.

For an independent
height check, pass both `expected_z="{surface_z}"` in the mission frame and
`height_gate_m="{tolerance_m}"` as attributes of the `SubTree` call. The absolute
error must be strictly smaller than the gate. A zero or negative gate disables
the check. Both attributes default to zero. A `Script` setting these names in
the caller and `_autoremap` alone can leave the defaults in effect, silently
disabling the check. Map the attributes explicitly.

Success means the same watch allowed descent to the handoff described below.
`Land` belongs to the caller. A failed travel leg, refused watch or height
mismatch returns failure without a climb, unless the camera was too close. If `DescendToTarget` fails, the
subtree tries to brake for 0.5 s, requests a vertical climb of `climb_m`
(default 1.4 m; give more for a vehicle whose `low_height_m` is above 1 m) even if braking timed out, and returns failure. Failure does not guarantee that the climb was possible.
The caller chooses whether to retry. Use explicit mappings to keep the working
coordinates and watch private to this call.

**When the pad and the drone's position disagree,** the drone goes up, looks again and
approaches afresh. This takes no step of its own:

- **It stops.** The watch ends, so a descent brakes and climbs by `climb_m`, and a descent that has not begun is refused.
- **It climbs and looks again.** The next attempt begins at `operating_m`, 3 m in both pad missions, and looks for 2 s.
- **In height, and up to half of `apart_m` sideways** (1 m), the place follows within about 4 s.
- **Farther away the map lists the pad as another target**, and the old place is not seen any more. After two failed
  attempts both pad missions mark it `skipped`, climb 1 m and approach the nearest other target once. In an arena with
  several pads this can be another pad. If it is the same one, this saves the landing only: the drone's position has
  moved by that much, so home is missed by about as much.
- **If there is none, the pad counts as lost:** they fly home, and the mission fails. Your own mission needs the same
  steps, see `rough.xml`.

`KeepAboveTarget` looks at the old number until the mission changes it, so it does not guard against a pad that far off.

`ApproachPad` in `rough.xml` is the older step of v0.2.0, kept as it was for missions
that call it. It needs `last_look_m`, `max_sighting_age_s` and `max_shift_m`, and uses
no landing watch. New missions use `ApproachTarget`.

## The last metres

The rough mission and the example pad mission ask for `watch="{w}"` at 2 m. The map numbers each watch (`landing_watch` on the target list). `DescendToTarget` checks the same watch on every tick. A reported jump, an unusable map, conflicting sightings, too little agreement or expiry ends that number. Even if the pad looks good again before the next tick, the old number fails. Only the minimum range is waived. A new descent cannot begin below `near_m`.

```xml
<TargetPlace target="{pad}" watch="{w}"/>
<DescendToTarget target="{pad}" continue_watch="{w}" land_height_m="0.65"/>
<Land/>
```

Each new sighting can replace the current `GoTo` after 0.12 s. Each goal is at most 0.35 m lower, at up to 0.45 m/s down. Sideways it asks for up to 1.5 m/s, and never for more than the limits that `BeginMission` accepted. For goals below the vehicle's `low_height_m` (1 m) in the mission frame, sideways speed is capped at its `low_speed_m_s` (0.5 m/s). If the last sighting is older than 0.5 s or the agreement rule pauses permission, no new goal goes out. The node waits at most 1.4 s while the watch is still valid. Losing the watch fails at once. The whole descent has 18 s.

The stop is `land_height_m` above the latest pad estimate, or the minimum height above the start returned by `BeginMission`, whichever is higher.
It follows each new estimate of the pad, down or up. If it would be more than 1.25 m above the pad, the descent fails, and the node never hands over from higher than that.

The drone is low enough at 8 cm above the stop, or after 2 s within 25 cm of it: with a poor height estimate PX4 can hover above its goal. From then on the node keeps correcting towards the pad. It allows up to 2 s to get within 10 cm sideways of the estimated center and slow to at most 0.25 m/s sideways in the level map frame. It needs a fresh permitted sighting, position and odometry at most 0.25 s old, and a valid attitude to rotate body velocity into the map frame. A pause or a rise above that height restarts this wait.

Put `Land` immediately after success. It replaces the last goal and cannot be recalled. Wind can still push the drone sideways after handoff. On descent failure the pad missions brake, climb straight up even if braking times out, and try once more before going home.

## Search an area

`SearchArea` flies lanes over a rectangle of the `mission` frame. It needs two children: the `GoTo` in the frame `mission` that flies to each lane end, and the `Hold` with a `duration` that lets the drone settle when a search stops in the middle of a lane.

```xml
<SearchArea min_x="0" max_x="5" min_y="-2" max_y="4" spacing="3"
            x="{lane_x}" y="{lane_y}" stopped_early="{early}" count="{count}">
  <GoTo frame="mission" x="{lane_x}" y="{lane_y}" z="3"/>
  <Hold duration="1"/>
</SearchArea>
```

- **How it ends is the mission's choice.** By default it flies the entire area, also when it already knows enough targets: with several targets, a false one can then still be told from the rest. With `stop_early="true"` it stops as soon as `target_count` (1) confirmed targets have no mark, also in the middle of a lane.
- **It succeeds even if it found nothing.** `count` says how many targets without a mark the map knows, and `stopped_early` how the search ended. The mission decides what follows.
- **It fails** if a flight step fails, the map says it is not usable, or no list that it can use comes for about 2 s.
- **Lanes** start at the corner nearest to the drone and follow the longer side; `along="x"` or `"y"` sets the direction. No lane lies outside the rectangle, so the last one can be up to one `spacing` away from its edge. Choose the `spacing` from the height and what the camera sees. For a quick test, search a smaller rectangle.
- **For people** it publishes the rectangle on `search/area` and the lanes on `search/lanes` when it starts. [RViz](rviz.md) shows both.

A target found by stopping early was seen only for a moment. Approach it as described below.

## What a target seen only in passing is worth

Good enough to fly there, and no more. In the simulator the drone's own position, tilt and heading were as good as the map assumes (95 % of sightings: 0.05 m, 0.5°, 1.2°). The detector was not, at the edge of the image: with a corner of the marker within a few pixels of the border, it reported the marker about 15 % too far away, up to 0.67 m off, and said it was sure. That was 8 of 3057 sightings in two flights, at the moments a target comes into view. So a place from passing flight can be 0.3 m off. Sideways the map states more than that while the drone moves fast; in height it states less than 0.1 m, which is too little. Watching from above corrects the place.

## When may a landing begin

All of this: the target was watched from above for about 5 s; it was seen in enough of those images, the last one at most 1 s ago; 95 % of errors are within 0.15 m sideways and in height; the drone is strictly higher than the pad and within the detector's reliable range, in the air, not landing, and knows its position; the target is not visited and cannot be taken for a visited one.

**One sighting far away moves nothing.** If it lies outside the 95 % errors of both, a confirmed place stays where it is and counts as not seen. A second one, at least 0.2 s later, must agree with the first, sideways and in height, before the place follows. A position jump, a takeoff or a clock that goes back starts this again.

**By default (`watch_rule: strict`)** a single sighting that contradicts the place restarts the watch. Only the sighting nearest to the place counts in each image: a second one beside it is ignored, so that frequent false sightings do not stop every landing. A contradicting sighting must lie farther away than both 95 % errors together plus the drift over a watch. At 2 m this can take about 0.33 m sideways or 0.24 m in height.

**With `watch_rule: agreement`** an isolated wrong sighting can pause permission briefly without starting the watch again. Only sightings from above in the current watch count. Losing position or restarting the watch clears them. In the last 5 s, at least 4 s must lie between neighbouring sightings that both agree. A paused watch still expires from the last good sighting. A gap longer than `watch_gap_s` earns no time. The newest two sightings and every sighting in the last 0.2 s must agree too. A second possible place for the same entry in one image counts as a disagreement if it too lies within `above_m` of the drone. A single mistake can cost just a few images.

Check sideways and height separately. Allow 0.15 m, or the sighting’s own 95 % error if larger, up to 0.30 m. For older sightings only, if every consecutive pair in the watch is within 0.15 m sideways and no image is ambiguous, add the position drift allowance sideways (2.45 × `drift_m` × the square root of the seconds to the newest sighting). The 0.30 m cap still applies. The newest two sightings and the last 0.2 s never get this allowance. These numbers follow the landing limits and twice those limits. The times follow `watch_s`, 80 % of it and `look_apart_s`. A reported position jump and every restart of the watch empty this history.

**The watch from above starts again** when:

- the drone is no longer above the target (within `above_m`), judged by where it is now, not where it was in the last image. Without a present place there is no permission;
- the drone takes off, its position jumps, or it is lost or guessed for a moment;
- a clock of the map, the drone or the camera goes back (a step of a few milliseconds between two messages can stay unnoticed);
- the drone's time lies more than 0.25 s ahead of the map's clock;
- two images were taken more than `watch_gap_s` apart.

**Both rules can be fooled** by a constant error, an error that grows slowly or long groups of wrong sightings. Agreement can also accept a wrong place that strict would refuse. For example, 3 s wrong, 0.2 s right and 1.3 s wrong can look like enough agreement. Four seconds of agreement give no guarantee about the true distance to the pad.

**Clocks.** The camera, the drone and the map should run on one clock, or on clocks that are kept equal. A time more than 0.25 s after the map's clock never allows a landing. After a clock was set back, the map goes on by itself. On a real drone the flight node can move its estimate of PX4's time back a little, which starts a watch again.

## Settings

In the scenario or the mission file, without a rebuild. The scenario wins over the mission, and a class over `default`. A name that does not exist is an error. The full set of numbers is in the run record, `.runtime/scenario.json`. A number that makes a landing easier than the default gives a warning at the start.

```yaml
target_map:
  detections: /perception/aruco/optical   # one detector
  targets:
    default: {apart_m: 2.0, watch_rule: strict}
    "DICT_4X4_50:7": {watch_s: 8.0}       # by class_id of the detections
  position_errors: {heading_deg: 5.0}     # what the map believes about the drone
```

| Per class | Default | Meaning |
|---|---|---|
| `apart_m` | 2.0 | Smallest distance between two targets. Half of it decides which target a sighting belongs to. Set it to the real smallest distance: the larger it is, the better the map bears a drifting position |
| `near_m`, `far_m` | 1.0, 6.0 | Where the detector is reliable |
| `confirm_looks`, `confirm_within_s`, `look_apart_s` | 4, 3.0, 0.2 | A target is listed after this many looks in this time, each this far apart |
| `forget_after_s` | 30 | Something seen less often than that is forgotten |
| `watch_rule` | `strict` | One conflicting sighting restarts the watch. Choose `agreement` to allow isolated errors without a restart. A constant error, slowly growing error or long group of wrong sightings can fool either rule |
| `watch_s`, `watch_looks`, `watch_looks_found`, `watch_gap_s` | 5.0, 10, 7, 1.5 | How long to watch (80 % of it is enough), how many looks, how many must show it, and the longest pause |
| `found_share` | 0.7 | In how many images a visible target is found. Above 0: with 0, things that are only now and then taken for a target would be landed on |
| `above_m` | 0.5 | Sideways distance within which the drone is above a target |
| `last_seen_s` | 1.0 | Oldest last sighting for a landing |
| `sideways_m`, `height_m` | 0.15, 0.15 | Largest 95 % error for a landing |
| `sighting_max_m` | 0.35 | A sighting less sure than this (one sigma) is not used |
| `visited_gate_m` | 1.0 | A visited target takes a sighting or joins another entry only within both this distance and half of `apart_m`. A neighbour outside either limit stays separate and can still be doubtful |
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
| not watched long enough / the map's yes has run out / last seen … s ago | Hover above it, within `above_m`, for `watch_s`. If sightings disagree with the present place, check for false detections or two pads with the same number |
| nobody knows where the drone is now | `/tf` has no `mission` to `base_link` from the last second: is the flight node running? |
| the position was lost, or a clock was wrong, a moment ago | Ask again a quarter of a second later: only a list made after that moment counts |
| the list is stamped after this moment | Set the computers to the same clock |
| the landing watch ended during descent | Return to 2 m and ask again after watching the pad |
| the map does not allow it | The map refused without a reason: read its log |
| images arrive … s after they were taken | Use a faster detector or a smaller image, or set the clocks alike |
| not seen often enough | Look at the camera image: light, size of the marker, something in the way |
| the drone is … m from it | Watch from between `near_m` and `far_m` |
| not sure enough where it is | Watch longer or from lower. If it stays, the detector's uncertainty is too large for the limits |
| it may be a visited one | It is too close to a visited target. If the two really are that close, `apart_m` is wrong |
| already visited | `visited` cannot be taken back in a mission |
| the position has jumped / does not know its position | Watch the target again once the position is good |

## What it cannot do

It cannot tell that a detector's stated uncertainty is too small, reject what looks like a target from everywhere, tell a false sighting close beside a target from the target itself (see above), follow a target that moves, or notice that the position is off by a whole distance between two targets. Two confirmed entries close to each other stay two: merging them, for identical pads close together, is not built.

## What carries over to a real drone

| Carries over | Must be checked or measured first |
|---|---|
| The map, its messages and the BT nodes: they use no simulator | |
| Every detector that follows the [rules for detections](detections.md) | That its uncertainty is true. The map cannot notice if it is too small |
| The refusals, and that the map commands nothing | The image times and the camera mount, which decide where a sighting lands |
| The settings and their run record | Every number. `position_errors` is a belief about the drone, not a measurement of it |
| | The computer's load, and the detector's rate on it |

The numbers come from generated flights and a simulator. They say nothing about how often a real landing succeeds. The map's places move with the drone's own position error: if that drifts, so do they, until the target is seen again.
