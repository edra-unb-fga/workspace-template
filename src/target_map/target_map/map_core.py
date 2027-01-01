"""The target map without ROS: one small filter for each target, and whether a landing on it may begin.

Places are in the `mission` frame, in the drone's present numbers. Times are in seconds. The map only reports: it never
holds a target back, it says why a landing may not begin, and the mission decides. docs/target-map.md has the rules.
"""

import math
from collections import deque
from dataclasses import dataclass, field
from itertools import pairwise

# The same numbers as in target_interfaces/msg/Target.
OK, NOT_USABLE, VISITED, NOT_FLYING, MAY_BE_VISITED, NOT_WATCHED, OUT_OF_RANGE, NOT_SURE = range(8)
NO_MARK, MARK_VISITED, MARK_SKIPPED = range(3)

AFTER_JUMP = 0.1  # s after a jump or dead reckoning in which images are dropped, from the flight contract
STATE_MAX_AGE = 1.0  # s without news of the drone, after which the map is not usable
ALIKE = 1.0  # s of images that count as one sighting, because their errors are alike
SPEED_OVER = 0.5  # s of positions from which the drone's speed is worked out
SPEED_GAP = 2.0  # s after which an earlier position says nothing about the speed
UNKNOWN_SPEED, UNKNOWN_CLIMB = 2.0, 1.0  # m/s, assumed while it cannot be measured
AHEAD = 0.25  # s. A time further after the clock's is a wrong clock, not the ordinary difference between two
SECOND_LOOK = 0.2  # s after which a second sighting far from a confirmed place may move it, if both agree
HISTORY = 10.0  # s of sightings that are kept, or more if a setting needs it

PAUSED = 'a sighting just now lies elsewhere'
NO_MISSION = 'no mission has begun'
MID_MISSION = 'the map started in the middle of the mission; it is usable again in the next one'
MISSION_OVER = 'the mission is over'
SILENT = 'nothing heard from the drone (flight/state) for more than 1 s'
SKEWED = 'images arrive with times far from the clock: do the camera and the map have the same clock?'


@dataclass(frozen=True)
class Drone:
    """What the map needs of one flight/state message."""

    mission: str
    first: bool = False  # the mission has sent no goal yet
    airborne: bool = False  # moving, holding or hovering
    landing: bool = False
    closed: bool = False  # the mission is ending, or somebody else flies, or there is none
    epoch: int = 0  # grows with each position or heading jump
    guessing: bool = False  # dead reckoning, or no position
    stamp: float = 0.0  # when the newest position was measured. 0: there is none
    jumped: float = 0.0  # when the newest jump was measured


@dataclass(frozen=True)
class Detection:
    """One detection, turned into the mission frame."""

    cls: str
    place: tuple  # (x, y, z)
    side: tuple  # the variances sideways: (xx, xy, yy), in m²
    up: float  # the variance of the height


@dataclass(frozen=True)
class Image:
    """One image that a detector looked at. No detections: it looked and saw nothing."""

    t: float
    at: tuple  # where the drone was
    detections: tuple = ()
    late: float = 0.0  # how long after its time it reached the map


@dataclass(frozen=True)
class Sighting:
    cls: str
    x: float
    y: float
    z: float
    noise: float  # one sigma sideways, differs from image to image
    view: float  # one sigma sideways, the same in many images: heading, tilt, time
    noise_z: float
    view_z: float


@dataclass(eq=False)
class Target:
    id: int
    cls: str
    x: float
    y: float
    z: float
    var: float
    var_z: float
    view: float  # the part of the error that averaging cannot remove
    view_z: float
    t: float  # the newest image that showed it
    camera_above: float = 0.0  # m, how far above it the camera was at image_t. PX4's height cancels out
    seen: deque = field(default_factory=deque)  # times of the images of the last seconds that showed it
    above: deque = field(default_factory=deque)  # (time, did it show it?) since the drone arrived above it
    landing_watch: int = 0
    valid_until: float = 0.0
    confirmed: bool = False
    mark: int = NO_MARK
    verified: bool = True
    disputed: float = -math.inf
    far: tuple = ()  # (first time, newest time, first one) of the sightings that agree on a place far from this one
    image_t: float = -math.inf  # of the last image with a sighting of it, used or not
    sightings: deque = field(default_factory=deque)  # (time, sighting or None if ambiguous, side limit, height limit)

    @property
    def place(self):
        return self.x, self.y, self.z


def spaced(times, apart):
    """How many of these moments, oldest first, are at least `apart` s after the one counted before."""
    n, last = 0, -math.inf
    for at in times:
        if at - last >= apart - 1e-6:
            n, last = n + 1, at
    return n


class TargetMap:
    def __init__(self, settings):
        self.settings = settings
        self.mission, self.why = '', NO_MISSION  # `why` it is not usable. Empty if it is
        self.targets, self.count = [], 0
        self.since = -math.inf  # only images taken after this moment count. It never moves back
        self.watch_number = 0
        self.revision = 0  # grows with each mark
        self.classes = set()  # of all sightings of this mission
        self.flying = self.landing = self.guessing = False
        self.disturbed = False  # did the position jump during a landing, since the drone was last in the air?
        self.here = None  # where the drone is now, as drone_at() said last
        self.epoch = 0
        self.stamp = 0.0  # of the newest state
        self.heard = -math.inf
        self.image_t = -math.inf
        self.late = 0.0  # of the newest image
        self.path = deque()  # (time, position) of the newest images
        self.skewed = -math.inf  # when an image last arrived with a time far from the clock

    def kind(self, cls):
        return self.settings.kind(cls)

    # ---- watching
    def watch_again(self, *targets):
        """What was watched of these, or of every target, is no proof any more."""
        for e in targets or self.targets:
            e.above.clear()
            e.sightings.clear()
            e.landing_watch = 0

    def _above(self, e, at):
        return at is not None and at[2] > e.z and math.dist(e.place[:2], at[:2]) <= self.kind(e.cls).above_m

    def drone_at(self, here):
        """Where the drone is now, as (x, y, z) in mission, or None. Call it before asking about a landing."""
        self.here = here
        for e in self.targets:
            if not self._above(e, here):
                self.watch_again(e)

    # ---- life cycle, from flight/state
    def state(self, now, drone):
        stamp = drone.stamp
        if stamp - now > AHEAD:  # a time still to come: a clock is wrong, and this one says nothing
            stamp = 0.0
        back = self.stamp - stamp if stamp else 0.0  # by how much the drone's clock went back
        if back > 0:  # what carries its time goes with it, so that ages stay what they were
            self.since -= back
            self.image_t = -math.inf
            self.path.clear()
            for e in self.targets:
                e.t = max(0.0, e.t - back)
                e.disputed -= back
                e.image_t, e.camera_above = -math.inf, 0.0
                e.seen.clear()  # looks from before the step would hold up those after it
        unproven = back > 0 or now < self.heard or stamp != drone.stamp  # any clock that went back, or is wrong
        self.stamp, self.heard = stamp or self.stamp, now
        t = stamp or now
        if drone.mission and drone.mission != self.mission:
            self.mission, self.targets, self.classes = drone.mission, [], set()
            self.epoch, self.flying, self.landing = drone.epoch, False, False
            self.disturbed = False
            self.path.clear()
            self.why = '' if drone.first else MID_MISSION  # nothing was missed before the first goal
        if self.why or not drone.mission or drone.closed:
            self.why = self.why or MISSION_OVER  # what is known stays readable, and nothing changes it any more
            self.flying = False
            return
        if drone.airborne:
            self.disturbed = False  # a landed target is marked before the next takeoff
        takeoff = drone.airborne and not self.flying
        if takeoff:
            self.since = max(self.since, t)
        jumped = drone.epoch != self.epoch
        unsure = jumped or drone.guessing or self.guessing  # the last one: it has just recovered
        if unsure:
            # Only a new jump has a time to read: after a clock step, that of an old one is from the old clock.
            self.since = max(self.since, (max(t, drone.jumped) if jumped else t) + AFTER_JUMP)
            self.disturbed = self.disturbed or drone.landing or self.landing
            if jumped or not self.guessing:  # one loss of position counts once
                for e in self.targets:
                    e.seen.clear()
                    e.var += self.settings.errors.jump_m**2  # the place may be wrong now by this much
                    e.var_z += self.settings.errors.jump_m**2
        if unproven or takeoff or unsure:
            self.watch_again()
            for e in self.targets:
                e.far = ()
        self.flying, self.landing = drone.airborne, drone.landing
        self.epoch, self.guessing = drone.epoch, drone.guessing

    def clocks_differ(self, now):
        """An image was left out because its time is far from the clock."""
        self.skewed = now

    # ---- one image
    def image(self, img):
        """True if the image was used."""
        self.late = img.late
        if self.why or not self.flying or self.guessing or img.t <= self.since:
            return False
        self.since = img.t  # so an older one that comes later changes nothing
        rate = max(1.0, ALIKE / (img.t - self.image_t))
        self.image_t = img.t
        speed, climb = self._speed(img)
        sightings = [self._sighting(d, img.at, speed, climb) for d in img.detections]
        self.classes.update(s.cls for s in sightings)
        clear = [s for s in sightings if math.hypot(s.noise, s.view) <= self.kind(s.cls).sighting_max_m]
        # The nearest first: two things in one image are never the same target.
        clear.sort(key=lambda s: self._nearest(s)[:2])
        # End the old watch before recording the first sighting after a gap.
        for e in self.targets:
            if e.above and img.t - e.above[-1][0] > self.kind(e.cls).watch_gap_s:
                self.watch_again(e)
        touched = [self._add(s, img, rate) for s in clear]
        self._join(touched)
        for e in self.targets:
            self._look_down(e, img)
        self.targets = [e for e in self.targets if e.confirmed or img.t - e.t <= self.kind(e.cls).forget_after_s]
        return True

    def _speed(self, img):
        self.path.append((img.t, img.at))
        # The window, and at least the image before this one: a slow detector has no more.
        while len(self.path) > 2 and self.path[0][0] < img.t - SPEED_OVER:
            self.path.popleft()
        while self.path[0][0] < img.t - SPEED_GAP:
            self.path.popleft()
        then, was = self.path[0]
        if img.t <= then:
            return UNKNOWN_SPEED, UNKNOWN_CLIMB
        dt = img.t - then
        return math.dist(was[:2], img.at[:2]) / dt, abs(img.at[2] - was[2]) / dt

    def _sighting(self, detection, at, speed, climb):
        """Add what the drone's own numbers can be wrong by to what the detector says."""
        errors = self.settings.errors
        x, y, z = detection.place
        flat, down = math.hypot(x - at[0], y - at[1]), max(0.0, at[2] - z)
        tilt, heading = math.radians(errors.tilt_deg), math.radians(errors.heading_deg)
        xx, xy, yy = detection.side
        largest = (xx + yy) / 2 + math.hypot((xx - yy) / 2, xy)  # variance along the longer axis of the ellipse
        return Sighting(
            detection.cls, x, y, z,
            noise=math.sqrt(max(0.0, largest)),
            view=math.hypot(heading * flat, tilt * down, errors.delay_s * speed),
            noise_z=math.sqrt(max(0.0, detection.up)),
            view_z=math.hypot(max(tilt * flat, 0.01), errors.delay_s * climb),
        )  # fmt: skip

    def _add(self, s, img, rate):
        near = e = self._nearest(s)[-1]
        if not near:
            self.count += 1
            e = Target(
                self.count, s.cls, s.x, s.y, s.z, s.noise**2 + s.view**2, s.noise_z**2 + s.view_z**2, s.view,
                s.view_z, img.t,
            )  # fmt: skip
            self.targets.append(e)
        kind = self.kind(e.cls)
        duplicate, e.image_t = e.image_t == img.t, img.t
        if not duplicate:  # also when it is not believed: then PX4's height may be what is wrong
            e.camera_above = img.at[2] - s.z
        if kind.watch_rule == 'agreement':
            self._record(e, s, img, kind, duplicate)
        elif near and not duplicate and self._contradicts(e, s, img.t, kind.watch_s):
            self.watch_again(e)
            e.disputed = img.t
        if duplicate or not self._believable(e, s, img.t):
            return e
        if near:
            self._update(e, s, img.t, rate)
        e.seen.append(img.t)
        while e.seen[0] < img.t - max(HISTORY, kind.confirm_within_s):
            e.seen.popleft()
        e.t = img.t
        e.confirmed = e.confirmed or self._looks(e, img.t) >= kind.confirm_looks
        return e

    def _nearest(self, s):
        """(not confirmed, distance, id, the target it belongs to). Confirmed ones first, None if it is a new one."""
        near = (
            (not e.confirmed, d, e.id, e)
            for e in self.targets
            if e.cls == s.cls and (d := self._apart(e, s)) <= self._gate(e)
        )
        return min(near, default=(True, math.inf, 0, None))

    def _believable(self, e, s, t):
        """A single sighting outside the 95 % errors of both never moves a confirmed place. A later one must agree."""
        if not e.confirmed or not self._contradicts(e, s, t, 0.0):
            e.far = ()
            return True
        first, newest, other = e.far or (t, t, s)
        side = 2.45 * (math.hypot(s.noise, s.view) + math.hypot(other.noise, other.view))
        height = 1.96 * (math.hypot(s.noise_z, s.view_z) + math.hypot(other.noise_z, other.view_z))
        agree = self._apart(s, other) <= side and abs(s.z - other.z) <= height
        if not agree or t - newest > self.kind(e.cls).watch_gap_s:
            first, other = t, s
        e.far = (first, t, other)
        return t - first >= SECOND_LOOK - 1e-6

    def _contradicts(self, e, s, t, watched):
        """The sighting lies farther from the place than the 95 % bounds of both explain, sideways or in height."""
        sideways, height = self.errors(e, t)
        drift = self.settings.errors.drift_m * math.sqrt(watched)  # the position moves while watching
        sideways += 2.45 * (math.hypot(s.noise, s.view) + drift)
        height += 1.96 * (math.hypot(s.noise_z, s.view_z) + drift)
        return self._apart(e, s) > sideways or abs(e.z - s.z) > height

    @staticmethod
    def _record(e, s, img, kind, duplicate):
        if duplicate:
            # The nearest was used first. Only a second place below the drone competes for the watch.
            if math.dist(img.at[:2], (s.x, s.y)) <= kind.above_m:
                e.sightings[-1] = (img.t, None, 0.0, 0.0)
            return
        side = min(2 * kind.sideways_m, max(kind.sideways_m, 2.45 * math.hypot(s.noise, s.view)))
        height = min(2 * kind.height_m, max(kind.height_m, 1.96 * math.hypot(s.noise_z, s.view_z)))
        e.sightings.append((img.t, s, side, height))
        while e.sightings[0][0] < img.t - kind.watch_s - 1e-6:
            e.sightings.popleft()

    def _disagreement(self, e, kind):
        """Recheck the raw sightings against today's estimate. Count time, not frames."""
        if len(e.sightings) < 2:
            return 'fewer than two sightings in the watch'
        recent = min(e.sightings[-2][0], e.t - kind.look_apart_s)
        # Only a smooth track can use the position drift budget. Never explain a step or ambiguity as drift.
        smooth = all(
            a is not None and b is not None and self._apart(a, b) <= kind.sideways_m
            for (_, a, _, _), (_, b, _, _) in pairwise(e.sightings)
        )
        seconds, previous, agreed = 0.0, 0.0, False
        pause = False
        for at, sighting, side, height in e.sightings:
            limit = side
            if smooth and at < recent - 1e-6:
                drift = self.settings.errors.drift_m * math.sqrt(e.t - at)
                limit = min(2 * kind.sideways_m, side + 2.45 * drift)
            fits = sighting is not None and self._apart(e, sighting) <= limit and abs(e.z - sighting.z) <= height
            if not fits and at >= recent - 1e-6:
                if pause or sighting is None:
                    return 'conflicting sightings just now'
                pause = True
            if agreed and fits and at - previous <= kind.watch_gap_s:
                seconds += at - previous
            previous, agreed = at, fits
        if seconds < 0.8 * kind.watch_s - 1e-6:
            return f'the sightings agree with the present place for only {seconds:.2f} s'
        return PAUSED if pause else ''

    def _update(self, e, s, t, rate):
        drift = self.settings.errors.drift_m**2 * (t - e.t)
        for axes, var, noise, view in (('xy', 'var', s.noise, 'view'), ('z', 'var_z', s.noise_z, 'view_z')):
            before = getattr(e, var) + drift
            gain = before / (before + (noise**2 + getattr(s, view) ** 2) * rate)
            for axis in axes:
                setattr(e, axis, getattr(e, axis) + gain * (getattr(s, axis) - getattr(e, axis)))
            setattr(e, var, before * (1 - gain))
            setattr(e, view, getattr(e, view) * (1 - gain) + getattr(s, view) * gain)

    def _looks(self, e, t):
        kind = self.kind(e.cls)
        return spaced((at for at in e.seen if t - at <= kind.confirm_within_s), kind.look_apart_s)

    def _look_down(self, e, img):
        """Remember what each image showed since the drone arrived above the target."""
        kind = self.kind(e.cls)
        above = self._above(e, img.at)
        if not above:
            self.watch_again(e)
        if above:
            e.above.append((img.t, e.t == img.t))
        while e.above and e.above[0][0] < img.t - max(HISTORY, kind.watch_s):
            e.above.popleft()

    def _join(self, touched):
        """Something unconfirmed near a target is that target. Two confirmed ones stay two."""
        for a in touched:
            for b in [b for b in self.targets if b is not a and b.cls == a.cls]:
                if a not in self.targets or self._apart(a, b) > min(self._gate(a), self._gate(b)):
                    continue
                if a.confirmed and b.confirmed:
                    continue
                # The better place stays: a confirmed one before a suspicion, then the one seen last. Only a confirmed
                # one can have a mark, so that stays too. Nobody has seen the identity of what is dropped.
                self.targets.remove(min((a, b), key=lambda e: (e.confirmed, e.t)))

    def _gate(self, e):
        half = self.kind(e.cls).apart_m / 2
        return min(self.kind(e.cls).visited_gate_m, half) if e.mark == MARK_VISITED else half

    @staticmethod
    def _apart(e, s):
        return math.dist((e.x, e.y), (s.x, s.y))

    # ---- what a mission asks
    def usable(self, now):
        """Empty if the map is usable, otherwise why not."""
        if self.why:
            return self.why
        if not -AHEAD <= now - self.heard <= STATE_MAX_AGE:
            return SILENT
        return SKEWED if -AHEAD <= now - self.skewed <= STATE_MAX_AGE else ''

    def confirmed(self):
        return [e for e in self.targets if e.confirmed]

    def find(self, identity):
        return next((e for e in self.targets if e.id == identity), None)

    def errors(self, e, t):
        """Sideways and in height: 95 % of errors should be smaller."""
        late = self.settings.errors.drift_m**2 * max(0.0, t - e.t)
        return 2.45 * math.sqrt(e.var + e.view**2 + late), 1.96 * math.sqrt(e.var_z + e.view_z**2 + late)

    def permission(self, e, now):
        """Publish a new watch number only when a landing may begin. Never revive an expired one."""
        if now > e.valid_until:
            e.landing_watch = 0
        code, reason = self.judge(e.id, now)
        if code == OK:
            if not e.landing_watch:
                self.watch_number += 1
                e.landing_watch = self.watch_number
        elif reason != PAUSED and (code != OUT_OF_RANGE or math.dist(self.here, e.place) >= self.kind(e.cls).near_m):
            e.landing_watch = 0
        if reason != PAUSED:
            e.valid_until = self.yes_until(e)
        return code, reason, e.landing_watch

    def judge(self, identity, now):
        """(OK, '') if a landing on this target may begin now, otherwise a code and the reason."""
        e = self.find(identity)
        if why := self.usable(now):
            return NOT_USABLE, f'the target map is not usable: {why}'
        if e is None or not e.confirmed:
            return NOT_USABLE, f'there is no target {identity}'
        if e.mark == MARK_VISITED:
            return VISITED, 'already visited'
        if not self.flying or self.guessing:
            return NOT_FLYING, 'the drone is not in the air with a sure position'
        if why := self._doubt(e):
            return MAY_BE_VISITED, why
        kind = self.kind(e.cls)
        why = self._not_watched(e, now)
        if why and why != PAUSED:
            return NOT_WATCHED, why
        away = math.dist(e.place, self.here)
        # Only the minimum range may be waived on descent. Check uncertainty even below it.
        if away > kind.far_m:
            return OUT_OF_RANGE, (
                f'the drone is {away:.1f} m from it; the detector is reliable from {kind.near_m:g} to {kind.far_m:g} m'
            )
        sideways, height = self.errors(e, now)
        if sideways > kind.sideways_m or height > kind.height_m:
            return NOT_SURE, (
                f'not sure enough where it is: 95 % of errors are within {sideways:.2f} m sideways and '
                f'{height:.2f} m in height, the limits are {kind.sideways_m:g} and {kind.height_m:g} m'
            )
        if why == PAUSED:
            return NOT_WATCHED, why
        if away < kind.near_m:
            return OUT_OF_RANGE, f'the drone is {away:.1f} m from it, closer than {kind.near_m:g} m'
        return OK, ''

    def yes_until(self, e):
        """When a yes of judge() ends by itself, if no other image comes."""
        kind, drift = self.kind(e.cls), self.settings.errors.drift_m**2
        room = min(
            (kind.sideways_m / 2.45) ** 2 - e.var - e.view**2, (kind.height_m / 1.96) ** 2 - e.var_z - e.view_z**2
        )
        unsure = e.t + max(0.0, room) / drift if drift else math.inf
        newest = e.above[-1][0] if e.above else e.t
        return min(e.t + kind.last_seen_s, newest + kind.watch_gap_s, unsure)

    def _doubt(self, e):
        kind = self.kind(e.cls)
        for v in self.confirmed():
            if v is e or v.mark != MARK_VISITED or v.cls != e.cls:
                continue
            apart = math.dist(e.place[:2], v.place[:2])
            if apart < kind.doubt_share * kind.apart_m:
                return (
                    f'it may be a visited one: {apart:.1f} m from target {v.id}, which was visited, and two targets '
                    f'of this class are at least {kind.apart_m:g} m apart'
                )
        return ''

    def _not_watched(self, e, now):
        """Watched means: seen in enough of the images since the drone arrived above it, and just now."""
        kind = self.kind(e.cls)
        again = f'hover above it (within {kind.above_m:g} m sideways) and watch for {kind.watch_s:g} s'
        if self.here is None:
            return 'nobody knows where the drone is now: is mission to base_link on /tf?'
        if e.t - now > AHEAD:
            return f'seen {e.t - now:.1f} s after this moment: a clock was set back, or two clocks differ'
        if now - e.t > kind.last_seen_s:
            if self.late > kind.last_seen_s:
                slow = 'is the detector that slow, or do the camera and the map have different clocks?'
                return f'images arrive {self.late:.1f} s after they were taken: {slow}'
            return f'last seen {now - e.t:.1f} s ago: {again}'
        newest = e.above[-1][0] if e.above else now
        if now - newest > kind.watch_gap_s:
            return f'no image from above for {now - newest:.1f} s: {again}'
        images = [(at, hit) for at, hit in e.above if newest - at <= kind.watch_s]
        looks = spaced((at for at, _ in images), kind.look_apart_s)
        seconds = newest - images[0][0] if images else 0.0
        if seconds < 0.8 * kind.watch_s or looks < kind.watch_looks:
            since = ' since two sightings of it disagreed' if abs(e.t - e.disputed) <= kind.watch_s else ''
            return f'not watched long enough: {seconds:.1f} s and {looks} looks from above{since}; {again}'
        shown = sum(hit for _, hit in images)
        # Counted by themselves: an image that does not show it must not hide one that does a moment later.
        found = spaced((at for at, hit in images if hit), kind.look_apart_s)
        if found < kind.watch_looks_found or shown < kind.found_share * len(images):
            return f'not seen often enough: in {shown} of {len(images)} images from above'
        return self._disagreement(e, kind) if e.sightings else ''

    def mark(self, mission, identity, mark):
        """(revision of the list that contains the mark, ''), or (0, why not)."""
        e = self.find(identity)
        if self.why:
            return 0, f'the target map is not usable: {self.why}'
        if mission != self.mission:
            return 0, 'this is not the mission that runs now'
        if e is None or not e.confirmed:
            return 0, f'there is no target {identity}'
        if mark not in (NO_MARK, MARK_VISITED, MARK_SKIPPED):
            return 0, f'there is no mark {mark}'
        if e.mark == MARK_VISITED and mark != MARK_VISITED:
            return 0, f'target {identity} was visited, and that stays'
        if mark == MARK_VISITED and e.mark != MARK_VISITED:
            e.verified = not self.disturbed
        e.mark = mark
        self.revision += 1
        return self.revision, ''
