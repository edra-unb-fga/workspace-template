"""Generated flights for the target map: pads, a camera, a drone whose numbers are wrong, and a mission that lands.

Everything that can go wrong is switched on in `Case`: drift, position jumps, false and missing detections, a camera
that goes dark. A sighting is made from the true geometry and then moved by the drone's wrong numbers. Nothing here has
flown, and no landing is simulated: the judge looks at the moment the descent would begin.

The permanent tests fly a few of these (test_target_map_flights.py). The whole table, 100 missions a row, is

    python3 tests/platform/target_flights.py --jobs 8

`right` means: every pad was landed on exactly once and nothing else was, within 0.3 m sideways and in height, and the
pad had really been in an image in the last 1.5 s.
"""

import argparse
import math
import random
import sys
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from dataclasses import dataclass, field
from pathlib import Path

if __name__ == '__main__':
    sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'src/target_map'))

from target_map import map_core as core
from target_map.settings import Errors, Kind, Settings

FOCAL, HALF_W, HALF_H = 270.0, 320.0, 180.0  # px: x500_down at 640x360, field of view 1.74 rad
SIZE = 0.5  # m, side of the marker
STEP = 0.1  # s
SPEED = 2.0  # m/s
AREA = 10.0  # m, side of the square that is searched
BOX = 0.6  # m, the highest pad
PIXEL = 0.4  # px, corner noise. Fits the recorded 0.031 m (95 %) of the detector above one marker
RELIABLE = 20.0  # px, the marker's side from which the detector is relied on
LIMIT = 0.3  # m, how far from the pad a descent may begin, sideways and in height


@dataclass
class Case:
    pads: int = 3
    spacing: float = 4.0  # m, the least between two pads
    wander: float = 0.05  # m per axis, slow and bounded. Measured with the simulator's GPS
    walk: float = 0.0  # m per square root of a second and axis, without a bound
    turn: float = 0.0  # degrees a minute: the drone's numbers turn slowly
    lead: float = 0.12  # s. PX4's position is ahead by this much while it moves
    shift: float = 0.0  # m, extra drift during 30 s in which nothing is seen, before the first visit
    heading: float = 3.0  # degrees, one sigma, constant
    tilt: float = 0.5  # degrees, one sigma: half of it in the mount, half changing
    jump: str = ''  # 0.8 m sideways and 0.4 m in height: 'search', or 'descent', as the drone wants to descend
    every: int = 1  # an image every so many steps
    gaps: float = 0.0  # chance for each image that a gap of 1 s begins
    lost: float = 0.1  # share of images that never arrive
    late: float = 1.0  # s, the largest delay
    detect: float = 0.95
    flicker: float = 0.0  # false detections per image, anywhere in view
    sticky: float = 0.0  # false detections per minute that stay at one place for 0.5 to 4 s
    ghosts: int = 0  # things that always look like a pad, but less so from some places
    blink: float = 0.0  # s without sight of a visited pad, as the drone comes near it again
    dark: bool = False  # no camera at all after the search


SOME = {'walk': 0.05, 'turn': 1.0, 'sticky': 2.0, 'every': 2, 'gaps': 0.05, 'blink': 1.5}

# A number after a row is what the approved design gets right of 100 missions there.
ROWS = {
    'calm': ({}, 100),
    'one pad': ({'pads': 1}, None),
    'drift 1.0 m before the visits': ({'shift': 1.0}, 100),
    'drift 1.5 m before the visits': ({'shift': 1.5}, None),
    'drift without a bound, 0.5 m in 100 s': ({'walk': 0.05}, None),
    'drift without a bound, 1.0 m in 100 s': ({'walk': 0.1}, 91),
    'false: 3 images in 10, anywhere': ({'flicker': 0.3}, None),
    'false: 4 a minute, each stays up to 4 s': ({'sticky': 4.0}, 96),
    'false: 2 things that look like a pad': ({'ghosts': 2}, None),
    '5 images a second, with gaps of 1 s': ({'every': 2, 'gaps': 0.05}, 95),
    'jump in the search': ({'jump': 'search'}, None),
    'jump just before a descent': ({'jump': 'descent'}, None),
    'some together': (SOME, 95),
    'some together, and 1.0 m drift': ({**SOME, 'shift': 1.0}, None),
    'camera dark after the search': ({'dark': True}, 0),
}


class World:
    def __init__(self, seed, case):
        self.r, self.c = random.Random(seed), case
        r = self.r
        self.pads = self.layout()
        self.h = r.choice([2.0, 3.0, 4.0, 5.0, 6.0])
        self.wandered = [r.gauss(0, case.wander) for _ in range(3)]
        self.start = list(self.wandered)
        self.walked = [0.0, 0.0, 0.0]  # everything that is not bounded: walk, shift, and moving with turned numbers
        angle = r.uniform(0, 2 * math.pi)
        self.shift_way = (math.cos(angle), math.sin(angle), r.uniform(-0.5, 0.5))
        self.turned, self.turn_way = 0.0, r.choice([-1, 1])
        self.heading = math.radians(r.gauss(0, case.heading))
        half = case.tilt * math.sqrt(0.5)
        self.mount = [math.radians(r.gauss(0, half)) for _ in range(2)]
        self.swing = [math.radians(r.gauss(0, half)) for _ in range(2)]
        self.alike = {}  # for each pad: when it was last seen, and the slow part of the detector's error then
        self.ghosts = [
            (*p, 0.0, r.uniform(0, 2 * math.pi))
            for p in ((r.uniform(0, AREA), r.uniform(0, AREA)) for _ in range(50 * case.ghosts))
            if all(math.dist(p, q[:2]) > 1.5 for q in self.pads)
        ][: case.ghosts]
        self.stuck = []  # (until, x, y)
        self.hidden = {}  # pad: until when
        self.t, self.pos, self.speed = 0.0, [0.0, 0.0, self.h], (0.0, 0.0, 0.0)
        self.epoch, self.queue, self.gap, self.tick, self.blind = 0, [], -1.0, 0, False

    def layout(self):
        places = []
        while len(places) < self.c.pads:
            p = (self.r.uniform(0.5, AREA - 0.5), self.r.uniform(0.5, AREA - 0.5))
            if all(math.dist(p, q) >= self.c.spacing for q in places):
                places.append(p)
        return [(*p, self.r.choice([0.0, BOX])) for p in places]

    # ---- the drone's numbers
    def drone(self):
        """Where the drone thinks it is."""
        off = [
            w - s + k + self.c.lead * v
            for w, s, k, v in zip(self.wandered, self.start, self.walked, self.speed, strict=True)
        ]
        return tuple(p + o for p, o in zip(self.pos, off, strict=True))

    def numbers(self, p):
        """Where a true place is in the drone's present numbers, once it stands still."""
        off = [w - s + k for w, s, k in zip(self.wandered, self.start, self.walked, strict=True)]
        dx, dy, dz = (a - b for a, b in zip(p, self.pos, strict=True))
        c, s = math.cos(self.turned), math.sin(self.turned)
        x, y, z = (a + o for a, o in zip(self.pos, off, strict=True))
        return x + c * dx - s * dy, y + s * dx + c * dy, z + dz

    def drift(self, part):
        """`part` of the extra shift."""
        self.walked = [w + part * self.c.shift * s for w, s in zip(self.walked, self.shift_way, strict=True)]

    def jump(self):
        angle = self.r.uniform(0, 2 * math.pi)
        by = (0.8 * math.cos(angle), 0.8 * math.sin(angle), 0.4)
        self.walked = [k + d for k, d in zip(self.walked, by, strict=True)]
        self.epoch += 1

    def step(self, goal=None, speed=SPEED, camera=True):
        """0.1 s: move towards `goal`, given in the drone's numbers, and take a picture. Returns what arrives."""
        c, r = self.c, self.r
        self.t += STEP
        k = STEP / 40.0  # measured: the wandering changes over about 40 s
        for i in range(3):
            self.wandered[i] += -k * self.wandered[i] + math.sqrt(2 * k) * c.wander * r.gauss(0, 1)
            self.walked[i] += math.sqrt(STEP) * c.walk * (0.5 if i == 2 else 1.0) * r.gauss(0, 1)
        for i in range(2):  # the changing half of the tilt error, over about 2 s
            self.swing[i] += -STEP / 2 * self.swing[i] + math.sqrt(STEP / 2) * math.radians(c.tilt) * r.gauss(0, 1)
        self.turned += self.turn_way * math.radians(c.turn) * STEP / 60
        self.speed = (0.0, 0.0, 0.0)
        if goal is not None:
            way = [a - b for a, b in zip(goal, self.numbers(self.pos), strict=True)]
            length = math.hypot(*way)
            part = min(1.0, speed * STEP / length) if length > 1e-9 else 0.0
            x, y, z = (part * w for w in way)
            co, s = math.cos(self.turned), math.sin(self.turned)
            true = (co * x + s * y, co * y - s * x, z)
            self.pos = [p + m for p, m in zip(self.pos, true, strict=True)]
            self.walked = [w + a - b for w, a, b in zip(self.walked, (x, y, z), true, strict=True)]
            self.speed = (x / STEP, y / STEP, z / STEP)
        self.tick += 1
        if camera and not self.blind and self.tick % c.every == 0 and self.t >= self.gap:
            if r.random() < c.gaps:
                self.gap = self.t + 1.0
            elif r.random() > c.lost:
                delay = 0.1 + (r.uniform(0, c.late) if r.random() < 0.1 else r.uniform(0, 0.1))
                self.queue.append((self.t + delay, self.tick, self.picture()))
        ready = sorted(q for q in self.queue if q[0] <= self.t)
        self.queue = [q for q in self.queue if q[0] > self.t]
        return [q[2] for q in ready]

    # ---- the camera
    def picture(self):
        """The image, and which pads are behind its detections. Only the judge looks at those."""
        c, r = self.c, self.r
        found, truth = [], []
        for i, (x, y, z) in enumerate(self.pads):
            dx, dy, depth = x - self.pos[0], y - self.pos[1], self.pos[2] - z
            if not in_view(dx, dy, depth) or self.t < self.hidden.get(i, 0.0):
                continue
            # A second part of the detector's noise, as large as the quick one but the same for about a second.
            before, slow = self.alike.get(i, (-math.inf, (0.0, 0.0, 0.0)))
            stays = math.exp(before - self.t)
            slow = [stays * v + math.sqrt(1 - stays**2) * r.gauss(0, 1) for v in slow]
            self.alike[i] = self.t, slow
            if r.random() < c.detect * min(1.0, max(0.0, (pixels(dx, dy, depth) - 10) / 10)):
                found.append(((dx, dy, -depth), slow))
                truth.append(i)
        nothing = (0.0, 0.0, 0.0)
        for x, y, z, way in self.ghosts:
            dx, dy, depth = x - self.pos[0], y - self.pos[1], self.pos[2] - z
            lean = math.hypot(dx, dy) / depth  # 0 from straight above, where it fools the detector half the time
            chance = 0.45 * (1 + math.cos(math.atan2(dy, dx) - way) * min(1.0, 2 * lean))
            if in_view(dx, dy, depth) and r.random() < chance:
                found.append(((dx, dy, -depth), nothing))
        wide, high = self.pos[2] * HALF_W / FOCAL - SIZE / 2, self.pos[2] * HALF_H / FOCAL - SIZE / 2
        if r.random() < c.sticky * STEP * c.every / 60:
            x, y = self.pos[0] + r.uniform(-wide, wide), self.pos[1] + r.uniform(-high, high)
            self.stuck.append((self.t + r.uniform(0.5, 4.0), x, y))
        self.stuck = [s for s in self.stuck if s[0] > self.t]
        for _, x, y in self.stuck:
            dx, dy = x - self.pos[0], y - self.pos[1]
            if in_view(dx, dy, self.pos[2]) and r.random() < 0.8:
                found.append(((dx, dy, -self.pos[2]), nothing))
        if r.random() < c.flicker:
            found.append(((r.uniform(-wide, wide), r.uniform(-high, high), -self.pos[2]), nothing))
        r.shuffle(found)
        at = self.drone()
        return core.Image(self.t, at, tuple(self.detection(at, *f) for f in found)), truth

    def detection(self, at, way, slow):
        """What the map gets: the true way from camera to pad, made wrong by the detector and the drone's pose."""
        r = self.r
        distance = math.hypot(*way)
        across = PIXEL * distance / (2 * FOCAL)
        along = PIXEL * distance / max(pixels(way[0], way[1], -way[2]), 8.0)
        g = [r.gauss(0, 1) + s for s in slow]
        x, y, z = (w + across * g[i] + (along - across) * w / distance * g[2] for i, w in enumerate(way))
        a, b = (m + s for m, s in zip(self.mount, self.swing, strict=True))
        h = self.heading + self.turned
        x, y, z = x + b * z, y - a * z, z + a * y - b * x
        x, y = math.cos(h) * x - math.sin(h) * y, math.sin(h) * x + math.cos(h) * y
        # What the detector says about its own error. It knows how large errors usually are, not what they are now.
        flat, down = math.hypot(x, y), max(0.4, -z)
        far = math.hypot(flat, down)
        across, along = PIXEL * far / (2 * FOCAL), PIXEL * far / max(pixels(x, y, down), 8.0)
        side = 2 * math.hypot(across, along * flat / far) ** 2
        up = 2 * math.hypot(across, along * down / far) ** 2
        return core.Detection('pad', (at[0] + x, at[1] + y, at[2] + z), (side, 0.0, side), up)


def pixels(dx, dy, depth):
    """The marker's shorter side in the image."""
    distance = math.sqrt(dx * dx + dy * dy + depth * depth)
    return FOCAL * SIZE / distance * depth / distance


def in_view(dx, dy, depth):
    return (
        depth >= 0.4 and abs(dx) + SIZE / 2 <= depth * HALF_W / FOCAL and abs(dy) + SIZE / 2 <= depth * HALF_H / FOCAL
    )


def lanes(height):
    """A lawn-mower path. The lanes are so close that a pad is well in view from one of them, on the ground or a box."""

    def side(depth):
        reliable = math.sqrt(max(0.0, FOCAL * SIZE * depth / RELIABLE - depth**2))
        return min(depth * HALF_H / FOCAL - SIZE / 2 - 0.3, reliable)

    apart = max(0.5, 0.85 * 2 * min(side(height), side(height - BOX)))
    count = math.ceil(AREA / apart)
    for i in range(count + 1):
        y = min(i * apart, AREA)
        yield from ((0.0, y), (AREA, y)) if i % 2 == 0 else ((AREA, y), (0.0, y))


@dataclass
class Result:
    landings: list = field(default_factory=list)  # (pad or None, sideways, height, s since that pad was truly seen)
    trips: int = 0  # flights to a target that did not end in a landing
    reasons: Counter = field(default_factory=Counter)
    missed: int = 0
    twice: int = 0
    beside: int = 0  # landings next to a pad, with a wrong height, or on something else
    unseen: int = 0  # landings on something that was not seen in the last 1.5 s
    right: bool = False


class Flight:
    """A careful mission: search, then fly to each target, watch from 2 m, and land only when the map allows it."""

    def __init__(self, seed, case):
        self.w, self.c, self.out = World(seed, case), case, Result()
        apart = case.spacing
        self.m = core.TargetMap(Settings('', Errors(), Kind(apart_m=apart), {}))
        self.sight = {}  # pad: when the map last took a picture with it
        self.phase, self.visited, self.landed = 'waiting', [], 0
        self.tell(first=True)
        self.phase = 'moving'

    def tell(self, first=False):
        w = self.w
        self.m.state(
            w.t,
            core.Drone(
                'one',
                first=first,
                airborne=self.phase == 'moving',
                landing=self.phase == 'landing',
                epoch=w.epoch,
                stamp=w.t,
            ),
        )

    def step(self, goal=None, speed=SPEED, camera=True):
        w = self.w
        for i in self.visited:  # a short loss of sight as the drone comes near a visited pad
            if (
                self.c.blink
                and self.phase == 'moving'
                and i not in w.hidden
                and math.dist(w.pos[:2], w.pads[i][:2]) < 2.5
            ):
                if self.left[i]:
                    w.hidden[i] = w.t + self.c.blink
            elif math.dist(w.pos[:2], w.pads[i][:2]) >= 2.5:
                self.left[i] = True
        images = w.step(goal, speed, camera)
        self.tell()
        for img, truth in images:
            if self.m.image(img):
                self.sight.update(dict.fromkeys(truth, img.t))
        self.m.drone_at(w.drone())

    def go(self, goal, limit=30.0, speed=SPEED):
        start = self.w.t
        while math.dist(self.w.numbers(self.w.pos), goal) > 0.1 and self.w.t - start < limit:
            self.step(goal, speed)

    def jump(self):
        self.w.jump()
        self.tell()

    def fly(self):
        w, c, m, out = self.w, self.c, self.m, self.out
        self.left = [False] * len(w.pads)
        path = list(lanes(w.h))
        for i, (x, y) in enumerate(path):
            if c.jump == 'search' and i == len(path) // 2:
                self.jump()
            self.go((x, y, w.h))
        for _ in range(10):
            self.step()
        w.blind = c.dark
        if c.shift:
            for _ in range(300):
                w.drift(1 / 300)
                self.step(camera=False)
        given_up = {}
        for _ in range(40):
            here = w.numbers(w.pos)
            left = [e for e in m.confirmed() if e.mark == core.NO_MARK]
            fresh = [e for e in left if e.id not in given_up]
            todo = fresh or [e for e in left if given_up.get(e.id, 0) < 2]
            if not todo:
                break
            e = min(todo, key=lambda e: math.dist(e.place[:2], here[:2]))
            if not self.visit(e.id):
                given_up[e.id] = given_up.get(e.id, 0) + 1
                out.trips += 1
        pads = [p for p, *_ in out.landings if p is not None]
        out.missed = len(w.pads) - len(set(pads))
        out.twice = len(pads) - len(set(pads))
        out.beside = sum(p is None or d > LIMIT or dz > LIMIT for p, d, dz, age in out.landings)
        out.unseen = sum(age > 1.5 for *_, age in out.landings)
        out.right = not (out.missed or out.twice or out.beside or out.unseen)
        return out

    def visit(self, identity):
        """Fly there, watch, land and mark. False if it was given up."""
        w, m = self.w, self.m
        jumped = False
        wait = 7.0  # s above it: the 5 s that the map asks for, and 2 s of patience
        start, there = w.t, 0.0
        while w.t - start < wait + 10:
            e = m.find(identity)
            if e is None or e.mark == core.MARK_VISITED:
                self.out.reasons['turned out to be a visited one' if e else 'forgotten'] += 1
                return False
            x, y, z = e.place
            here = w.numbers(w.pos)
            low = math.dist((x, y), here[:2]) < 0.3
            goal = (x, y, z + (2.0 if low else 3.0))  # fly there at 3 m, watch from 2 m
            near = low and math.dist(goal, here) < 0.1
            there = there + STEP if near else 0.0
            if self.c.jump == 'descent' and there > 0.9 and not jumped and self.landed == 0:
                jumped = True
                self.jump()
            if near and there >= 1.0 and m.judge(identity, w.t)[0] == core.OK:
                self.land(e)
                return True
            self.step(goal)
            if near and there >= wait:
                break
        self.out.reasons[m.judge(identity, w.t)[1].split(':')[0] or 'never arrived'] += 1
        return False

    def land(self, e):
        w, m, out = self.w, self.m, self.out
        place, identity = e.place, e.id
        d, i = min((math.dist(w.pos[:2], p[:2]), i) for i, p in enumerate(w.pads))
        true = w.numbers(w.pads[i])
        pad = i if d <= 1.0 else None
        out.landings.append((pad, d, abs(place[2] - true[2]), w.t - self.sight.get(i, -math.inf)))
        surface = w.pads[i][2] if pad is not None else 0.0
        self.landed += 1
        here = w.numbers(w.pos)
        self.phase = 'landing'
        self.go((here[0], here[1], here[2] - (w.pos[2] - surface) + 0.1), 8.0, 0.7)
        for _ in range(50):
            self.step()
        self.phase = 'waiting'  # landed and disarmed
        self.tell()
        m.mark('one', identity, core.MARK_VISITED)
        if pad is not None:
            self.visited.append(pad)
            self.left[pad] = False
        self.phase = 'taking off'
        self.tell()
        x, y, z = w.numbers(w.pos)
        self.go((x, y, z + 3.0), 8.0, 1.0)
        self.phase = 'moving'


def fly(seed, **case):
    return Flight(seed, Case(**case)).fly()


def _job(job):
    name, seed = job
    return name, fly(seed, **ROWS[name][0])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--runs', type=int, default=100)
    parser.add_argument('--jobs', type=int, default=8)
    parser.add_argument('--only', default='', help='rows whose name contains this')
    args = parser.parse_args()
    rows = [name for name in ROWS if args.only in name]
    results = {name: [] for name in rows}
    with ProcessPoolExecutor(args.jobs) as pool:
        for name, result in pool.map(_job, [(name, seed) for seed in range(args.runs) for name in rows], chunksize=4):
            results[name].append(result)
    print(f'{args.runs} missions a row. right: %. Then per 100 missions.')
    print(f'{"":42}right design landings missed twice beside unseen trips  why given up')
    short = []
    for name in rows:
        rs = results[name]
        per = 100 / len(rs)
        total = {
            k: per * sum(getattr(r, k) for r in rs) for k in ('right', 'missed', 'twice', 'beside', 'unseen', 'trips')
        }
        landings = per * sum(len(r.landings) for r in rs)
        reasons = Counter()
        for r in rs:
            reasons.update(r.reasons)
        design = ROWS[name][1]
        if design is not None and total['right'] < design - 3:
            short.append(name)
        print(
            f'{name:42}{total["right"]:5.0f} {design if design is not None else "-":>6} {landings:8.0f} '
            f'{total["missed"]:6.0f} {total["twice"]:5.0f} {total["beside"]:6.0f} {total["unseen"]:6.0f} '
            f'{total["trips"]:5.0f}  ' + '; '.join(f'{per * v:.0f} {k}' for k, v in reasons.most_common(2))
        )
        if ROWS[name][0].get('dark') and landings:
            short.append(f'{name}: landed without a camera')
    if short:
        sys.exit(f'below the design: {", ".join(short)}')


if __name__ == '__main__':
    main()
