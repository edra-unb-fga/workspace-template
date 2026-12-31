"""The numbers of the target map: the approved defaults, what a mission or scenario changes, and the checks.

No ROS. tools/scenario.py uses this to check and complete the `target_map` block, the run record keeps the result,
and the node gets exactly that. docs/target-map.md explains every number.
"""

import difflib
from dataclasses import asdict, dataclass, fields, replace


@dataclass(frozen=True)
class Kind:
    """What the map is told about one class of targets."""

    apart_m: float = 2.0  # smallest distance between two. Half of it decides which target a sighting belongs to
    confirm_looks: int = 4  # so many looks ...
    confirm_within_s: float = 3.0  # ... within so many seconds put a target on the list
    look_apart_s: float = 0.2  # sightings closer together count as one look
    forget_after_s: float = 30.0  # something that was never confirmed
    near_m: float = 1.0  # from here ...
    far_m: float = 6.0  # ... to here the detector is reliable. Only from there may a landing begin
    watch_rule: str = 'strict'  # agreement lets a single wrong sighting pause the watch instead of restarting it
    watch_s: float = 5.0  # watched from above for this long (80 % of it is enough)
    watch_looks: int = 10  # ... and always so many looks ...
    watch_looks_found: int = 7  # ... and so many of them that showed it
    watch_gap_s: float = 1.5  # without an image for this long, watching starts again
    found_share: float = 0.7  # ... and in how many of the images it must be. 0: an image without it means nothing
    above_m: float = 0.5  # sideways, within which the drone counts as above a target
    last_seen_s: float = 1.0  # the oldest last sighting on which a landing may begin
    sideways_m: float = 0.15  # 95 % of errors, the largest with which a landing may begin
    height_m: float = 0.15  # ... the same in height
    sighting_max_m: float = 0.35  # one sigma. A sighting worse than that is not used
    visited_gate_m: float = 1.0  # a sighting farther than this never belongs to a visited target
    doubt_share: float = 0.85  # of apart_m: closer than this to a visited one, it may be that one


@dataclass(frozen=True)
class Errors:
    """What the map believes about the drone. It cannot notice if the truth is worse."""

    tilt_deg: float = 0.5  # how well the tilt of the camera is known
    heading_deg: float = 3.0  # how well the heading is known
    delay_s: float = 0.12  # by how much the drone's position runs ahead or behind while it moves
    drift_m: float = 0.03  # per square root of a second: how fast an unseen place gets uncertain
    jump_m: float = 0.5  # how far off a place may be after a position jump


TOPIC = '/perception/aruco/optical'
BLOCK = 'target_map'
FIELDS = ('detections', 'position_errors', 'targets')
DEFAULT = 'default'
LARGEST = 1e6  # no number of the block means anything above this
NOT_ZERO_OK = {'found_share', 'tilt_deg', 'heading_deg', 'delay_s', 'drift_m', 'jump_m'}  # these may be 0
# The direction in which a change makes a landing easier: +1 larger, -1 smaller.
LOOSER = {
    'apart_m': -1,
    'confirm_looks': -1,
    'confirm_within_s': 1,
    'look_apart_s': -1,
    'sighting_max_m': 1,
    'far_m': 1,
    'near_m': -1,
    'watch_s': -1,
    'watch_looks': -1,
    'watch_looks_found': -1,
    'watch_gap_s': 1,
    'found_share': -1,
    'above_m': 1,
    'last_seen_s': 1,
    'sideways_m': 1,
    'height_m': 1,
    'doubt_share': -1,
    'visited_gate_m': 1,
    'tilt_deg': -1,
    'heading_deg': -1,
    'delay_s': -1,
    'drift_m': -1,
    'jump_m': -1,
}


@dataclass(frozen=True)
class Settings:
    detections: str
    errors: Errors
    default: Kind
    classes: dict  # class id -> Kind, only of the classes that were named

    def kind(self, class_id):
        return self.classes.get(class_id, self.default)


def _known(mapping, allowed, path):
    if not isinstance(mapping, dict):
        raise ValueError(f'{path}: must be a mapping of names to values')
    for key in mapping:
        if key not in allowed:
            close = difflib.get_close_matches(str(key), list(allowed), n=1)
            hint = f' (did you mean {close[0]}?)' if close else ''
            raise ValueError(f'{path}.{key}: unknown setting{hint}')


def _values(mapping, cls, path):
    """Check the numbers that a block gives for one of the two dataclasses."""
    types = {field.name: field.type for field in fields(cls)}
    _known(mapping, types, path)
    out = {}
    for name, value in mapping.items():
        if name == 'watch_rule':
            if value not in ('strict', 'agreement'):
                raise ValueError(f'{path}.watch_rule: choose strict or agreement')
            out[name] = value
            continue
        whole = types[name] in (int, 'int')
        low = 0 if name in NOT_ZERO_OK else 1e-9
        if isinstance(value, bool) or not isinstance(value, int if whole else (int, float)):
            raise ValueError(f'{path}.{name}: must be a {"whole " if whole else ""}number, not {value!r}')
        if not low <= value <= LARGEST:  # written so that not-a-number fails
            least = '0 or more' if low == 0 else 'above 0'
            raise ValueError(f'{path}.{name}: must be {least} and at most {LARGEST:g}, not {value!r}')
        out[name] = value if whole else float(value)
    return out


def _consistent(kind, path):
    if kind.near_m >= kind.far_m:
        raise ValueError(f'{path}.near_m: must be below far_m, which is {kind.far_m:g}')
    if kind.watch_looks_found > kind.watch_looks:
        raise ValueError(f'{path}.watch_looks_found: must not be above watch_looks, which is {kind.watch_looks}')
    if kind.found_share == 0:
        why = 'an image without the target must count, or what only now and then looks like one is landed on'
        raise ValueError(f'{path}.found_share: 0 is refused: {why}')
    if kind.found_share > 1:
        raise ValueError(f'{path}.found_share: must be between 0 and 1, not {kind.found_share:g}')


def check_block(block, path=BLOCK):
    """One `target_map` block as somebody wrote it, with its numbers as the map uses them. Raises ValueError."""
    if block is None:
        return {}
    _known(block, FIELDS, path)
    out = dict(block)
    if 'detections' in block and (not isinstance(block['detections'], str) or not block['detections']):
        raise ValueError(f'{path}.detections: must be the name of a topic, such as {TOPIC}')
    if 'position_errors' in block:
        out['position_errors'] = _values(block['position_errors'], Errors, f'{path}.position_errors')
    targets = block.get('targets', {})
    if not isinstance(targets, dict):
        raise ValueError(f'{path}.targets: must be a mapping from a class, or {DEFAULT}, to its settings')
    out['targets'] = {}
    for name, values in targets.items():
        if not isinstance(name, str) or not name:
            raise ValueError(f'{path}.targets: a class is a text, such as "DICT_4X4_50:7", not {name!r}')
        out['targets'][name] = _values(values, Kind, f'{path}.targets.{name}')
    return out


def parse(block):
    """From a block, complete or not, to what the map uses."""
    block = check_block(block)
    targets = block.get('targets', {})
    default = Kind(**targets.get(DEFAULT, {}))
    classes = {name: replace(default, **values) for name, values in targets.items() if name != DEFAULT}
    for name, kind in {DEFAULT: default, **classes}.items():
        _consistent(kind, f'{BLOCK}.targets.{name}')
    errors = Errors(**block.get('position_errors', {}))
    return Settings(block.get('detections', TOPIC), errors, default, classes)


def complete(*blocks):
    """The full block, with every number, from several partial ones. A later one wins, and a class wins over `default`."""
    merged = {'position_errors': {}, 'targets': {}}
    for block in map(check_block, blocks):
        merged['detections'] = block.get('detections', merged.get('detections', TOPIC))
        merged['position_errors'] |= block.get('position_errors', {})
        for name, values in block.get('targets', {}).items():
            merged['targets'][name] = merged['targets'].get(name, {}) | values
    full = parse(merged)
    targets = {name: asdict(kind) for name, kind in {DEFAULT: full.default, **full.classes}.items()}
    return {'detections': full.detections, 'position_errors': asdict(full.errors), 'targets': targets}


def warnings(settings):
    """One line for each number that makes a landing easier than the approved default does."""
    out = []
    pairs = [('position_errors', settings.errors, Errors())]
    pairs += [
        (f'targets.{name}', kind, Kind()) for name, kind in {DEFAULT: settings.default, **settings.classes}.items()
    ]
    for path, given, approved in pairs:
        if isinstance(given, Kind) and given.watch_rule == 'agreement':
            out.append(f'{BLOCK}.{path}.watch_rule allows isolated wrong sightings without restarting the watch')
        for name, way in LOOSER.items():
            value, usual = getattr(given, name, None), getattr(approved, name, None)
            if value is not None and (value - usual) * way > 0:
                out.append(f'{BLOCK}.{path}.{name} is {value:g}, looser than the default {usual:g}')
    return out
