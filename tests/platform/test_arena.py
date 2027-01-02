"""Arena files: what the resolver accepts, and what it tells the author of a wrong one."""

import copy
import importlib.util
import math

import pytest
import yaml

import edra_pytest

ROOT = edra_pytest.repo_root()
spec = importlib.util.spec_from_file_location('scenario', ROOT / 'tools/scenario.py')
scenario = importlib.util.module_from_spec(spec)
spec.loader.exec_module(scenario)

SCENARIO = {
    'schema': 2,
    'name': 'find',
    'vehicle': 'x500_down',
    'arena': 'field',
    'mission': {'name': 'hover', 'package': 'reference_missions'},
}
ARENA = {
    'schema': 1,
    'name': 'field',
    'world': 'default',
    'takeoff': {'position_enu_m': [-4, 1], 'yaw_rad': 0.3},
    'objects': [
        {'name': 'near', 'position_enu_m': [3, 0], 'pad_size_m': 1.0, 'marker': {'id': 7}},
        {
            'name': 'far',
            'position_enu_m': [0, 9],
            'yaw_rad': 1.2,
            'height_m': 0.6,
            'pad_size_m': 1,
            'marker': {'id': 7},
        },
        {'name': 'bare', 'position_enu_m': [5, 5], 'pad_size_m': 0.8},
        {'name': 'painted', 'position_enu_m': [6, 5], 'marker': {'id': 3, 'dictionary': 'DICT_5X5_100', 'size_m': 0.2}},
    ],
}


@pytest.fixture
def resolve(tmp_path):
    def run(layout=ARENA, options=None, **fields):
        (tmp_path / 'arenas').mkdir(exist_ok=True)
        (tmp_path / 'arenas' / 'field.yaml').write_text(yaml.safe_dump(layout))
        (tmp_path / 'find.yaml').write_text(yaml.safe_dump(SCENARIO | fields))
        return scenario.load_scenario('find', root=tmp_path, **(options or {}))

    return run


def _error(resolve, *args, **kwargs):
    with pytest.raises(scenario.ScenarioError) as failure:
        resolve(*args, **kwargs)
    assert '\n' not in str(failure.value)
    return str(failure.value)


def test_moving_the_takeoff_point_moves_nothing_else(resolve):
    before = resolve()
    moved = copy.deepcopy(ARENA)
    moved['takeoff'] = {'position_enu_m': [0, 9], 'height_m': 0.6, 'yaw_rad': -2}
    after = resolve(moved)
    assert before['spawn_pose_enu'] == [-4, 1, 0, 0, 0, 0.3]
    assert after['spawn_pose_enu'] == [0, 9, 0.6, 0, 0, -2]
    assert before['arena']['objects'] == after['arena']['objects']


def test_objects_keep_their_places_and_get_defaults(resolve):
    data = resolve()
    assert (data['world'], data['world_package']) == ('default', None)
    near, far, bare, painted = data['arena']['objects']
    seven = {'id': 7, 'dictionary': 'DICT_4X4_50', 'size_m': 0.5}
    assert near['marker'] == far['marker'] == seven
    assert (near['position_enu_m'], near['height_m'], near['yaw_rad']) == ([3, 0], 0.02, 0)
    assert (far['position_enu_m'], far['height_m'], far['yaw_rad']) == ([0, 9], 0.6, 1.2)
    assert 'marker' not in bare
    assert painted['height_m'] == 0.001 and 'pad_size_m' not in painted
    # The spawn-relative fixture of other scenarios does not exist here.
    assert 'marker' not in data and 'distractors' not in data


def test_external_world(resolve):
    data = resolve(ARENA | {'world': {'package': 'my_worlds', 'name': 'hall'}})
    assert (data['world'], data['world_package']) == ('hall', 'my_worlds')


@pytest.mark.parametrize('target_id', [7, 42])
def test_detector_setting_is_independent_of_the_objects(resolve, target_id):
    perception = {'kind': 'aruco', 'target_id': target_id, 'marker_size_m': 0.31}
    data = resolve(perception=perception, evaluation={'ground_truth': True})
    aruco = scenario.aruco_node(data)
    assert aruco['parameters']['target_id'] == target_id and aruco['parameters']['marker_size_m'] == 0.31
    assert data['evaluation'] == {'ground_truth': True, 'expect_target': False, 'targets': []}


def test_another_arena_for_the_same_scenario(resolve, tmp_path):
    (tmp_path / 'arenas').mkdir()
    other = ARENA | {'name': 'other', 'takeoff': {'position_enu_m': [9, 9]}, 'objects': []}
    (tmp_path / 'arenas/other.yaml').write_text(yaml.safe_dump(other))
    data = resolve(options={'arena': 'other'})
    assert data['arena']['name'] == 'other' and data['spawn_pose_enu'][:2] == [9, 9]


@pytest.mark.parametrize(
    'height,yaw,position,error',
    [
        (0, 0, [0, 0], 'inside base; use 0.5 to start on it'),
        (0, 0, [0.4, 0], 'inside base; move the takeoff point away'),
        (0, 0, [0.95, 0], 'inside base; move the takeoff point away'),
        (0, 0, [1.0, 0], None),
        # The corner of a pad turned by 45 degrees reaches further than its side.
        (0, 0.785398, [0, 1.2], 'inside base; move the takeoff point away'),
        (0, 0, [0, 1.2], None),
        (0.5, 0, [0, 0], None),
        (0.5, 0, [0.35, 0], None),
        # Over the edge the drone would fall and turn over.
        (0.5, 0, [0.45, 0], 'nothing holds the drone at 0.5 m'),
        (0.5, 0, [1.0, 0], 'nothing holds the drone at 0.5 m'),
        (3, 0, [0, 0], 'nothing holds the drone at 3 m'),
    ],
)
def test_takeoff_needs_a_pad_or_free_ground(resolve, height, yaw, position, error):
    pad = {'name': 'base', 'position_enu_m': [0, 0], 'height_m': 0.5, 'yaw_rad': yaw, 'pad_size_m': 1.1}
    arena = ARENA | {'takeoff': {'position_enu_m': position, 'height_m': height}, 'objects': [pad]}
    if error is None:
        assert resolve(arena)['spawn_pose_enu'][2] == height
    else:
        assert 'takeoff.height_m: ' in (message := _error(resolve, arena)) and error in message


def test_external_world_may_hold_the_drone_higher_up(resolve):
    high = {'world': {'package': 'my_worlds', 'name': 'hill'}, 'takeoff': {'position_enu_m': [-4, 1], 'height_m': 8}}
    assert resolve(ARENA | high)['spawn_pose_enu'][2] == 8


@pytest.mark.parametrize('marker,pad', [(0.56, 0.7), (0.28, 0.35), (0.07, 0.0875)])
def test_pad_may_be_exactly_as_wide_as_the_marker_needs(resolve, marker, pad):
    item = {'name': 'x', 'position_enu_m': [5, 5], 'pad_size_m': pad, 'marker': {'id': 7, 'size_m': marker}}
    assert resolve(ARENA | {'objects': [item]})['arena']['objects'][0]['pad_size_m'] == pad


def test_marker_without_a_pad_cannot_float_over_flat_ground(resolve):
    marker = {'name': 'm', 'position_enu_m': [5, 5], 'height_m': 0.5, 'marker': {'id': 7}}
    arena = ARENA | {'objects': [marker]}
    assert 'objects[0].height_m: a marker without a pad would float here; add pad_size_m' in _error(resolve, arena)
    assert resolve(arena | {'world': {'package': 'my_worlds', 'name': 'hill'}})


@pytest.mark.parametrize(
    'east,yaw,size,overlap',
    [
        (0, 0, 1.0, True),
        (0, 0, 0.2, True),  # One inside the other.
        (0.9, 0, 1.0, True),
        (1.0, 0, 1.0, False),  # Side by side.
        # A pad turned by 45 degrees reaches 0.707 m, not 0.5 m, towards its neighbour.
        (1.15, 0.785398, 1.0, True),
        (1.25, 0.785398, 1.0, False),
    ],
)
def test_pads_must_not_overlap(resolve, east, yaw, size, overlap):
    pads = [
        {'name': 'one', 'position_enu_m': [5, 5], 'pad_size_m': 1.0},
        {'name': 'two', 'position_enu_m': [5 + east, 5], 'yaw_rad': yaw, 'pad_size_m': size},
    ]
    for objects in (pads, pads[::-1]):
        if overlap:
            message = f'objects[1].position_enu_m: {objects[1]["name"]} overlaps {objects[0]["name"]}'
            assert message in _error(resolve, ARENA | {'objects': objects})
        else:
            assert resolve(ARENA | {'objects': objects})


def test_landing_time_counts_the_height_of_the_takeoff_point(resolve, monkeypatch):
    monkeypatch.setattr(scenario, 'DEFAULT_RECOVERY_TIMEOUT_S', 20)
    resolve()
    tower = {'name': 'tower', 'position_enu_m': [-4, 1], 'height_m': 8, 'pad_size_m': 1}
    high = ARENA | {'takeoff': {'position_enu_m': [-4, 1], 'height_m': 8}, 'objects': [tower]}
    assert 'too short to land from 10 m' in _error(resolve, high)


@pytest.mark.parametrize(
    'patch,message',
    [
        ({'objekts': []}, 'objekts: unknown field (did you mean objects?)'),
        ({'schema': 2}, 'schema: must be 1'),
        ({'schema': True}, 'schema: must be 1'),
        ({'name': 'other'}, 'name: must be field'),
        ({'world': None}, 'world: unknown world None'),
        ({'world': []}, 'world: unknown world []'),
        ({'world': 'moon'}, "world: unknown world 'moon'; available: aruco, default"),
        ({'world': 'marker'}, "world: not for arenas, it brings its own marker: 'marker'; available: aruco, default"),
        ({'world': 'benchmark_yard'}, 'world: not for arenas, it brings its own marker'),
        ({'world': {'package': 'p', 'name': 'n', 'path': 'x'}}, 'world.path: unknown field'),
        ({'takeoff': None}, 'takeoff: must be a mapping'),
        ({'takeoff': {}}, 'takeoff.position_enu_m: must be [east, north]'),
        ({'takeoff': {'position_enu_m': [0, 0, 0]}}, 'takeoff.position_enu_m: must be [east, north]'),
        ({'takeoff': {'position_enu_m': [0, 0], 'yaw': 1}}, 'takeoff.yaw: unknown field (did you mean yaw_rad?)'),
        ({'objects': None}, 'objects: must be a list'),
        ({'objects': ['pad']}, 'objects[0]: must be a mapping'),
        ({'objects': [ARENA['objects'][0]] * 2}, 'objects[1].name: near is used twice'),
    ],
)
def test_wrong_arena_names_file_and_field(resolve, tmp_path, patch, message):
    error = _error(resolve, ARENA | patch)
    assert error.startswith(f'{tmp_path}/find.yaml: arena: {tmp_path}/arenas/field.yaml: {message}'), error


@pytest.mark.parametrize(
    'patch,message',
    [
        ({'heigth_m': 1}, 'heigth_m: unknown field (did you mean height_m?)'),
        ({'name': 'a b'}, 'name must be an identifier'),
        ({'position_enu_m': [1, float('nan')]}, 'position_enu_m: must be [east, north]'),
        ({'position_enu_m': [1, True]}, 'position_enu_m: must be [east, north]'),
        ({'height_m': -1}, 'height_m: must be'),
        ({'height_m': 0}, 'height_m: must be above 0'),
        ({'yaw_rad': 'north'}, 'yaw_rad: must be an angle'),
        ({'pad_size_m': 0}, 'pad_size_m: must be a length above 0'),
        ({'pad_size_m': 0.6}, 'pad_size_m: a 0.5 m marker and its white border need a pad of 0.625 m or more'),
        ({'marker': 7}, 'marker: must be a mapping'),
        ({'marker': {}}, 'marker.id: is required'),
        ({'marker': {'id': 7, 'yaw_rad': 1}}, 'marker.yaw_rad: unknown field'),
        ({'marker': {'id': 50}}, 'marker dictionary/id'),
        ({'marker': {'id': 7, 'size_m': -1}}, 'marker.size_m'),
    ],
)
def test_wrong_object_names_its_place_in_the_list(resolve, patch, message):
    arena = copy.deepcopy(ARENA)
    arena['objects'][0] |= patch
    error = _error(resolve, arena)
    assert 'arenas/field.yaml: ' in error and f'objects[0].{message}' in error, error


def test_object_needs_a_marker_or_a_pad(resolve):
    arena = ARENA | {'objects': [{'name': 'x', 'position_enu_m': [1, 1]}]}
    assert 'objects[0].marker: an object needs' in _error(resolve, arena)


@pytest.mark.parametrize(
    'fields,options,message',
    [
        ({'world': 'default'}, {}, 'world: comes from the arena'),
        ({'spawn_pose_enu': [0] * 6}, {}, 'spawn_pose_enu: comes from the arena'),
        ({'marker': {}}, {}, 'marker: comes from the arena'),
        ({'distractors': []}, {}, 'distractors: comes from the arena'),
        ({'arena': None}, {}, 'arena: must be the name of an arena without .yaml'),
        ({'arena': '../field'}, {}, 'arena: must be the name of an arena without .yaml'),
        ({}, {'world': 'marker'}, '--world: this scenario names an arena'),
        ({'evaluation': {'expect_target': False}}, {}, 'evaluation.expect_target: comes from the arena'),
        ({'evaluation': {'targets': ['near']}}, {}, 'evaluation.targets: comes from the arena'),
        *(({'evaluation': wrong}, {}, 'evaluation must be a mapping') for wrong in (None, True, 42, ['targets'])),
    ],
)
def test_scenario_cannot_contradict_its_arena(resolve, tmp_path, fields, options, message):
    assert _error(resolve, options=options, **fields).startswith(f'{tmp_path}/find.yaml: {message}')


@pytest.mark.parametrize('name', ['field.yaml', 'arenas/field'])
def test_wrong_arena_option_is_not_blamed_on_the_scenario(resolve, name):
    assert _error(resolve, options={'arena': name}).startswith('--arena: must be the name of an arena without .yaml')


def test_arena_option_needs_a_scenario_with_an_arena(tmp_path):
    plain = {key: value for key, value in SCENARIO.items() if key != 'arena'} | {'world': 'default'}
    (tmp_path / 'find.yaml').write_text(yaml.safe_dump(plain))
    with pytest.raises(scenario.ScenarioError, match='--arena: this scenario names a world'):
        scenario.load_scenario('find', root=tmp_path, arena='field')


def test_arenas_are_found_beside_the_scenarios_of_every_workspace(tmp_path, monkeypatch):
    for part in ('platform', 'mine'):
        (tmp_path / part / 'arenas').mkdir(parents=True)
    (tmp_path / 'platform/arenas/field.yaml').write_text(yaml.safe_dump(ARENA))
    (tmp_path / 'mine/find.yaml').write_text(yaml.safe_dump(SCENARIO))
    monkeypatch.setenv('REFERENCE_SCENARIO_PATH', f'{tmp_path}/platform:{tmp_path}/mine')
    assert scenario.load_scenario('find')['arena']['name'] == 'field'
    with pytest.raises(scenario.ScenarioError, match=r"arena: Unknown arena 'feild' \(did you mean field\?\)"):
        scenario.load_scenario('find', arena='feild')
    (tmp_path / 'mine/arenas/field.yaml').write_text(yaml.safe_dump(ARENA))
    with pytest.raises(scenario.ScenarioError, match="Duplicate arena name 'field'"):
        scenario.load_scenario('find')


def test_judge_distinguishes_pads_with_the_same_marker(resolve):
    data = resolve(ARENA | {'landing_pad': 'far'})
    assert data['arena']['landing_pad'] == 'far'
    assert 'landing_pad' not in data['evaluation']


@pytest.mark.parametrize('name', ['missing', 'bare', 'painted'])
def test_expected_landing_needs_a_marked_pad(resolve, name):
    assert 'landing_pad: expected a pad with a marker' in _error(resolve, ARENA | {'landing_pad': name})


DRAWN = {'name': 'art', 'position_enu_m': [5, 5], 'drawing': {'file': 'wide.svg', 'size_m': [2.0, 0.5]}}


@pytest.fixture
def drawn(resolve, tmp_path):
    (tmp_path / 'drawings').mkdir()
    (tmp_path / 'drawings/wide.svg').write_text('<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 4 1"/>')

    def run(*objects, **fields):
        return resolve(ARENA | {'objects': list(objects)} | fields)

    return run


def test_a_pad_may_carry_a_drawing(drawn):
    item = drawn(DRAWN, landing_pad='art')['arena']['objects'][0]
    assert item['drawing'] == {'file': 'wide.svg', 'size_m': [2.0, 0.5]}
    assert item['height_m'] == 0.02 and 'pad_size_m' not in item and 'marker' not in item


@pytest.mark.parametrize(
    'patch,message',
    [
        ({'marker': {'id': 7}}, 'marker: a drawing takes the place of the marker'),
        ({'pad_size_m': 2.0}, 'pad_size_m: a drawing takes the place of the marker and gives the pad its size'),
        ({'drawing': 'wide.svg'}, 'drawing must be a mapping'),
        ({'drawing': {'file': 'wide.svg'}}, 'drawing.size_m: missing'),
        ({'drawing': {'file': 'wide.svg', 'size_m': 2.0}}, 'drawing.size_m: must be [width, height] in metres'),
        ({'drawing': {'file': 'wide.svg', 'size_m': [2.0, 0]}}, 'drawing.size_m: must be [width, height]'),
        ({'drawing': {'file': 'gone.svg', 'size_m': [1, 1]}}, 'drawing.file: no drawing gone.svg'),
        ({'drawing': {'file': 'a/wide.svg', 'size_m': [1, 1]}}, "drawing.file: 'a/wide.svg' is not the name"),
    ],
)
def test_wrong_drawing_names_the_field(drawn, patch, message):
    with pytest.raises(scenario.ScenarioError) as failure:
        drawn(DRAWN | patch)
    assert f'objects[0].{message}' in str(failure.value)


# The pad is 2 m by 0.5 m: a square of 1 m beside its long side may come to 0.25 m, beside its short side only to 1 m.
@pytest.mark.parametrize(
    'east,north,yaw,overlap',
    [
        (0, 0.74, 0, True),
        (0, 0.75, 0, False),
        (1.49, 0, 0, True),
        (1.5, 0, 0, False),
        (0.74, 0, math.pi / 2, True),
        (0.75, 0, math.pi / 2, False),
    ],
)
def test_a_drawn_pad_overlaps_by_its_own_sides(drawn, east, north, yaw, overlap):
    square = {'name': 'other', 'position_enu_m': [5 + east, 5 + north], 'pad_size_m': 1.0}
    for objects in ([DRAWN | {'yaw_rad': yaw}, square], [square, DRAWN | {'yaw_rad': yaw}]):
        if overlap:
            with pytest.raises(scenario.ScenarioError, match='overlaps'):
                drawn(*objects)
        else:
            drawn(*objects)


@pytest.mark.parametrize(
    'position,error',
    [
        ([5.75, 5.0], None),  # On the long side of the pad.
        ([5.0, 5.75], 'nothing holds the drone'),  # As far across its short side.
    ],
)
def test_takeoff_from_a_drawn_pad_counts_its_sides(drawn, position, error):
    pad = DRAWN | {'height_m': 0.5, 'drawing': {'file': 'wide.svg', 'size_m': [2.0, 0.5]}}
    takeoff = {'position_enu_m': position, 'height_m': 0.5}
    if error:
        with pytest.raises(scenario.ScenarioError, match=error):
            drawn(pad, takeoff=takeoff)
    else:
        assert drawn(pad, takeoff=takeoff)['spawn_pose_enu'][2] == 0.5
