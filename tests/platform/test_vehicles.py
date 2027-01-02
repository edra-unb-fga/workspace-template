"""Vehicle files: what the platform accepts, and what it tells the author of a wrong one."""

import re
import sys
from dataclasses import fields

import pytest
import yaml

import edra_pytest
import px4_settings
import scenario
import yamlio

ROOT = edra_pytest.repo_root()
sys.path.insert(0, str(ROOT / 'src/camera_tools'))
sys.path.insert(0, str(ROOT / 'src/px4_flight_adapter'))
from camera_tools.topics import CAMERA_IMAGE_TOPIC, OPTICAL_FRAME  # noqa: E402
from px4_flight_adapter.flight_core import RELATIVE_MARGIN  # noqa: E402
from px4_flight_adapter.flight_types import Numbers  # noqa: E402
from px4_flight_adapter.vehicle import flight_parameters, mission_parameters  # noqa: E402

SHIPPED = sorted(path.stem for path in (ROOT / 'vehicles').glob('*.yaml'))
X500 = yamlio.load_unique((ROOT / 'vehicles/x500.yaml').read_text())
MEASURED = {'divisor_m_s2': 4.0, 'lead_s': 0.5, 'measured_with': X500['braking']['measured_with']}


@pytest.fixture
def load(tmp_path, monkeypatch):
    """Load `mine` from a workspace of its own. A field that is None is left out of the file."""
    (tmp_path / 'scenarios').mkdir()
    (tmp_path / 'vehicles').mkdir()
    monkeypatch.setenv('REFERENCE_SCENARIO_PATH', str(tmp_path / 'scenarios'))

    def run(fields, name='mine', *, simulated=True, **others):
        for file, content in {name: fields, **others}.items():
            text = content
            if isinstance(content, dict):
                complete = {'schema': 2, 'name': file} | content
                text = yaml.safe_dump({k: v for k, v in complete.items() if v is not None})
            (tmp_path / f'vehicles/{file}.yaml').write_text(text)
        return scenario.load_vehicle(name, simulated=simulated)

    return run


def copy(**changes):
    """A full copy of x500.yaml with changes, as somebody makes who does not use based_on."""
    limits = X500['limits'] | changes.pop('limits', {})
    return {k: v for k, v in X500.items() if k != 'name'} | {'limits': limits} | changes


# docs/vehicles.md shows these to the reader.
MISTAKES = [
    ({'based_on': 'x5000'}, "based_on: Unknown vehicle 'x5000' (did you mean x500?)"),
    ({'based_on': 'x500', 'name': 'other'}, 'schema must be 2 and name must be mine'),
    ({'based_on': 'x500', 'schema': True}, 'schema must be 2 and name must be mine'),
    ({'based_on': 'x500', 'camera': {}}, 'camera: unknown field (did you mean cameras?)'),
    (copy(simulation={'model': 'x500'}), 'simulation.airframe: missing'),
    (
        {'based_on': 'x500', 'simulation': {'airframe': 'x500'}},
        "simulation.airframe: must be the number of one of PX4's airframes, such as 4001",
    ),
    ({'based_on': 'x500', 'limits': {'tilt': 30}}, 'limits.tilt: unknown field'),
    ({'based_on': 'x500', 'limits': {'tilt_deg': '30°'}}, "limits.tilt_deg must be a number above 0, not '30°'"),
    (
        {'based_on': 'x500', 'limits': {'sideways_speed_m_s': 8}},
        'braking: no numbers that were measured with this sideways_speed_m_s. Measure where the drone stops',
    ),
    ({'based_on': 'x500', 'allowed_space': {'min_height_m': 30}}, 'allowed_space.max_height_m: must be above'),
    (
        {'based_on': 'x500', 'allowed_space': {'low_speed_m_s': 0}},
        'allowed_space.low_speed_m_s must be a number above 0',
    ),
    ({'based_on': 'x500', 'allowed_space': {'low_height_m': 0}}, 'allowed_space.low_height_m must be a number above 0'),
    (
        {'based_on': 'x500', 'allowed_space': {'low_sideways_m': -1}},
        'allowed_space.low_sideways_m must be a number above 0',
    ),
    ({'based_on': 'x500', 'supervisor': 'radio'}, 'supervisor: radio cannot take over yet. Only nobody is supported'),
    (
        {'based_on': 'x500', 'position': {'sources': ['lidar']}},
        "position.sources: 'lidar' is not supported yet; only gps, sim_truth can be checked",
    ),
    ({'based_on': 'x500', 'position': {'sources': ['flow']}}, "position.sources: 'flow' is not supported yet"),
    ({'based_on': 'x500', 'position': {'sources': ['vision']}}, "position.sources: 'vision' is not supported yet"),
    (
        {'based_on': 'x500', 'position': {'sources': ['gps', 'sim_truth']}},
        'position.sources: gps and sim_truth cannot be combined',
    ),
    ({'based_on': 'x500', 'position': {'sources': ['gps', 'gps']}}, 'position.sources: duplicate position source'),
    ({'based_on': 'x500', 'position': {'sources': []}}, 'position.sources: must be a non-empty list'),
    ({'based_on': 'x500', 'cameras': {'Front': {}}}, 'cameras.Front: a camera name has small'),
    ({'based_on': 'x500', 'cameras': {'front': {'sensor': 'c'}}}, 'cameras.front.sensor: unknown field'),
    (
        {'based_on': 'x500', 'cameras': {'front': {}}},
        'simulation.cameras.front: missing sensor mapping for camera front',
    ),
    ({'based_on': 'x500', 'simulation': {'model': 'my drone'}}, 'simulation.model must be an identifier'),
    ({'based_on': 'x500', 'simulation': {'model': {'package': 'p'}}}, 'simulation.model'),
    ({'based_on': 'x500', 'flight': {'tolerance': 0.2}}, 'flight.tolerance: unknown field (did you mean tolerance_m?)'),
    ({'based_on': 'x500', 'flight': {'settle_time_s': '2 s'}}, "flight.settle_time_s must be a number above 0, not '2"),
    ({'based_on': 'x500', 'flight': {'slow_m_s': 0}}, 'flight.slow_m_s must be a number above 0, not 0'),
    ({'based_on': 'x500', 'flight': {'hover_limit_s': -1}}, 'flight.hover_limit_s must be a number, or 0 for no limit'),
    ({'based_on': 'x500', 'shape': {'radius': 0.5}}, 'shape.radius: unknown field (did you mean radius_m?)'),
    ({'based_on': 'x500', 'shape': {'feet_m': -0.1}}, 'shape.feet_m must be a number above 0, not -0.1'),
    (copy(shape={'radius_m': 0.4}), 'shape.feet_m: missing'),
    ('schema: 2\nname: [', 'cannot read'),
    ('- a list', ''),
]


@pytest.mark.parametrize(('fields', 'message'), MISTAKES)
def test_a_wrong_vehicle_file_is_refused_in_one_line(load, tmp_path, fields, message):
    with pytest.raises(scenario.ScenarioError) as error:
        load(fields)
    assert str(error.value).startswith(f'{tmp_path}/vehicles/mine.yaml: ') and '\n' not in str(error.value)
    assert message in str(error.value)


@pytest.mark.parametrize(
    'field', [field for field in scenario.VEHICLE_FIELDS if field not in ('based_on', 'flight', 'position')]
)
def test_a_vehicle_on_its_own_has_to_say_everything(load, field):
    fields = copy() | {'name': 'mine'}
    assert load(dict(fields))['name'] == 'mine'
    with pytest.raises(scenario.ScenarioError, match=rf'{field}(: missing| must be)'):
        load(fields | {field: None})


@pytest.mark.parametrize('field', scenario.VEHICLE_FIELDS[2:])
@pytest.mark.parametrize('value', [None, 5, -1, 'text', [], ['a'], {'a': 1}, True])
def test_no_value_crashes_the_reader(load, field, value):
    text = yaml.safe_dump({'schema': 2, 'name': 'mine', 'based_on': 'x500'} | {field: value})
    try:
        load(text)
    except scenario.ScenarioError as error:
        assert field in str(error) or 'based_on' in str(error)


@pytest.mark.parametrize('field', px4_settings.LIMITS)
def test_new_limits_need_new_braking_numbers(load, field):
    limits = {field: X500['limits'][field] * 1.1}
    with pytest.raises(scenario.ScenarioError, match=rf'braking: .* measured with this {field}\. Measure where'):
        load({'based_on': 'x500', 'limits': limits})
    measured = MEASURED['measured_with'] | {k: v for k, v in limits.items() if k in scenario.BRAKING_LIMITS}
    vehicle = load({'based_on': 'x500', 'limits': limits, 'braking': MEASURED | {'measured_with': measured}})
    assert vehicle['limits'] == X500['limits'] | limits
    assert vehicle['braking']['divisor_m_s2'] == 4.0


@pytest.mark.parametrize('field', scenario.BRAKING_LIMITS)
def test_braking_numbers_that_were_measured_with_other_limits_are_refused(load, field):
    changed = {field: X500['limits'][field] * 1.1}
    with pytest.raises(scenario.ScenarioError, match=rf'braking: .*{field}'):
        load(copy(limits=changed))
    # Copied along with the base's numbers, they are no more the vehicle's own than before.
    with pytest.raises(scenario.ScenarioError, match=rf'braking: .*{field}'):
        load({'based_on': 'x500', 'limits': changed, 'braking': X500['braking']})


def test_a_vehicle_says_only_what_differs_from_its_base(load):
    space = {'allowed_space': {'max_height_m': 5}}
    top = {'based_on': 'middle', 'simulation': {'cameras': {'eye': 'c'}}, 'cameras': {'eye': {}}}
    vehicle = load(top, middle={'based_on': 'x500', **space})
    assert (
        vehicle['name'] == 'mine' and vehicle['simulation']['model'] == 'x500' and vehicle['limits'] == X500['limits']
    )
    assert vehicle['allowed_space'] == X500['allowed_space'] | {'max_height_m': 5}
    assert list(vehicle['cameras']) == ['eye'] and 'based_on' not in vehicle


def test_numbers_for_flying_are_filled_up_one_by_one(load):
    middle = {'based_on': 'x500', 'flight': {'tolerance_m': 0.2, 'hover_limit_s': 0}, 'shape': {'radius_m': 0.6}}
    vehicle = load({'based_on': 'middle', 'flight': {'slow_m_s': 0.2}, 'shape': {'feet_m': 0.3}}, middle=middle)
    assert vehicle['flight'] == X500['flight'] | {'tolerance_m': 0.2, 'hover_limit_s': 0, 'slow_m_s': 0.2}
    assert vehicle['shape'] == X500['shape'] | {'radius_m': 0.6, 'feet_m': 0.3}
    # Also in a file that stands on its own. The run record then has every number.
    assert load(copy(name='mine', flight=None))['flight'] == X500['flight']
    assert load(copy(name='mine', flight={'slow_m_s': 0.2}))['flight'] == X500['flight'] | {'slow_m_s': 0.2}


def test_vehicles_that_are_based_on_each_other_are_refused(load):
    with pytest.raises(scenario.ScenarioError, match=r'mine and other are based on each other'):
        load({'based_on': 'other'}, other={'based_on': 'mine'})
    with pytest.raises(scenario.ScenarioError, match=r'mine is based on itself'):
        load({'based_on': 'mine'})


def test_a_workspace_adds_vehicles_to_the_platforms(load, monkeypatch, tmp_path):
    vehicle = load({'based_on': 'x500', 'simulation': {'model': {'package': 'my_robots', 'name': 'hexa'}}})
    assert (vehicle['simulation']['model_package'], vehicle['simulation']['model']) == ('my_robots', 'hexa')
    assert scenario.load_vehicle('x500_down')['name'] == 'x500_down'
    with pytest.raises(scenario.ScenarioError, match=r"Unknown vehicle 'mina'.*did you mean mine.*x500_down"):
        scenario.load_vehicle('mina')
    monkeypatch.setenv('REFERENCE_SCENARIO_PATH', f'{ROOT}/scenarios:{tmp_path}/scenarios')
    assert scenario.load_vehicle('mine') == vehicle
    with pytest.raises(scenario.ScenarioError, match='Duplicate vehicle name'):
        load({'based_on': 'x500'}, name='x500_front')
    # The same file twice is no contradiction.
    (tmp_path / 'vehicles/x500_front.yaml').write_bytes((ROOT / 'vehicles/x500_front.yaml').read_bytes())
    assert scenario.load_vehicle('mine') == vehicle


def test_two_scenario_folders_may_share_their_vehicles(load, tmp_path, monkeypatch):
    vehicle = load({'based_on': 'x500'})
    (tmp_path / 'more').mkdir()
    monkeypatch.setenv('REFERENCE_SCENARIO_PATH', f'{tmp_path}/scenarios:{tmp_path}/more')
    assert scenario.load_vehicle('mine') == vehicle


def test_a_wrong_option_is_not_blamed_on_the_scenario(load):
    with pytest.raises(scenario.ScenarioError, match=r"^--vehicle: Unknown vehicle 'x50'"):
        scenario.load_scenario('x500', root=ROOT / 'scenarios', vehicle='x50')
    with pytest.raises(scenario.ScenarioError, match=r'^scenarios/x500\.yaml: '):
        scenario.load_scenario('x500', root=ROOT / 'scenarios', max_rtf=9)


def test_each_camera_has_names_of_its_own(load):
    cameras = {'camera': {}, 'down': {'depth': True}, 'camera_2': {}}
    sim_cameras = {'camera': 'a', 'down': {'image': 'b', 'depth': 'c'}, 'camera_2': 'd'}
    resolved = load({'based_on': 'x500', 'simulation': {'cameras': sim_cameras}, 'cameras': cameras})['cameras']
    assert resolved['camera']['image_topic'] == CAMERA_IMAGE_TOPIC
    assert resolved['camera']['expected_frame'] == OPTICAL_FRAME
    assert resolved['down'] == cameras['down'] | {
        'expected_frame': 'down_optical_frame',
        'image_topic': '/down/image_raw',
        'info_topic': '/down/camera_info',
        'depth_topic': '/down/depth/image_raw',
        'depth_info_topic': '/down/depth/camera_info',
    }
    names = [value for name, c in resolved.items() for key, value in c.items() if key not in cameras[name]]
    assert len(names) == len(set(names)) == 11


@pytest.mark.parametrize('name', SHIPPED)
def test_shipped_vehicles_fly_with_the_same_limits_and_with_any_scenario(name):
    vehicle = scenario.load_scenario('x500', vehicle=name)['vehicle']
    assert vehicle['name'] == name and vehicle['limits'] == X500['limits'] and vehicle['braking'] == X500['braking']


def test_the_defaults_of_the_programs_are_those_of_the_x500():
    """Both have defaults of their own for a start without a vehicle. Neither copy may change alone."""
    assert Numbers.of(flight_parameters(X500)) == Numbers()
    program = (ROOT / 'src/mission_executor/include/mission_executor/mission_executor.hpp').read_text()
    (silence,) = re.findall(r'"adapter_silence_s", ([\d.]+)', program)
    loader = (ROOT / 'src/mission_executor/src/mission_loader.cpp').read_text()
    assert float(re.search(r'kRelativeMargin = ([^;]+);', loader)[1]) == RELATIVE_MARGIN
    numbers = Numbers()
    assert mission_parameters(X500) == {
        'adapter_silence_s': float(silence),
        'takeoff_limits': [numbers.min_takeoff_height, numbers.min_height, numbers.max_height],
        'low_height': numbers.low_height,
        'low_speed': numbers.low_speed,
    }
    nodes = (ROOT / 'src/mission_executor/include/mission_executor/flight_node.hpp').read_text()
    assert f'height{{{numbers.low_height}}}, speed{{{numbers.low_speed}}};' in nodes


def received(vehicle):
    """What PX4 and each of our two programs get from a vehicle."""
    return {
        'PX4': {setting.name: setting.value for setting in px4_settings.px4_settings(vehicle)},
        'flight node': flight_parameters(vehicle),
        'mission program': mission_parameters(vehicle),
    }


# PX4 keeps to every limit, and the flight node refuses a goal above one of these.
FOR_BOTH = {'sideways_speed_m_s', 'climb_speed_m_s', 'descent_speed_m_s', 'turn_speed_deg_s'}
NUMBERS = [
    (block, name)
    for block in ('limits', 'braking', 'allowed_space', 'flight')
    for name, value in X500[block].items()
    if name != 'measured_with'  # only startup reads it, see the tests of the braking numbers
]


@pytest.mark.parametrize(('block', 'name'), NUMBERS)
def test_every_number_of_a_vehicle_arrives(block, name):
    changed = X500 | {block: X500[block] | {name: X500[block][name] * 1.5}}
    before, after = received(X500), received(changed)
    assert all(before[who].keys() == after[who].keys() for who in before)
    if name == 'adapter_silence_s':
        expected = {'mission program'}
    elif name in ('min_takeoff_height_m', 'min_height_m', 'max_height_m', 'low_height_m', 'low_speed_m_s'):
        expected = {'flight node', 'mission program'}
    elif block == 'limits':
        expected = {'PX4', 'flight node'} if name in FOR_BOTH else {'PX4'}
    else:
        expected = {'flight node'}
    assert {who for who in before if before[who] != after[who]} == expected


def test_every_number_of_the_flight_node_comes_from_the_vehicle():
    assert flight_parameters(X500).keys() == {field.name for field in fields(Numbers)}
    # Every entry of the file is in one of the two lists above, or serves startup itself.
    startup = {'schema', 'name', 'supervisor', 'position', 'simulation', 'cameras', 'shape'}
    assert X500.keys() == startup | {block for block, _ in NUMBERS}


def test_low_flight_settings_and_high_min_height_vehicle(load):
    assert X500['allowed_space']['min_height_m'] == 0.3
    assert X500['allowed_space']['low_height_m'] == 1.0
    assert X500['allowed_space']['low_sideways_m'] == 1.0
    assert X500['allowed_space']['low_speed_m_s'] == 0.5
    vehicle = load({'based_on': 'x500', 'allowed_space': {'min_height_m': 2.0}})
    scenario.validate_flight(vehicle, 'vehicle')
    params = flight_parameters(vehicle)
    assert (params['min_height'], params['low_height'], params['low_sideways']) == (2.0, 1.0, 1.0)
    below = load({'based_on': 'x500', 'allowed_space': {'low_height_m': 0.2, 'low_speed_m_s': 0.4}}, name='below')
    scenario.validate_flight(below, 'vehicle')
    assert flight_parameters(below)['low_height'] == 0.2
    assert flight_parameters(below)['low_speed'] == 0.4


def test_takeoff_uses_the_selected_vehicles_height_limits(load, tmp_path):
    load({'based_on': 'x500', 'allowed_space': {'min_height_m': 2.5}})
    (tmp_path / 'scenarios/x500.yaml').write_text((ROOT / 'scenarios/x500.yaml').read_text())
    with pytest.raises(scenario.ScenarioError, match=r'Takeoff height 2 m.*min_height_m is 2\.5 m'):
        scenario.load_scenario('x500', vehicle='mine', preflight=True)


def test_x500_vision_uses_sim_truth_and_airframe_4005(load):
    vehicle = scenario.load_vehicle('x500_vision')
    assert (
        vehicle['simulation']['model'],
        vehicle['simulation']['airframe'],
        vehicle['position'],
        vehicle['cameras'],
    ) == ('x500_vision', 4005, {'sources': ['sim_truth']}, {})
    down = scenario.load_vehicle('x500_vision_down')
    assert (down['simulation']['model'], down['simulation']['airframe'], down['position']) == (
        'x500_vision_down',
        4005,
        {'sources': ['sim_truth']},
    )
    assert down['cameras'].keys() == {'camera'}
    assert scenario.load_vehicle('x500')['position'] == {'sources': ['gps']}
    # A standalone vehicle file without position defaults to gps.
    assert load(copy(name='mine', position=None))['position'] == {'sources': ['gps']}


def test_a_number_that_only_one_side_knows_is_named():
    flight = X500['flight'] | {'new_s': 1.0}
    with pytest.raises(ValueError, match=r'^flight\.new_s: unknown$'):
        flight_parameters(X500 | {'flight': flight})
    with pytest.raises(ValueError, match=r'^flight\.slow_m_s: missing$'):
        flight_parameters(X500 | {'flight': {k: v for k, v in X500['flight'].items() if k != 'slow_m_s'}})


@pytest.mark.parametrize(
    ('flight', 'message'),
    [
        ({'tolerance_m': 1.2}, 'tolerance is 1.2: it must not be above max_tolerance, which is 1'),
        ({'hover_limit_s': 10}, 'hover_warning is 20: it must not be above hover_limit, which is 10'),
        ({'hover_limit_s': 0}, None),
    ],
)
def test_startup_asks_the_flight_node_whether_it_accepts_the_numbers(load, tmp_path, flight, message):
    vehicle = load({'based_on': 'x500', 'flight': flight})
    if message is None:
        scenario.validate_flight(vehicle, 'vehicle')
        return
    with pytest.raises(scenario.ScenarioError) as error:
        scenario.validate_flight(vehicle, 'vehicle')
    label = f'vehicle: {tmp_path}/vehicles/mine.yaml'
    assert str(error.value) == f'{label}: the flight node refuses it: {message}'


def test_a_mistake_in_the_chosen_vehicle_is_not_one_of_the_scenario(load, tmp_path):
    load({'based_on': 'x500', 'flight': {'tolerance_m': 1.2}})
    (tmp_path / 'scenarios/right.yaml').write_text((ROOT / 'scenarios/x500.yaml').read_text())
    with pytest.raises(scenario.ScenarioError) as error:
        scenario.load_scenario('right', vehicle='mine', preflight=True)
    assert str(error.value).startswith(f'--vehicle: {tmp_path}/vehicles/mine.yaml: the flight node refuses it: ')


def test_the_body_may_be_the_origin_of_the_model(load):
    assert load({'based_on': 'x500', 'shape': {'body_height_m': 0}})['shape']['body_height_m'] == 0
    with pytest.raises(scenario.ScenarioError, match=r'shape\.body_height_m must be a number of metres, 0 or more'):
        load({'based_on': 'x500', 'shape': {'body_height_m': -0.1}})


def test_the_shape_decides_where_the_drone_can_start(load):
    pad = {'name': 'pad', 'position_enu_m': [0, 0], 'height_m': 0.5, 'yaw_rad': 0, 'pad_size_m': 1.0}
    shape = load({'based_on': 'x500'})['shape']
    beside, on_top = ({'position_enu_m': [east, 0], 'height_m': up} for east, up in ((1.0, 0), (0.2, 0.5)))
    for place in (beside, on_top):
        scenario.check_takeoff(place, [pad], True, shape)
    with pytest.raises(scenario.ScenarioError, match='start inside pad'):
        scenario.check_takeoff(beside, [pad], True, shape | {'radius_m': 0.6})
    with pytest.raises(scenario.ScenarioError, match=r'0\.4 m or more inside its edge'):
        scenario.check_takeoff(on_top, [pad], True, shape | {'feet_m': 0.4})


def test_aruco_says_which_camera_it_needs(load, tmp_path):
    load({'based_on': 'x500_down', 'simulation': {'cameras': {'belly': 'camera'}}, 'cameras': {'belly': {}}})
    (tmp_path / 'scenarios/find.yaml').write_text(
        yaml.safe_dump(
            {
                'schema': 2,
                'name': 'find',
                'vehicle': 'mine',
                'world': 'marker',
                'mission': {'package': 'reference_missions', 'name': 'hover'},
                'perception': {'kind': 'aruco'},
            }
        )
    )
    with pytest.raises(scenario.ScenarioError, match=r'ArUco uses the camera called camera.* has belly'):
        scenario.load_scenario('find')


def test_based_on_inherits_the_camera_mount(load):
    mount = {'position_m': [0.25, 0, -0.14], 'rpy_deg': [0, 90, 0]}
    parent = {'based_on': 'x500_down', 'cameras': {'camera': {'mount': mount}}}
    assert load({'based_on': 'middle'}, middle=parent)['cameras']['camera']['mount'] == mount


@pytest.mark.parametrize(
    ('mount', 'message'),
    [
        (None, 'mount must be a mapping'),
        ({'rpy_deg': [0, 0, 0]}, 'mount.position_m: missing'),
        ({'position_m': [0, 0, 0]}, 'mount.rpy_deg: missing'),
        ({'angles': []}, 'mount.angles: unknown field'),
        ({'position_m': [True, 0, 0], 'rpy_deg': [0] * 3}, 'mount.position_m: must be'),
        ({'position_m': [0, 0], 'rpy_deg': [0] * 3}, 'mount.position_m: must be'),
        ({'position_m': [0] * 3, 'rpy_deg': [0, float('inf'), 0]}, 'mount.rpy_deg: must be'),
        ({'position_m': [0] * 3, 'rpy_deg': '0 90 0'}, 'mount.rpy_deg: must be'),
    ],
)
def test_wrong_camera_mount_names_the_field(load, mount, message):
    with pytest.raises(scenario.ScenarioError) as error:
        load({'based_on': 'x500_down', 'cameras': {'camera': {'mount': mount}}})
    assert f'vehicles/mine.yaml: cameras.camera.{message}' in str(error.value)


@pytest.mark.parametrize(
    ('fields', 'match'),
    [
        ({'schema': 1, 'based_on': 'x500', 'position': {'sources': ['gps']}}, 'cannot mix schema 1 and schema 2'),
        ({'schema': 1, 'based_on': 'x500', 'simulation': {'model': 'x500'}}, 'cannot mix schema 1 and schema 2'),
        (
            {'schema': 1, 'based_on': 'x500', 'cameras': {'camera': {'image_sensor': 'c', 'depth': True}}},
            'cannot mix schema 1 and schema 2',
        ),
        ({'schema': 2, 'based_on': 'x500', 'localization': 'gps'}, 'cannot mix schema 1 and schema 2'),
        ({'schema': 2, 'based_on': 'x500', 'model': 'x500'}, 'cannot mix schema 1 and schema 2'),
        ({'schema': 2, 'based_on': 'x500', 'airframe': 4001}, 'cannot mix schema 1 and schema 2'),
        (
            {'schema': 2, 'based_on': 'x500', 'cameras': {'camera': {'image_sensor': 'c'}}},
            'cannot mix schema 1 and schema 2',
        ),
        (
            {'schema': 2, 'based_on': 'x500', 'cameras': {'camera': {'depth_sensor': 'd'}}},
            'cannot mix schema 1 and schema 2',
        ),
    ],
)
def test_mixing_old_and_new_vehicle_fields_is_refused(load, fields, match):
    with pytest.raises(scenario.ScenarioError, match=match):
        load(fields)


def test_real_drone_vehicle_may_omit_simulation_and_simulation_refuses_it(load, tmp_path):
    mount = {'position_m': [0.0, 0.0, -0.05], 'rpy_deg': [0, 90, 0]}
    standalone = copy(simulation=None, cameras={'camera': {'mount': mount, 'depth': True}})
    with pytest.raises(scenario.ScenarioError, match='simulation: missing'):
        load(standalone, simulated=True)
    real = load(standalone, simulated=False)
    assert 'simulation' not in real
    assert real['cameras']['camera']['depth_topic'] == '/camera/depth/image_raw'
    # Explicit simulation: null clears inherited simulation on a real drone based on a simulated vehicle.
    cleared = load(
        'schema: 2\nname: mine\nbased_on: x500_down\nsimulation: null\ncameras:\n  down:\n    mount:\n      position_m: [0, 0, -0.05]\n      rpy_deg: [0, 90, 0]\n',
        simulated=False,
    )
    assert cleared['simulation'] is None and 'down' in cleared['cameras']
    with pytest.raises(scenario.ScenarioError, match='simulation: missing'):
        scenario.load_vehicle('mine', simulated=True)
    # drone/my_drone.yaml loads cleanly in both simulation and drone mode.
    (tmp_path / 'vehicles/my_drone.yaml').write_bytes((ROOT / 'drone/my_drone.yaml').read_bytes())
    assert scenario.load_vehicle('my_drone', simulated=True)['simulation']['model'] == 'x500_mono_cam_down'
    assert scenario.load_vehicle('my_drone', simulated=False)['cameras']['camera']['mount']['rpy_deg'] == [0, 90, 0]


def test_translation_trap_old_child_inherits_sim_truth_without_defaulting_to_gps(load, capsys):
    parent = {
        'schema': 2,
        'based_on': 'x500',
        'position': {'sources': ['sim_truth']},
        'simulation': {'model': 'x500_vision', 'airframe': 4005},
    }
    child = {
        'schema': 1,
        'based_on': 'parent',
        'model': 'x500_vision_down',
        'cameras': {'camera': {'image_sensor': 'camera'}},
    }
    vehicle = load(child, parent=parent)
    assert vehicle['position'] == {'sources': ['sim_truth']}
    assert 'localization' not in vehicle
    assert 'schema 1' in capsys.readouterr().err


def test_translation_trap_old_vehicle_based_on_new_merges_simulation(load, capsys):
    mount = {'position_m': [0.25, 0, -0.14], 'rpy_deg': [0, 90, 0]}
    parent = {
        'schema': 2,
        'based_on': 'x500',
        'simulation': {
            'model': {'package': 'pad_sim', 'name': 'x500_survey'},
            'airframe': 4002,
            'cameras': {'front': 'camera', 'camera': 'down'},
        },
        'cameras': {'front': {}, 'camera': {'mount': mount}},
    }
    child = {'schema': 1, 'based_on': 'parent', 'model': {'package': 'pad_sim', 'name': 'x500_survey_fisheye'}}
    vehicle = load(child, parent=parent)
    assert vehicle['simulation'] == {
        'model': 'x500_survey_fisheye',
        'model_package': 'pad_sim',
        'airframe': 4002,
        'cameras': {'front': {'image': 'camera'}, 'camera': {'image': 'down'}},
    }
    assert vehicle['cameras']['camera']['mount'] == mount
    assert set(vehicle['cameras']) == {'front', 'camera'}
    assert 'schema 1' in capsys.readouterr().err


def test_translation_trap_new_vehicle_based_on_old_merges_simulation(load, capsys):
    mount = {'position_m': [0.0, 0.0, -0.05], 'rpy_deg': [0, 90, 0]}
    parent = {
        'schema': 1,
        'based_on': 'x500',
        'model': 'x500_vision_down',
        'airframe': 4005,
        'localization': 'vision',
        'cameras': {'camera': {'image_sensor': 'camera'}},
    }
    child = {
        'schema': 2,
        'based_on': 'parent',
        'simulation': {'model': 'custom_down'},
        'cameras': {'camera': {'mount': mount}},
    }
    vehicle = load(child, parent=parent)
    assert vehicle['position'] == {'sources': ['sim_truth']}
    assert vehicle['simulation'] == {
        'model': 'custom_down',
        'model_package': None,
        'airframe': 4005,
        'cameras': {'camera': {'image': 'camera'}},
    }
    assert vehicle['cameras']['camera']['mount'] == mount
    assert 'schema 1' in capsys.readouterr().err


def test_translation_trap_old_cameras_empty_clears_simulation_cameras(load, capsys):
    parent = {
        'schema': 2,
        'based_on': 'x500',
        'simulation': {'model': 'x500_mono_cam_down', 'cameras': {'camera': 'camera'}},
        'cameras': {'camera': {}},
    }
    child = {'schema': 1, 'based_on': 'parent', 'model': 'x500', 'cameras': {}}
    vehicle = load(child, parent=parent)
    assert vehicle['cameras'] == {}
    assert vehicle['simulation']['cameras'] == {}
    assert vehicle['simulation']['model'] == 'x500'
    assert 'schema 1' in capsys.readouterr().err


@pytest.mark.parametrize(
    ('legacy_name', 'current_root', 'current_name'),
    [
        ('x500_survey', ROOT / 'example_workspace/scenarios', 'x500_survey'),
        ('x500_survey_fisheye', ROOT / 'example_workspace/scenarios', 'x500_survey_fisheye'),
        ('x500_vision_old', ROOT / 'scenarios', 'x500_vision'),
        ('x500_depth_old', ROOT / 'scenarios', 'x500_depth'),
    ],
)
def test_v021_vehicle_fixtures_match_schema_2_equivalents(monkeypatch, capsys, legacy_name, current_root, current_name):
    monkeypatch.setenv('REFERENCE_SCENARIO_PATH', str(ROOT / 'tests/platform/fixtures/v021/scenarios'))
    old = scenario.load_vehicle(legacy_name)
    warnings = [line for line in capsys.readouterr().err.splitlines() if 'WARNING:' in line]
    assert warnings and all('schema 1' in line and 'schema: 2' in line for line in warnings)
    monkeypatch.setenv('REFERENCE_SCENARIO_PATH', str(current_root))
    new = scenario.load_vehicle(current_name)
    assert capsys.readouterr().err == ''
    assert (old | {'name': current_name}) == new
