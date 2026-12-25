"""Vehicle files: what the platform accepts, and what it tells the author of a wrong one."""

import math
import sys

import pytest
import yaml

import edra_pytest
import px4_settings
import scenario
import yamlio

ROOT = edra_pytest.repo_root()
sys.path.insert(0, str(ROOT / 'src/camera_tools'))
from camera_tools.topics import CAMERA_IMAGE_TOPIC, OPTICAL_FRAME  # noqa: E402

SHIPPED = sorted(path.stem for path in (ROOT / 'vehicles').glob('*.yaml'))
X500 = yamlio.load_unique((ROOT / 'vehicles/x500.yaml').read_text())
MEASURED = {'divisor_m_s2': 4.0, 'lead_s': 0.5, 'measured_with': X500['braking']['measured_with']}


@pytest.fixture
def load(tmp_path, monkeypatch):
    """Load `mine` from a workspace of its own. A field that is None is left out of the file."""
    (tmp_path / 'scenarios').mkdir()
    (tmp_path / 'vehicles').mkdir()
    monkeypatch.setenv('REFERENCE_SCENARIO_PATH', str(tmp_path / 'scenarios'))

    def run(fields, name='mine', **others):
        for file, content in {name: fields, **others}.items():
            text = content
            if isinstance(content, dict):
                complete = {'schema': 1, 'name': file} | content
                text = yaml.safe_dump({k: v for k, v in complete.items() if v is not None})
            (tmp_path / f'vehicles/{file}.yaml').write_text(text)
        return scenario.load_vehicle(name)

    return run


def copy(**changes):
    """A full copy of x500.yaml with changes, as somebody makes who does not use based_on."""
    limits = X500['limits'] | changes.pop('limits', {})
    return {k: v for k, v in X500.items() if k != 'name'} | {'limits': limits} | changes


# docs/vehicles.md shows these to the reader.
MISTAKES = [
    ({'based_on': 'x5000'}, "based_on: Unknown vehicle 'x5000' (did you mean x500?)"),
    ({'based_on': 'x500', 'name': 'other'}, 'schema must be 1 and name must be mine'),
    ({'based_on': 'x500', 'schema': True}, 'schema must be 1 and name must be mine'),
    ({'based_on': 'x500', 'camera': {}}, 'camera: unknown field (did you mean cameras?)'),
    (copy(airframe=None), 'airframe: missing'),
    ({'based_on': 'x500', 'airframe': 'x500'}, "airframe: must be the number of one of PX4's airframes, such as 4001"),
    ({'based_on': 'x500', 'limits': {'tilt': 30}}, 'limits.tilt: unknown field'),
    ({'based_on': 'x500', 'limits': {'tilt_deg': '30°'}}, "limits.tilt_deg must be a number above 0, not '30°'"),
    (
        {'based_on': 'x500', 'limits': {'sideways_speed_m_s': 8}},
        'braking: no numbers that were measured with this sideways_speed_m_s. Measure where the drone stops',
    ),
    ({'based_on': 'x500', 'allowed_space': {'min_height_m': 30}}, 'allowed_space.max_height_m: must be above'),
    ({'based_on': 'x500', 'supervisor': 'radio'}, 'supervisor: radio cannot take over yet. Only nobody is supported'),
    ({'based_on': 'x500', 'cameras': {'Front': {'image_sensor': 'c'}}}, 'cameras.Front: a camera name has small'),
    ({'based_on': 'x500', 'cameras': {'front': {'sensor': 'c'}}}, 'cameras.front.sensor: unknown field'),
    ({'based_on': 'x500', 'cameras': {'front': {}}}, 'cameras.front.image_sensor: must be the name of a sensor'),
    ({'based_on': 'x500', 'model': 'my drone'}, 'model must be an identifier'),
    ({'based_on': 'x500', 'model': {'package': 'p'}}, 'model'),
    ('schema: 1\nname: [', 'cannot read'),
    ('- a list', ''),
]


@pytest.mark.parametrize(('fields', 'message'), MISTAKES)
def test_a_wrong_vehicle_file_is_refused_in_one_line(load, tmp_path, fields, message):
    with pytest.raises(scenario.ScenarioError) as error:
        load(fields)
    assert str(error.value).startswith(f'{tmp_path}/vehicles/mine.yaml: ') and '\n' not in str(error.value)
    assert message in str(error.value)


@pytest.mark.parametrize('field', [field for field in scenario.VEHICLE_FIELDS if field != 'based_on'])
def test_a_vehicle_on_its_own_has_to_say_everything(load, field):
    fields = copy() | {'name': 'mine'}
    assert load(dict(fields))['name'] == 'mine'
    with pytest.raises(scenario.ScenarioError, match=rf'{field}(: missing| must be)'):
        load(fields | {field: None})


@pytest.mark.parametrize('field', scenario.VEHICLE_FIELDS[2:])
@pytest.mark.parametrize('value', [None, 5, -1, 'text', [], ['a'], {'a': 1}, True])
def test_no_value_crashes_the_reader(load, field, value):
    text = yaml.safe_dump({'schema': 1, 'name': 'mine', 'based_on': 'x500'} | {field: value})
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
    top = {'based_on': 'middle', 'cameras': {'eye': {'image_sensor': 'c'}}}
    vehicle = load(top, middle={'based_on': 'x500', **space})
    assert vehicle['name'] == 'mine' and vehicle['model'] == 'x500' and vehicle['limits'] == X500['limits']
    assert vehicle['allowed_space'] == X500['allowed_space'] | {'max_height_m': 5}
    assert list(vehicle['cameras']) == ['eye'] and 'based_on' not in vehicle


def test_vehicles_that_are_based_on_each_other_are_refused(load):
    with pytest.raises(scenario.ScenarioError, match=r'mine and other are based on each other'):
        load({'based_on': 'other'}, other={'based_on': 'mine'})
    with pytest.raises(scenario.ScenarioError, match=r'mine is based on itself'):
        load({'based_on': 'mine'})


def test_a_workspace_adds_vehicles_to_the_platforms(load, monkeypatch, tmp_path):
    vehicle = load({'based_on': 'x500', 'model': {'package': 'my_robots', 'name': 'hexa'}})
    assert (vehicle['model_package'], vehicle['model']) == ('my_robots', 'hexa')
    assert scenario.load_vehicle('x500_down')['name'] == 'x500_down'
    with pytest.raises(scenario.ScenarioError, match=r"Unknown vehicle 'mina'.*did you mean mine.*x500_down"):
        scenario.load_vehicle('mina')
    monkeypatch.setenv('REFERENCE_SCENARIO_PATH', f'{ROOT}/scenarios:{tmp_path}/scenarios')
    assert scenario.load_vehicle('mine') == vehicle
    with pytest.raises(scenario.ScenarioError, match='Duplicate vehicle name'):
        load({'based_on': 'x500'}, name='x500_front')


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
    cameras = {
        'camera': {'image_sensor': 'a'},
        'down': {'image_sensor': 'b', 'depth_sensor': 'c'},
        'camera_2': {'image_sensor': 'd'},
    }
    resolved = load({'based_on': 'x500', 'cameras': cameras})['cameras']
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


def test_the_x500_file_agrees_with_the_numbers_of_the_flight_core():
    """The flight core does not read the file yet. Until it does, neither copy may change alone."""
    from px4_flight_adapter.flight_types import Numbers

    numbers, limits, space = Numbers(), X500['limits'], X500['allowed_space']
    assert numbers.max_horizontal_speed == limits['sideways_speed_m_s']
    assert numbers.max_climb_speed == limits['climb_speed_m_s']
    assert numbers.max_descent_speed == limits['descent_speed_m_s']
    assert numbers.max_yaw_rate == pytest.approx(math.radians(limits['turn_speed_deg_s']))
    assert (numbers.max_radius, numbers.min_height, numbers.max_height) == tuple(space.values())
    assert numbers.brake_divisor == X500['braking']['divisor_m_s2']
    assert numbers.brake_lead == X500['braking']['lead_s']


def test_aruco_says_which_camera_it_needs(load, tmp_path):
    load({'based_on': 'x500_down', 'cameras': {'belly': {'image_sensor': 'camera'}}})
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
