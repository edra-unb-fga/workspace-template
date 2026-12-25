"""Named template reference-scenario contracts."""

import importlib.util
import json
from pathlib import Path
from unittest.mock import Mock

import pytest
from rclpy.parameter import Parameter

import edra_pytest
import yamlio
from launch import LaunchContext

ROOT = edra_pytest.repo_root()
spec = importlib.util.spec_from_file_location('scenario', ROOT / 'tools/scenario.py')
scenario = importlib.util.module_from_spec(spec)
spec.loader.exec_module(scenario)


def _variant(tmp_path, base='x500_down', **fields):
    import yaml

    path = ROOT / 'scenarios' / f'{base}.yaml'
    data = yamlio.load_unique(path.read_text()) | fields
    (tmp_path / path.name).write_text(yaml.safe_dump(data))
    return scenario.load_scenario(base, root=tmp_path)


@pytest.mark.parametrize('name', ['x500', 'x500_front', 'x500_down', 'x500_depth'])
def test_stock_scenarios(name):
    data = scenario.load_scenario(name)
    assert data['schema'] == 2
    assert data['vehicle']['name'] == name


@pytest.mark.parametrize(
    'name,expected_tree',
    [
        ('mission_route', 'Route'),
        ('mission_hover', 'Hover'),
        ('mission_multi_flight', 'MultiFlight'),
    ],
)
def test_named_mission_scenarios(name, expected_tree):
    data = scenario.load_scenario(name)
    assert data['schema'] == 2
    assert data['mission']['tree'] == expected_tree
    assert scenario.load_scenario('x500_down', mission='route')['mission']['tree'] == 'Route'


def test_benchmark_scenario_world_and_hover():
    bench = scenario.load_scenario('benchmark')
    assert bench['world'] == 'benchmark_yard'
    assert bench['mission']['parameters']['hold_s'] == 200.0


def test_downstream_mission_needs_only_its_own_package():
    data = scenario.load_scenario('downstream_example')
    assert data['mission']['tree'] == 'ExampleInspection'
    assert data['mission']['packages'] == []


@pytest.mark.parametrize('name', sorted(path.stem for path in (ROOT / 'scenarios').glob('*.yaml')))
def test_shipped_mission_can_fly(name):
    scenario.validate_mission(scenario.load_scenario(name)['mission'])


MISSION_NUMBERS = {'target_map': {'targets': {'default': {'sideways_m': 0.3, 'watch_s': 8.0}}}}


def test_the_run_record_has_every_number_of_the_target_map_if_the_scenario_asks_for_one():
    given = scenario.load_scenario('target_map')['target_map']
    assert given['targets']['default']['watch_s'] == 5.0 and given['position_errors']['jump_m'] == 0.5
    assert 'target_map' not in scenario.load_scenario('x500_down')


def test_the_target_map_numbers_of_scenario_and_mission_file_are_merged_and_looser_ones_named(capsys):
    data = {'target_map': {'targets': {'default': {'watch_s': 9.0}}}}
    scenario.resolve_target_map(data, MISSION_NUMBERS, 'own/config/m.yaml')
    full = data['target_map']['targets']['default']
    assert (full['sideways_m'], full['watch_s']) == (0.3, 9.0)  # the scenario wins
    assert 'sideways_m is 0.3, looser than the default 0.15' in capsys.readouterr().err


def test_target_map_numbers_of_a_mission_without_a_map_are_named(capsys):
    data = {}
    scenario.resolve_target_map(data, MISSION_NUMBERS, 'own/config/m.yaml')
    assert data == {} and 'own/config/m.yaml' in capsys.readouterr().err


@pytest.mark.parametrize(
    'data, definition', [({'target_map': {'target': {}}}, {}), ({}, {'target_map': {'target': {}}})]
)
def test_a_misspelled_target_map_block_stops_the_scenario(data, definition):
    with pytest.raises(scenario.ScenarioError, match='did you mean targets'):
        scenario.resolve_target_map(data, definition, 'own/config/m.yaml')


def test_mission_switch_replaces_scenario_mission_parameters():
    switched = scenario.load_scenario('x500_down', mission='hover')
    assert switched['mission']['tree'] == 'Hover'
    assert 'waypoint_enu_m' not in switched['mission']['parameters']
    assert switched['mission']['parameters']['takeoff_m'] == 2.0
    assert switched['mission']['parameters']['hold_s'] == 8.0

    bench_switched = scenario.load_scenario('benchmark', mission='waypoint')
    assert bench_switched['mission']['tree'] == 'Waypoint'
    assert bench_switched['mission']['parameters']['hold_s'] == 2.0
    assert bench_switched['mission']['parameters']['mission_timeout_s'] == 300.0


def test_downstream_example_forwards_custom_inspection_label_to_executor():
    launch_spec = importlib.util.spec_from_file_location(
        'demo_launch', ROOT / 'src/reference_missions/launch/demo.launch.py'
    )
    demo_launch = importlib.util.module_from_spec(launch_spec)
    launch_spec.loader.exec_module(demo_launch)

    down = scenario.load_scenario('downstream_example')
    assert down['mission']['parameters']['inspection_label'] == 'downstream-scenario'
    exec_params = demo_launch._executor_parameters(down['mission'])
    assert exec_params['mission_string_keys'] == ['inspection_label']
    assert exec_params['mission_string_values'] == ['downstream-scenario']
    assert 'mission_bool_keys' not in exec_params
    assert 'x' not in exec_params['mission_double_keys']

    waypoint = scenario.load_scenario('x500_down')
    wp_params = demo_launch._executor_parameters(waypoint['mission'])
    assert {'x', 'y', 'z', 'takeoff_m', 'hold_s'}.issubset(wp_params['mission_double_keys'])
    assert 'route_x' not in wp_params['mission_double_keys']
    params_path = Path(demo_launch._write_executor_params_file(wp_params))
    try:
        rendered = params_path.read_text()
        assert '- "y"' in rendered
    finally:
        params_path.unlink(missing_ok=True)


@pytest.mark.parametrize('override,expected', [(None, True), ('false', False)])
def test_application_launch_propagates_clock_without_gazebo(monkeypatch, override, expected):
    launch_spec = importlib.util.spec_from_file_location(
        'demo_launch', ROOT / 'src/reference_missions/launch/demo.launch.py'
    )
    app = importlib.util.module_from_spec(launch_spec)
    launch_spec.loader.exec_module(app)
    data = scenario.load_scenario('aruco_inspection')
    data['vehicle']['cameras']['camera']['extrinsics'] = {'translation': [0.0, 0.0, -0.1]}
    scenario_file = Mock()
    scenario_file.read_text.return_value = json.dumps(data)
    monkeypatch.setattr(app, 'Path', lambda _: scenario_file)
    params = {}
    real_node = app.Node

    def record_node(**kwargs):
        (value,) = kwargs['parameters']
        if isinstance(value, str):
            path = Path(value)
            value = yamlio.load_unique(path.read_text())['/**']['ros__parameters']
            path.unlink()
        params[kwargs['executable']] = value['use_sim_time']
        return real_node(**kwargs)

    monkeypatch.setattr(app, 'Node', record_node)
    monkeypatch.setattr(app, 'get_ros_node', Mock())
    context = LaunchContext()
    if override is not None:
        context.launch_configurations['use_sim_time'] = override
    for action in app.generate_launch_description().entities:
        action.execute(context)
    assert params == dict.fromkeys(['flight_node', 'mission_runner', 'camera_frames', 'aruco_node'], expected)


@pytest.mark.parametrize('main', ['camera', 'belly'])
def test_every_camera_gets_its_position_and_perception_the_main_one(monkeypatch, main):
    launch_spec = importlib.util.spec_from_file_location(
        'demo_launch', ROOT / 'src/reference_missions/launch/demo.launch.py'
    )
    app = importlib.util.module_from_spec(launch_spec)
    launch_spec.loader.exec_module(app)
    data = scenario.load_scenario('aruco_inspection')
    data['vehicle']['cameras'] = {
        name: {'expected_frame': f'{name}_optical_frame', 'extrinsics': {'translation': [x, 0.0, 0.0]}}
        for name, x in (('a_first', 0.1), (main, 0.2))
    }
    monkeypatch.setattr(app, 'Path', lambda _: Mock(**{'read_text.return_value': json.dumps(data)}))
    monkeypatch.setattr(app, '_write_executor_params_file', lambda _: '/nowhere')
    monkeypatch.setattr(app, 'Node', Mock(wraps=app.Node))
    monkeypatch.setattr(app, 'get_ros_node', Mock())
    context = LaunchContext()
    for action in app.generate_launch_description().entities:
        action.execute(context)
    calls = [call.kwargs for call in app.Node.call_args_list]
    frames = {
        call['name']: (call['parameters'][0]['optical_frame'], call['parameters'][0]['translation'])
        for call in calls
        if call['executable'] == 'camera_frames'
    }
    assert frames == {
        'a_first_frames': ('a_first_optical_frame', [0.1, 0.0, 0.0]),
        f'{main}_frames': (f'{main}_optical_frame', [0.2, 0.0, 0.0]),
    }
    (perception,) = [call['parameters'][0] for call in calls if call['executable'] == 'aruco_node']
    # Perception listens to the topics of `camera`. Without one it must not get the frame of another camera.
    assert perception.get('optical_frame') == ('camera_optical_frame' if main == 'camera' else None)


class FakeNodes:
    """Stands in for AsyncParameterClient. A node that is None never answers."""

    def __init__(self, **has):
        self.has, self.asked = has, 0

    def __call__(self, _, name):
        def get_parameters(names, callback):
            self.asked += 1
            if self.has[name] is not None:
                values = [Parameter(key, value=value).get_parameter_value() for key, value in self.has[name].items()]
                callback(Mock(**{'result.return_value.values': values if self.has[name].keys() == set(names) else []}))

        return Mock(get_parameters=get_parameters)


@pytest.fixture
def read_back(monkeypatch):
    launch_spec = importlib.util.spec_from_file_location(
        'demo_launch', ROOT / 'src/reference_missions/launch/demo.launch.py'
    )
    app = importlib.util.module_from_spec(launch_spec)
    launch_spec.loader.exec_module(app)

    def start(nodes, phase=None):
        monkeypatch.setattr(app, 'get_ros_node', Mock())
        monkeypatch.setattr(app, 'AsyncParameterClient', nodes)
        monkeypatch.setattr(app.time, 'monotonic', lambda: start.now)
        given = {'flight_node': {'max_radius': 50.0, 'supervisor': 'nobody'}, 'program': {'silence_s': 3.0}}
        return app._ReadBack(None, Mock(state=phase and Mock(phase=phase)), 'mine', given)

    start.now, start.app = 0.0, app
    return start


def test_startup_shows_the_numbers_that_the_programs_have(read_back):
    nodes = FakeNodes(flight_node={'max_radius': 50.0, 'supervisor': 'nobody'}, program=None)
    check = read_back(nodes)
    context = Mock(is_shutdown=False)
    assert len(check.ask(context)) == 1  # it comes back later
    nodes.has['program'] = {'silence_s': 3.0}  # an answer got lost, so it is asked again
    assert not check.ask(context)
    assert nodes.asked == 3
    assert [call.args[0] for call in check.log.info.call_args_list] == [
        'flight_node runs with: max_radius 50, supervisor nobody',
        'program runs with: silence_s 3',
        'all 3 numbers of the vehicle mine have arrived',
    ]


@pytest.mark.parametrize(
    ('has', 'message'),
    [
        (
            {'max_radius': 5.0, 'supervisor': 'nobody'},
            r'the vehicle mine has arrived: flight_node has max_radius 5\.0, ',
        ),
        ({'supervisor': 'nobody'}, r'flight_node has max_radius None, not 50\.0'),
    ],
)
def test_startup_ends_when_a_number_did_not_arrive(read_back, has, message):
    check = read_back(FakeNodes(flight_node=has, program={'silence_s': 3.0}))
    with pytest.raises(RuntimeError, match=message):
        check.ask(Mock(is_shutdown=False))


def test_a_wrong_number_does_not_end_the_launch_in_flight(read_back):
    wrong = FakeNodes(flight_node={'max_radius': 5.0, 'supervisor': 'nobody'}, program={'silence_s': 3.0})
    check = read_back(wrong, read_back.app.VehicleState.PHASE_MOVING)
    assert len(check.ask(Mock(is_shutdown=False))) == 1
    check.ending.state.phase = read_back.app.VehicleState.PHASE_IDLE
    with pytest.raises(RuntimeError, match='flight_node has max_radius'):
        check.ask(Mock(is_shutdown=False))


def test_startup_does_not_wait_for_ever_for_the_numbers(read_back):
    silent = FakeNodes(flight_node=None, program={'silence_s': 3.0})
    on_ground, in_flight = read_back(silent), read_back(silent, read_back.app.VehicleState.PHASE_MOVING)
    read_back.now = 61.0
    with pytest.raises(RuntimeError, match='flight_node did not say which numbers it has'):
        on_ground.ask(Mock(is_shutdown=False))
    assert in_flight.ask(Mock(is_shutdown=False))
    assert on_ground.ask(Mock(is_shutdown=True)) == []


@pytest.mark.parametrize(
    'name,vehicle,expected_target,expected_distractor_count',
    [
        ('aruco_inspection', 'x500_down', 7, 1),
        ('aruco_front_inspection', 'x500_front', 7, 1),
        ('aruco_poses', 'x500_down', 7, 1),
    ],
)
def test_aruco_scenarios_resolve_360p_ground_truth_and_markers(
    name, vehicle, expected_target, expected_distractor_count
):
    data = scenario.load_scenario(name, camera_resolution='360p')
    assert data['schema'] == 2
    assert data['vehicle']['name'] == vehicle
    assert data['world'] == 'marker'
    assert list(data['vehicle']['cameras']) == ['camera'] and 'depth_topic' not in data['vehicle']['cameras']['camera']
    assert data['graphics']['camera_resolution'] == '360p'
    assert data['evaluation']['ground_truth'] is True
    assert data['perception']['kind'] == 'aruco'
    assert data['perception']['target_id'] == expected_target
    assert data['marker']['id'] == expected_target
    assert len(data['distractors']) == expected_distractor_count


def test_aruco_absent_scenario_and_distractor_collision_rejection(tmp_path):
    data = scenario.load_scenario('aruco_absent', camera_resolution='360p')
    assert data['schema'] == 2
    assert data['vehicle']['name'] == 'x500_down'
    assert data['world'] == 'default'
    assert data['world_package'] is None
    assert data['evaluation'] == {'ground_truth': True, 'expect_target': False, 'targets': []}
    assert data['perception']['kind'] == 'aruco'
    assert data['perception']['target_id'] == 7
    assert data['perception']['dictionary'] == 'DICT_4X4_50'
    assert len(data['distractors']) == 1
    assert data['distractors'][0]['id'] == 8
    assert data['distractors'][0]['dictionary'] == 'DICT_4X4_50'

    # Distractor colliding with perception (dictionary, target_id) must be rejected.
    with pytest.raises(ValueError, match='perception target identity'):
        _variant(
            tmp_path,
            base='aruco_absent',
            distractors=[
                {'id': 7, 'dictionary': 'DICT_4X4_50', 'size_m': 0.5, 'offset_enu_m': [0.0, 0.0, 0.001], 'yaw_rad': 0.0}
            ],
        )
