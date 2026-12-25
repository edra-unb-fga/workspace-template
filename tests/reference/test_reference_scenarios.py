"""Named template reference-scenario contracts."""

import importlib.util
import json
from pathlib import Path
from unittest.mock import Mock

import pytest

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


def test_benchmark_scenario_world_and_timeout_contract():
    bench = scenario.load_scenario('benchmark')
    assert bench['world'] == 'benchmark_yard'
    assert bench['mission']['parameters']['timeout_s'] == 500.0
    with pytest.warns(UserWarning, match='max_rtf'):
        scenario.load_scenario('benchmark', max_rtf=0.25)


def test_downstream_mission_needs_only_its_own_package():
    data = scenario.load_scenario('downstream_example')
    assert data['mission']['tree'] == 'ExampleInspection'
    assert data['mission']['packages'] == []


@pytest.mark.parametrize('name', sorted(path.stem for path in (ROOT / 'scenarios').glob('*.yaml')))
def test_shipped_mission_can_fly(name):
    scenario.validate_mission(scenario.load_scenario(name)['mission'])


def test_mission_switch_replaces_scenario_mission_parameters():
    switched = scenario.load_scenario('x500_down', mission='hover')
    assert switched['mission']['tree'] == 'Hover'
    assert 'waypoint_enu_m' not in switched['mission']['parameters']
    assert switched['mission']['parameters']['takeoff_m'] == 2.0
    assert switched['mission']['parameters']['hold_s'] == 8.0

    bench_switched = scenario.load_scenario('benchmark', mission='waypoint')
    assert bench_switched['mission']['tree'] == 'Waypoint'
    assert bench_switched['mission']['parameters']['hold_s'] == 2.0
    assert bench_switched['mission']['parameters']['timeout_s'] == 90.0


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
    assert {'x', 'y', 'z', 'takeoff_m', 'tolerance_m', 'hold_s', 'timeout_s'}.issubset(wp_params['mission_double_keys'])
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
    context = LaunchContext()
    if override is not None:
        context.launch_configurations['use_sim_time'] = override
    for action in app.generate_launch_description().entities:
        action.execute(context)
    assert params == dict.fromkeys(['flight_adapter', 'mission_runner', 'camera_frames', 'aruco_node'], expected)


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
