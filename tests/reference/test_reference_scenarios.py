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
    assert data['schema'] == 3
    assert data['vehicle']['name'] == name


@pytest.mark.parametrize(
    'name,expected_tree',
    [
        ('mission_route', 'Route'),
        ('mission_hover', 'Hover'),
        ('first_hover', 'FirstHover'),
        ('mission_multi_flight', 'MultiFlight'),
    ],
)
def test_named_mission_scenarios(name, expected_tree):
    data = scenario.load_scenario(name)
    assert data['schema'] == 3
    assert data['mission']['tree'] == expected_tree
    assert scenario.load_scenario('x500_down', mission='route')['mission']['tree'] == 'Route'


def test_downstream_mission_needs_only_its_own_package():
    data = scenario.load_scenario('downstream_example')
    assert data['mission']['tree'] == 'ExampleInspection'
    assert data['mission']['packages'] == []


@pytest.mark.parametrize('name', sorted(path.stem for path in (ROOT / 'scenarios').glob('*.yaml')))
def test_shipped_mission_can_fly(name):
    data = scenario.load_scenario(name)
    scenario.validate_mission(data['mission'], data['vehicle'])


MISSION_NUMBERS = {'target_map': {'targets': {'default': {'sideways_m': 0.3, 'watch_s': 8.0}}}}


def test_the_run_record_has_every_number_of_the_target_map_if_the_scenario_asks_for_one():
    given = scenario.load_scenario('target_map')['target_map']
    assert given['targets']['default']['watch_s'] == 5.0 and given['position_errors']['jump_m'] == 0.5
    assert 'target_map' not in scenario.load_scenario('x500_down')


def test_the_target_map_numbers_of_scenario_and_mission_file_are_merged_and_looser_ones_named(capsys):
    data = {'target_map': {'detections': '/perception/aruco/optical', 'targets': {'default': {'watch_s': 9.0}}}}
    scenario.resolve_target_map(data, MISSION_NUMBERS, 'own/config/m.yaml')
    full = data['target_map']['targets']['default']
    assert (full['sideways_m'], full['watch_s']) == (0.3, 9.0)  # the scenario wins
    assert 'sideways_m is 0.3, looser than the default 0.15' in capsys.readouterr().err


def test_target_map_numbers_of_a_mission_without_a_map_are_named(capsys):
    data = {}
    scenario.resolve_target_map(data, MISSION_NUMBERS, 'own/config/m.yaml')
    assert data == {} and 'own/config/m.yaml' in capsys.readouterr().err


@pytest.mark.parametrize(
    'data, definition',
    [
        ({'target_map': {'detections': '/perception/aruco/optical', 'target': {}}}, {}),
        ({}, {'target_map': {'target': {}}}),
    ],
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

    hover_switched = scenario.load_scenario('mission_hover', mission='waypoint')
    assert hover_switched['mission']['tree'] == 'Waypoint'
    assert hover_switched['mission']['parameters']['hold_s'] == 2.0
    assert hover_switched['mission']['parameters']['mission_timeout_s'] == 300.0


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
        if kwargs['executable'] == 'mission_view':  # needs no clock, and following one costs processor time
            assert 'parameters' not in kwargs
            return real_node(**kwargs)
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
        started = action.execute(context)
    # The mission program waits for the numbers of the flight node.
    names = [action.node_executable for action in started if isinstance(action, real_node)]
    assert sorted(names) == ['aruco_node', 'camera_frames', 'flight_node', 'mission_view']
    assert params == dict.fromkeys(['flight_node', 'mission_runner', 'camera_frames', 'aruco_node'], expected)


@pytest.mark.parametrize('chosen', ['camera', 'front', None])
def test_each_node_gets_its_own_camera_frame_and_topic_remaps(monkeypatch, chosen):
    launch_spec = importlib.util.spec_from_file_location(
        'demo_launch', ROOT / 'src/reference_missions/launch/demo.launch.py'
    )
    app = importlib.util.module_from_spec(launch_spec)
    launch_spec.loader.exec_module(app)
    data = scenario.load_scenario('aruco_inspection')
    data['vehicle']['cameras'] = {
        'camera': {
            'expected_frame': 'camera_optical_frame',
            'image_topic': '/camera/image_raw',
            'info_topic': '/camera/camera_info',
            'extrinsics': {'translation': [0.1, 0.0, 0.0]},
        },
        'front': {
            'expected_frame': 'front_optical_frame',
            'image_topic': '/front/image_raw',
            'info_topic': '/front/camera_info',
            'depth_topic': '/front/depth/image_raw',
            'depth_info_topic': '/front/depth/camera_info',
            'extrinsics': {'translation': [0.2, 0.0, 0.0]},
        },
    }
    node_entry = {'package': 'aruco_perception', 'executable': 'aruco_node', 'parameters': {'target_id': 7}}
    if chosen is not None:
        node_entry['camera'] = chosen
    data['nodes'] = [node_entry]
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
        'camera_frames': ('camera_optical_frame', [0.1, 0.0, 0.0]),
        'front_frames': ('front_optical_frame', [0.2, 0.0, 0.0]),
    }
    (node_call,) = [call for call in calls if call['executable'] == 'aruco_node']
    params = node_call['parameters'][0]
    if chosen is None:
        assert 'optical_frame' not in params and 'remappings' not in node_call
    elif chosen == 'camera':
        assert params['optical_frame'] == 'camera_optical_frame' and 'remappings' not in node_call
    else:
        assert params['optical_frame'] == 'front_optical_frame'
        assert node_call['remappings'] == [
            ('/camera/image_raw', '/front/image_raw'),
            ('/camera/camera_info', '/front/camera_info'),
            ('/camera/depth/image_raw', '/front/depth/image_raw'),
            ('/camera/depth/camera_info', '/front/depth/camera_info'),
        ]


class FakeNode:
    """Stands in for the parameter service client. Without numbers it never answers."""

    def __init__(self, has):
        self.has, self.asked, self.pending = has, 0, []

    def wait_for_service(self, timeout_sec):
        return True

    srv_name = 'flight_node/get_parameters'

    def call_async(self, request):
        from rclpy.task import Future

        self.asked += 1
        self.names = set(request.names)
        self.pending.append(Future())
        if self.has is not None:
            self.reply(self.pending[-1])
        return self.pending[-1]

    def reply(self, pending):
        values = [Parameter(key, value=value).get_parameter_value() for key, value in self.has.items()]
        pending.set_result(Mock(values=values if self.has.keys() == self.names else []))

    def remove_pending_request(self, pending):
        self.pending.remove(pending)


RIGHT = {'max_radius': 50.0, 'supervisor': 'nobody'}


@pytest.fixture
def read_back(monkeypatch):
    launch_spec = importlib.util.spec_from_file_location(
        'demo_launch', ROOT / 'src/reference_missions/launch/demo.launch.py'
    )
    app = importlib.util.module_from_spec(launch_spec)
    launch_spec.loader.exec_module(app)

    def start(node):
        ros = Mock()
        ros.create_client.return_value = node
        monkeypatch.setattr(app, 'get_ros_node', lambda _: ros)
        monkeypatch.setattr(app.time, 'monotonic', lambda: start.now)
        return app._ReadBack(None, 'mine', RIGHT, ['the mission program'])

    start.now = 0.0
    return start


@pytest.mark.parametrize('slow', [False, True])
def test_the_mission_program_starts_once_the_numbers_are_right(read_back, slow):
    node = FakeNode(None)
    check = read_back(node)
    for _ in range(2):  # no answer yet, so it is asked again
        (later,) = check.ask(None)
        assert later != 'the mission program'
    node.has = RIGHT
    if slow:
        node.reply(node.pending[0])  # to the first request, later than the time between two of them
    else:
        check.ask(None)
    assert node.asked == (2 if slow else 3) and check.ask(None) == ['the mission program']
    assert [call.args[0] for call in check.log.info.call_args_list] == [
        'flight_node runs with: max_radius 50, supervisor nobody',
        'the flight node has all 2 numbers of the vehicle mine',
    ]


@pytest.mark.parametrize(
    ('has', 'wrong'),
    [
        ({'max_radius': 5.0, 'supervisor': 'nobody'}, 'max_radius 5.0, not 50.0'),
        ({'supervisor': 'nobody'}, 'max_radius None, not 50.0; supervisor None, not nobody'),
    ],
)
def test_startup_ends_when_a_number_did_not_arrive(read_back, has, wrong):
    check = read_back(FakeNode(has))
    check.ask(None)
    # Said at once, because nobody asks again when the launch is stopped now.
    message = f'the flight node does not have the numbers of the vehicle mine: {wrong}'
    check.log.error.assert_called_once_with(message)
    with pytest.raises(RuntimeError) as error:
        check.ask(None)
    assert str(error.value) == message


def test_startup_does_not_wait_for_ever_for_the_numbers(read_back):
    check = read_back(FakeNode(None))
    read_back.now = 59.0
    assert check.ask(None)
    read_back.now = 61.0
    with pytest.raises(RuntimeError, match='the flight node did not say which numbers it has'):
        check.ask(None)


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
    assert data['schema'] == 3
    assert data['vehicle']['name'] == vehicle
    assert data['world'] == 'marker'
    assert list(data['vehicle']['cameras']) == ['camera'] and 'depth_topic' not in data['vehicle']['cameras']['camera']
    assert data['graphics']['camera_resolution'] == '360p'
    assert data['evaluation']['ground_truth'] is True
    aruco = scenario.aruco_node(data)
    assert aruco is not None
    assert aruco['parameters']['target_id'] == expected_target
    assert data['marker']['id'] == expected_target
    assert len(data['distractors']) == expected_distractor_count


def test_aruco_absent_scenario_and_distractor_collision_rejection(tmp_path):
    data = scenario.load_scenario('aruco_absent', camera_resolution='360p')
    assert data['schema'] == 3
    assert data['vehicle']['name'] == 'x500_down'
    assert data['world'] == 'default'
    assert data['world_package'] is None
    assert data['evaluation'] == {'ground_truth': True, 'expect_target': False, 'targets': []}
    aruco = scenario.aruco_node(data)
    assert aruco is not None
    assert aruco['parameters']['target_id'] == 7
    assert aruco['parameters']['dictionary'] == 'DICT_4X4_50'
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


def test_arena_answer_and_truth_are_not_inputs_to_any_application_node(monkeypatch):
    spec = importlib.util.spec_from_file_location('demo_launch', ROOT / 'src/reference_missions/launch/demo.launch.py')
    app = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(app)
    data = scenario.load_scenario('round_trip')
    assert data['arena']['landing_pad'] == 'pad_flat'
    # Even if a launcher reads the complete scenario, only application inputs go to nodes.
    data['arena']['landing_pad'] = 'answer_only'
    data['evaluation']['topic'] = '/evaluation/vehicle_pose'
    data['vehicle']['cameras']['camera']['extrinsics'] = {'translation': [0.0, 0.0, -0.1]}
    monkeypatch.setattr(app, 'Path', lambda _: Mock(**{'read_text.return_value': json.dumps(data)}))
    monkeypatch.setattr(app, 'get_ros_node', Mock())
    monkeypatch.setattr(app, '_write_executor_params_file', Mock(wraps=app._write_executor_params_file))
    monkeypatch.setattr(app, 'Node', Mock(wraps=app.Node))
    context = LaunchContext()
    for action in app.generate_launch_description().entities:
        action.execute(context)
    calls = [call.kwargs for call in app.Node.call_args_list]
    assert {'mission_runner', 'flight_node', 'camera_frames'} <= {c['executable'] for c in calls}
    inputs = [*calls, app._write_executor_params_file.call_args.args]
    for forbidden in ('answer_only', 'landing_pad', 'pad_flat', 'pad_raised', '/evaluation'):
        assert forbidden not in str(inputs)
