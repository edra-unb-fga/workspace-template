import importlib.util
from pathlib import Path

import pytest

import yamlio

spec = importlib.util.spec_from_file_location('scenario', Path(__file__).resolve().parents[1] / 'tools/scenario.py')
scenario = importlib.util.module_from_spec(spec)
spec.loader.exec_module(scenario)


@pytest.mark.parametrize('name', ['x500', 'x500_front', 'x500_down', 'x500_depth'])
def test_stock_scenarios(name):
    data = scenario.load_scenario(name)
    assert data['schema'] == 2
    assert data['vehicle'] in scenario.VEHICLES


def test_override_cannot_silently_change_sensor_contract():
    with pytest.raises(ValueError, match='camera contract'):
        scenario.load_scenario('x500', vehicle='gz_x500_depth')


def test_path_traversal_rejected():
    with pytest.raises(ValueError):
        scenario.load_scenario('../secrets')


def test_optional_real_time_factor_cap():
    assert scenario.load_scenario('x500_down', max_rtf=0.5)['max_rtf'] == 0.5
    for cap in (0, 0.1, 1.1, float('nan'), float('inf')):
        with pytest.raises(ValueError, match='max_rtf'):
            scenario.load_scenario('x500_down', max_rtf=cap)


def test_legacy_scenario_migrates_without_changing_parameters(tmp_path):
    import yaml

    data = yamlio.load_unique((Path(__file__).resolve().parents[1] / 'scenarios/x500_down.yaml').read_text())
    data['schema'] = 1
    data['mission'] = data['mission']['parameters']
    data['world'] = 'edra_marker'
    (tmp_path / 'x500_down.yaml').write_text(yaml.safe_dump(data))
    with pytest.warns(FutureWarning, match='migrated'):
        result = scenario.load_scenario('x500_down', root=tmp_path)
    assert result['schema'] == 2
    assert result['world'] == 'marker'
    assert result['mission']['tree'] == 'Waypoint'
    assert result['mission']['parameters']['waypoint_enu_m'] == [2, 0, 2]


def test_mission_selection_and_resource_validation():
    assert scenario.load_scenario('x500_down', mission='route')['mission']['tree'] == 'Route'
    with pytest.raises(ValueError):
        scenario.load_scenario('x500_down', mission='../bad')


def test_graphics_profiles_and_overrides():
    assert scenario.load_scenario('benchmark')['world'] == 'benchmark_yard'
    normal = scenario.load_scenario('x500_down')['graphics']
    assert normal['camera_resolution'] == 'stock' and normal['shadows']
    fast = scenario.load_scenario('x500_down', profile='fast')['graphics']
    assert fast['camera_resolution'] == '360p' and not fast['shadows']
    changed = scenario.load_scenario('x500_down', profile='fast', camera_resolution='720p', rviz=False)['graphics']
    assert changed['camera_resolution'] == '720p' and not changed['rviz']
    for kwargs in ({'camera_resolution': '1080p'}, {'shadows': 'false'}, {'gui_size': [0, 0]}):
        with pytest.raises(ValueError):
            scenario.load_scenario('x500_down', **kwargs)


def test_downstream_resources_register_package_local_plugin():
    data = scenario.load_scenario('downstream_example')
    assert data['mission']['tree'] == 'ExampleInspection'
    assert data['mission']['plugins'] == ['downstream_example/plugins']


def test_explicit_profile_replaces_scenario_settings_and_rejects_typos(tmp_path):
    import yaml

    path = Path(__file__).resolve().parents[1] / 'scenarios/x500_down.yaml'
    data = yamlio.load_unique(path.read_text())
    data['graphics'] = {'camera_resolution': '360p', 'shadows': False}
    (tmp_path / 'x500_down.yaml').write_text(yaml.safe_dump(data))
    assert scenario.load_scenario('x500_down', root=tmp_path)['graphics']['camera_resolution'] == '360p'
    assert (
        scenario.load_scenario('x500_down', root=tmp_path, profile='normal')['graphics']['camera_resolution'] == 'stock'
    )
    data['graphics']['shadow'] = False
    (tmp_path / 'x500_down.yaml').write_text(yaml.safe_dump(data))
    with pytest.raises(ValueError, match='graphics fields'):
        scenario.load_scenario('x500_down', root=tmp_path)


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


def test_unknown_or_out_of_range_mission_parameters_fail(tmp_path):
    import yaml

    path = Path(__file__).resolve().parents[1] / 'scenarios/x500_down.yaml'
    base = yamlio.load_unique(path.read_text())

    bad_unknown = yamlio.load_unique(yaml.safe_dump(base))
    bad_unknown['mission']['parameters']['route_waypoint_enu_m'] = [0.0, 2.0, 2.0]
    (tmp_path / 'x500_down.yaml').write_text(yaml.safe_dump(bad_unknown))
    with pytest.raises(ValueError, match='unknown mission parameters'):
        scenario.load_scenario('x500_down', root=tmp_path)

    bad_timeout = yamlio.load_unique(yaml.safe_dump(base))
    bad_timeout['mission']['parameters']['timeout_s'] = 601.0
    (tmp_path / 'x500_down.yaml').write_text(yaml.safe_dump(bad_timeout))
    with pytest.raises(ValueError, match='600'):
        scenario.load_scenario('x500_down', root=tmp_path)

    bad_yolo = yamlio.load_unique(yaml.safe_dump(base))
    bad_yolo['perception'] = {'kind': 'yolo'}
    (tmp_path / 'x500_down.yaml').write_text(yaml.safe_dump(bad_yolo))
    with pytest.raises(ValueError, match='unknown perception kind'):
        scenario.load_scenario('x500_down', root=tmp_path)

    bad_exec_id = yamlio.load_unique(yaml.safe_dump(base))
    bad_exec_id['mission']['parameters']['execution_id'] = 'forged'
    (tmp_path / 'x500_down.yaml').write_text(yaml.safe_dump(bad_exec_id))
    with pytest.raises(ValueError, match=r'unknown mission parameters|execution_id'):
        scenario.load_scenario('x500_down', root=tmp_path)


def test_hold_duration_vs_max_rtf_warns_and_benchmark_timeout_fits_contract():
    bench = scenario.load_scenario('benchmark')
    assert bench['mission']['parameters']['timeout_s'] == 500.0
    with pytest.warns(UserWarning, match='max_rtf'):
        scenario.load_scenario('benchmark', max_rtf=0.25)


def test_downstream_example_forwards_custom_inspection_label_to_executor():
    launch_spec = importlib.util.spec_from_file_location(
        'demo_launch', Path(__file__).resolve().parents[1] / 'src/reference_missions/launch/demo.launch.py'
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


def test_scenario_rejects_unsupported_lists_duplicate_blackboard_keys_and_forwards_recovery_timeout(tmp_path):
    import yaml

    cfg_dir = tmp_path / 'config'
    cfg_dir.mkdir()
    # Exercise scenario validation directly against custom parameters by monkeypatching mission_resource
    orig = scenario.mission_resource

    try:
        scenario.mission_resource = lambda _pkg, _name: {
            'tree': 'Hover',
            'plugins': [],
            'parameters': {
                'takeoff_m': 2.0,
                'mission_timeout_s': 60.0,
                'recovery_timeout_s': 20.0,
                'custom_vec': [1.0, 2.0, 3.0],
            },
        }
        base = {
            'schema': 2,
            'name': 'bad_list',
            'vehicle': 'gz_x500',
            'world': 'marker',
            'camera': {'kind': 'none'},
            'mission': {'package': 'reference_missions', 'name': 'hover'},
        }
        (tmp_path / 'bad_list.yaml').write_text(yaml.safe_dump(base))
        with pytest.raises(ValueError, match='unsupported list'):
            scenario.load_scenario('bad_list', root=tmp_path)

        scenario.mission_resource = lambda _pkg, _name: {
            'tree': 'Waypoint',
            'plugins': [],
            'parameters': {
                'takeoff_m': 2.0,
                'waypoint_enu_m': [2.0, 0.0, 2.0],
                'x': 5.0,
                'mission_timeout_s': 60.0,
            },
        }
        with pytest.raises(ValueError, match='duplicate blackboard keys'):
            scenario.load_scenario('bad_list', root=tmp_path)

        scenario.mission_resource = lambda _pkg, _name: {
            'tree': 'Hover',
            'plugins': [],
            'parameters': {
                'takeoff_m': 2.0,
                'mission_timeout_s': 60.0,
                'recovery_timeout_s': 20.0,
            },
        }
        loaded = scenario.load_scenario('bad_list', root=tmp_path)
    finally:
        scenario.mission_resource = orig

    launch_spec = importlib.util.spec_from_file_location(
        'demo_launch', Path(__file__).resolve().parents[1] / 'src/reference_missions/launch/demo.launch.py'
    )
    demo_launch = importlib.util.module_from_spec(launch_spec)
    launch_spec.loader.exec_module(demo_launch)
    exec_params = demo_launch._executor_parameters(loaded['mission'])
    assert exec_params['recovery_timeout_s'] == 20.0
    assert 'recovery_timeout_s' not in exec_params.get('mission_double_keys', [])


def test_malformed_core_flight_defaults_are_rejected_regardless_of_default_type(tmp_path):
    import yaml

    orig = scenario.mission_resource
    try:
        (tmp_path / 'bad_core.yaml').write_text(
            yaml.safe_dump(
                {
                    'schema': 2,
                    'name': 'bad_core',
                    'vehicle': 'gz_x500',
                    'world': 'marker',
                    'camera': {'kind': 'none'},
                    'mission': {'package': 'reference_missions', 'name': 'waypoint'},
                }
            )
        )

        scenario.mission_resource = lambda _pkg, _name: {
            'tree': 'Waypoint',
            'plugins': [],
            'parameters': {
                'takeoff_m': 2.0,
                'waypoint_enu_m': 2.0,
                'mission_timeout_s': 60.0,
            },
        }
        with pytest.raises(ValueError, match='invalid waypoint_enu_m'):
            scenario.load_scenario('bad_core', root=tmp_path)

        scenario.mission_resource = lambda _pkg, _name: {
            'tree': 'Hover',
            'plugins': [],
            'parameters': {
                'takeoff_m': 'bad',
                'mission_timeout_s': 60.0,
            },
        }
        with pytest.raises(ValueError, match='invalid mission takeoff_m'):
            scenario.load_scenario('bad_core', root=tmp_path)

        for bad_plural in ('bad', 3, [[1.0, 2.0, 3.0]]):
            scenario.mission_resource = lambda _pkg, _name, val=bad_plural: {
                'tree': 'Route',
                'plugins': [],
                'parameters': {
                    'takeoff_m': 2.0,
                    'waypoints_enu_m': val,
                    'mission_timeout_s': 60.0,
                },
            }
            with pytest.raises(ValueError, match='unsupported mission parameter waypoints_enu_m'):
                scenario.load_scenario('bad_core', root=tmp_path)
    finally:
        scenario.mission_resource = orig


def test_mission_and_verify_timeout_budgets_scale_with_recovery_timeout():
    default_params = {'mission_timeout_s': 120.0}
    default_result_timeout = scenario.mission_result_timeout_s(default_params)
    default_verify_timeout = scenario.verify_mission_timeout_s(default_params)
    assert default_result_timeout == 120.0 + 65.0 + scenario.MISSION_RESULT_BUFFER_S
    assert default_verify_timeout > (
        scenario.MISSION_READY_TIMEOUT_S
        + scenario.MISSION_DISCOVERY_TIMEOUT_S
        + default_result_timeout
        + scenario.MISSION_CANCEL_TIMEOUT_S
        + scenario.recovery_timeout_s(default_params)
    )

    custom_params = {'mission_timeout_s': 120.0, 'recovery_timeout_s': 180.0}
    custom_result_timeout = scenario.mission_result_timeout_s(custom_params)
    custom_verify_timeout = scenario.verify_mission_timeout_s(custom_params)
    assert custom_result_timeout == 120.0 + 180.0 + scenario.MISSION_RESULT_BUFFER_S
    assert custom_verify_timeout > (
        scenario.MISSION_READY_TIMEOUT_S
        + scenario.MISSION_DISCOVERY_TIMEOUT_S
        + custom_result_timeout
        + scenario.MISSION_CANCEL_TIMEOUT_S
        + scenario.recovery_timeout_s(custom_params)
    )


@pytest.mark.parametrize('override,expected', [(None, True), ('false', False)])
def test_application_launch_propagates_clock_without_gazebo(monkeypatch, override, expected):
    import json
    from unittest.mock import Mock

    from launch import LaunchContext

    spec = importlib.util.spec_from_file_location(
        'demo_launch', Path(__file__).resolve().parents[1] / 'src/reference_missions/launch/demo.launch.py'
    )
    app = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(app)
    data = scenario.load_scenario('aruco_inspection')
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


@pytest.mark.parametrize(
    'name,vehicle,expected_target,expected_distractor_count',
    [
        ('aruco_inspection', 'gz_x500_mono_cam_down', 7, 1),
        ('aruco_front_inspection', 'gz_x500_mono_cam', 7, 1),
    ],
)
def test_aruco_scenarios_resolve_360p_ground_truth_and_markers(
    name, vehicle, expected_target, expected_distractor_count
):
    data = scenario.load_scenario(name, camera_resolution='360p')
    assert data['schema'] == 2
    assert data['vehicle'] == vehicle
    assert data['world'] == 'marker'
    assert data['camera']['kind'] == 'mono'
    assert data['graphics']['camera_resolution'] == '360p'
    assert data['evaluation']['ground_truth'] is True
    assert data['perception']['kind'] == 'aruco'
    assert data['perception']['target_id'] == expected_target
    assert data['marker']['id'] == expected_target
    assert len(data['distractors']) == expected_distractor_count


def test_aruco_absent_scenario_and_distractor_collision_rejection(tmp_path):
    data = scenario.load_scenario('aruco_absent', camera_resolution='360p')
    assert data['schema'] == 2
    assert data['vehicle'] == 'gz_x500_mono_cam_down'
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


def _variant(tmp_path, base='x500_down', **fields):
    import yaml

    path = Path(__file__).resolve().parents[1] / 'scenarios' / f'{base}.yaml'
    data = yamlio.load_unique(path.read_text()) | fields
    (tmp_path / path.name).write_text(yaml.safe_dump(data))
    return scenario.load_scenario(base, root=tmp_path)


def test_package_resources_resolve_without_sim_packages(tmp_path):
    world = {'package': 'training_worlds', 'name': 'yard'}
    rviz = {'package': 'training_views', 'name': 'front'}
    data = _variant(tmp_path, world=world, rviz_config=rviz)
    assert (data['world_package'], data['world']) == ('training_worlds', 'yard')
    assert data['rviz_config'] == rviz
    assert 'rviz_config' not in data['graphics']
    assert data['perception'] == {'kind': 'none', 'nodes': []}
    for name in scenario.WORLDS:
        stock = scenario.load_scenario('x500_down', world=name, root=tmp_path)
        assert stock['world'] == name
        assert stock['world_package'] == (None if name == 'default' else 'reference_sim')
    assert scenario.load_scenario('x500')['rviz_config'] == {'package': 'reference_bringup', 'name': 'camera'}


@pytest.mark.parametrize('field', ['world', 'rviz_config'])
@pytest.mark.parametrize(
    'value',
    [
        'unregistered',
        [],
        {'name': 'view'},
        {'package': '../other', 'name': 'view'},
        {'package': 'pkg', 'name': 'a/b'},
        {'package': 'pkg', 'name': 'view', 'path': 'view'},
    ],
)
def test_invalid_package_resources(tmp_path, field, value):
    with pytest.raises(ValueError, match=field):
        _variant(tmp_path, **{field: value})


def test_custom_perception_normalizes_shorthand_and_multiple_nodes(tmp_path):
    node = {
        'package': 'observers',
        'executable': 'detect',
        'parameters': {
            'enabled': True,
            'count': 2,
            'threshold': 0.25,
            'label': 'on',
            'ids': [1, 2],
            'flags': [True, False],
            'weights': [0.3, 0.7],
            'classes': ['red', 'blue'],
        },
    }
    shorthand = _variant(tmp_path, perception=node)
    assert shorthand['perception'] == {'kind': 'custom', 'nodes': [node]}
    second = {'package': 'observers', 'executable': 'track'}
    data = _variant(tmp_path, perception={'kind': 'custom', 'nodes': [node, second]})
    assert data['perception']['nodes'] == [node, second | {'parameters': {}}]
    with pytest.raises(ValueError, match='requires a camera'):
        _variant(tmp_path, base='x500', perception=node)


def test_perception_preflight_resolves_installed_executables():
    node = scenario.load_scenario('aruco_inspection')['perception']['nodes'][0]
    scenario.validate_perception_executables([node])
    for invalid in (node | {'package': 'missing_observer'}, node | {'executable': 'missing_node'}):
        with pytest.raises(ValueError, match='perception executable unavailable'):
            scenario.validate_perception_executables([node, invalid])


@pytest.mark.parametrize(
    'package,executable',
    [
        ('px4_flight_adapter', 'flight_adapter'),
        ('mission_executor', 'mission_runner'),
        ('camera_tools', 'camera_frames'),
    ],
)
def test_perception_cannot_duplicate_critical_nodes(tmp_path, package, executable):
    with pytest.raises(ValueError, match='critical node'):
        _variant(tmp_path, perception={'package': package, 'executable': executable})


def test_custom_aruco_uses_same_evaluation_contract(tmp_path):
    node = {'package': 'aruco_perception', 'executable': 'aruco_node', 'parameters': {'max_age_s': 0.3}}
    evaluation = {'ground_truth': True}
    config = {'kind': 'custom', 'nodes': [{'package': 'observers', 'executable': 'detect'}, node]}
    data = _variant(tmp_path, perception=config, evaluation=evaluation)
    assert data['perception']['target_id'] == data['marker']['id']
    assert data['perception']['nodes'][1]['parameters'] == {
        'dictionary': 'DICT_4X4_50',
        'target_id': 7,
        'marker_size_m': 0.5,
        'max_age_s': 0.3,
    }
    assert data['evaluation']['targets'] == ['reference_marker']
    with pytest.raises(ValueError, match='must include reference_marker'):
        _variant(tmp_path, perception=config, evaluation=evaluation | {'targets': ['pad']})
    with pytest.raises(ValueError, match='must match marker'):
        _variant(tmp_path, perception=node | {'parameters': {'target_id': 8}}, evaluation=evaluation)
    with pytest.raises(ValueError, match='duplicate ArUco'):
        _variant(tmp_path, perception={'kind': 'custom', 'nodes': [node, node]})


@pytest.mark.parametrize(
    'bad',
    [
        {'kind': 'custom', 'nodes': []},
        {'kind': 'custom', 'nodes': [{}]},
        {'kind': 'custom', 'nodes': 'invalid'},
        {'kind': 'none', 'nodes': [{}]},
        {'package': '../pkg', 'executable': 'node'},
        {'package': 'pkg', 'executable': '/bin/node'},
        {'package': 'pkg', 'executable': 'node', 'parameters': []},
        {'kind': 'aruco', 'target_id': True},
        {'kind': 'aruco', 'marker_size_m': False},
        {'kind': 'aruco', 'target_id': 50},
        {'kind': 'aruco', 'dictionary': []},
    ],
)
def test_invalid_perception_configuration(tmp_path, bad):
    with pytest.raises(ValueError, match='perception'):
        _variant(tmp_path, perception=bad)


@pytest.mark.parametrize(
    'parameters',
    [
        {'use_sim_time': True},
        {'optical_frame': 'overridden'},
        {'limit': float('nan')},
        {'values': [float('inf')]},
        {'values': []},
        {'values': [True, 1]},
        {'values': [1, 0.5]},
        {'values': ['a', 1]},
        {'values': [[1]]},
        {'nested': {'key': 3}},
        {'value': None},
        {'value': 2**63},
        {'values': [0, -(2**63) - 1]},
    ],
)
def test_invalid_perception_parameters(tmp_path, parameters):
    node = {'package': 'observers', 'executable': 'detect', 'parameters': parameters}
    with pytest.raises(ValueError, match='perception parameter'):
        _variant(tmp_path, perception=node)


def test_marker_and_observer_defaults_and_negative_control(tmp_path):
    config = {'marker': {}, 'perception': {'kind': 'aruco'}}
    data = _variant(tmp_path, evaluation={'ground_truth': True}, **config)
    assert data['marker'] == {
        'offset_enu_m': [0, 0, 0.001],
        'yaw_rad': 0.0,
        'id': 7,
        'dictionary': 'DICT_4X4_50',
        'size_m': 0.5,
    }
    params = {'dictionary': 'DICT_4X4_50', 'target_id': 7, 'marker_size_m': 0.5}
    assert data['perception'] == {
        'kind': 'aruco',
        **params,
        'nodes': [{'package': 'aruco_perception', 'executable': 'aruco_node', 'parameters': params}],
    }
    assert data['evaluation'] == {'ground_truth': True, 'expect_target': True, 'targets': ['reference_marker']}
    negative = _variant(tmp_path, evaluation={'ground_truth': True, 'expect_target': False}, **config)
    assert negative['evaluation'] == {'ground_truth': True, 'expect_target': False, 'targets': []}
    assert _variant(tmp_path, **config)['evaluation'] == {'ground_truth': False, 'expect_target': False, 'targets': []}


@pytest.mark.parametrize('mismatch', [{'target_id': 8}, {'dictionary': 'DICT_5X5_100'}, {'marker_size_m': 0.51}])
def test_aruco_requires_matching_marker(tmp_path, mismatch):
    with pytest.raises(ValueError, match='must match marker'):
        _variant(tmp_path, perception={'kind': 'aruco', **mismatch})


@pytest.mark.parametrize(
    'evaluation',
    [
        {'ground_truth': 1},
        {'expect_target': 'false'},
        {'targets': 'marker'},
        {'targets': ['']},
        {'targets': ['../marker']},
        {'targets': [1]},
        {'expect_target': True, 'targets': []},
        {'expect_targets': False},
        {'target': ['pad']},
    ],
)
def test_invalid_evaluation(tmp_path, evaluation):
    with pytest.raises(ValueError, match='evaluation'):
        _variant(tmp_path, evaluation=evaluation)


def test_top_level_world_package_rejected(tmp_path):
    with pytest.raises(ValueError, match='world: \\{package, name\\}'):
        _variant(tmp_path, world_package='training')


@pytest.mark.parametrize('base', ['x500_down', 'x500'])
def test_only_critical_processes_request_shutdown(tmp_path, monkeypatch, base):
    import json
    from unittest.mock import Mock

    from launch import LaunchContext

    spec = importlib.util.spec_from_file_location(
        'demo_launch', Path(__file__).resolve().parents[1] / 'src/reference_missions/launch/demo.launch.py'
    )
    app = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(app)
    critical = {'flight_adapter', 'mission_runner'}
    observers = []
    if base == 'x500_down':
        critical.add('camera_frames')
        observers = [
            {'package': 'observers', 'executable': name, 'parameters': {'threshold': 0.4}}
            for name in ('detect', 'track')
        ]
    config = {'kind': 'custom', 'nodes': observers} if observers else {'kind': 'none'}
    data = _variant(tmp_path, base=base, perception=config)
    scenario_file = tmp_path / 'scenario.json'
    scenario_file.write_text(json.dumps(data))
    monkeypatch.setattr(app, 'Path', lambda _: scenario_file)
    nodes = {}
    real_node = app.Node

    def record_node(**kwargs):
        node = real_node(**kwargs)
        nodes[kwargs['executable']] = (node, kwargs)
        return node

    monkeypatch.setattr(app, 'Node', record_node)
    monkeypatch.setattr(app, 'OnProcessExit', Mock(wraps=app.OnProcessExit))
    context = LaunchContext()
    context.launch_configurations['use_sim_time'] = 'false'
    app._launch_nodes(context)
    shutdown_targets = [
        call.kwargs['target_action']
        for call in app.OnProcessExit.call_args_list
        if any(isinstance(action, app.EmitEvent) for action in call.kwargs['on_exit'])
    ]
    assert set(shutdown_targets) == {nodes[name][0] for name in critical}
    for observer in observers:
        node, kwargs = nodes[observer['executable']]
        assert node not in shutdown_targets
        assert kwargs['respawn'] is True and kwargs['respawn_delay'] == 2.0
        assert kwargs['parameters'] == [
            {'threshold': 0.4, 'use_sim_time': False, 'optical_frame': data['camera']['expected_frame']}
        ]


@pytest.mark.parametrize('field', ['expected_frame', 'image_topic', 'info_topic', 'depth_topic', 'depth_info_topic'])
@pytest.mark.parametrize('missing', [False, True])
def test_camera_contract_rejects_missing_or_divergent_fields(tmp_path, field, missing):
    import yaml

    name = 'x500_depth' if field.startswith('depth_') else 'x500_down'
    path = Path(__file__).resolve().parents[1] / 'scenarios' / f'{name}.yaml'
    data = yamlio.load_unique(path.read_text())
    if missing:
        del data['camera'][field]
    else:
        data['camera'][field] = '/wrong'
    (tmp_path / path.name).write_text(yaml.safe_dump(data))
    with pytest.raises(ValueError, match=field):
        scenario.load_scenario(name, root=tmp_path)


@pytest.mark.parametrize(
    'config',
    [
        None,
        {},
        [],
        {'reason': 'missing flag'},
        {'expect_flight': 'false'},
        {'expect_flight': 1},
        {'expect_flight': True, 'unknown': 2},
        {'expect_flight': False},
        {'expect_flight': False, 'reason': '  '},
        {'expect_flight': False, 'reason': 42},
    ],
)
def test_invalid_verification_declarations(tmp_path, config):
    import yaml

    path = Path(__file__).resolve().parents[1] / 'scenarios/x500.yaml'
    data = yamlio.load_unique(path.read_text())
    data['verification'] = config
    (tmp_path / path.name).write_text(yaml.safe_dump(data))
    with pytest.raises(ValueError, match='verification'):
        scenario.load_scenario('x500', root=tmp_path)


def test_flight_verification_defaults_on_and_ground_scenarios_give_reason(tmp_path):
    import yaml

    assert scenario.load_scenario('x500')['verification'] == {'expect_flight': True}
    path = Path(__file__).resolve().parents[1] / 'scenarios/x500.yaml'
    data = yamlio.load_unique(path.read_text())
    data['verification'] = {'expect_flight': False, 'reason': 'ground-only diagnostic'}
    (tmp_path / path.name).write_text(yaml.safe_dump(data))
    assert scenario.load_scenario('x500', root=tmp_path)['verification'] == data['verification']
