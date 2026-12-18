import importlib.util
from pathlib import Path
import pytest

spec = importlib.util.spec_from_file_location("scenario", Path(__file__).resolve().parents[1] / "tools/scenario.py")
scenario = importlib.util.module_from_spec(spec)
spec.loader.exec_module(scenario)


@pytest.mark.parametrize("name", ["x500", "x500_front", "x500_down", "x500_depth"])
def test_stock_scenarios(name):
    data = scenario.load_scenario(name)
    assert data["schema"] == 2
    assert data["vehicle"] in scenario.VEHICLES


def test_override_cannot_silently_change_sensor_contract():
    with pytest.raises(ValueError, match="camera contract"):
        scenario.load_scenario("x500", vehicle="gz_x500_depth")


def test_path_traversal_rejected():
    with pytest.raises(ValueError):
        scenario.load_scenario("../secrets")


def test_optional_real_time_factor_cap():
    assert scenario.load_scenario("x500_down", max_rtf=0.5)["max_rtf"] == 0.5
    for cap in (0, 0.1, 1.1, float("nan"), float("inf")):
        with pytest.raises(ValueError, match="max_rtf"):
            scenario.load_scenario("x500_down", max_rtf=cap)


def test_legacy_scenario_migrates_without_changing_parameters(tmp_path):
    import yaml
    data = yaml.safe_load((Path(__file__).resolve().parents[1] / 'scenarios/x500_down.yaml').read_text())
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
    for kwargs in ({'camera_resolution':'1080p'}, {'shadows':'false'}, {'gui_size':[0,0]}):
        with pytest.raises(ValueError):
            scenario.load_scenario('x500_down', **kwargs)


def test_downstream_resources_register_package_local_plugin():
    data = scenario.load_scenario('downstream_example')
    assert data['mission']['tree'] == 'ExampleInspection'
    assert data['mission']['plugins'] == ['downstream_example/plugins']


def test_explicit_profile_replaces_scenario_settings_and_rejects_typos(tmp_path):
    import yaml
    path=Path(__file__).resolve().parents[1]/'scenarios/x500_down.yaml'
    data=yaml.safe_load(path.read_text())
    data['graphics']={'camera_resolution':'360p','shadows':False}
    (tmp_path/'x500_down.yaml').write_text(yaml.safe_dump(data))
    assert scenario.load_scenario('x500_down',root=tmp_path)['graphics']['camera_resolution']=='360p'
    assert scenario.load_scenario('x500_down',root=tmp_path,profile='normal')['graphics']['camera_resolution']=='stock'
    data['graphics']['shadow']=False
    (tmp_path/'x500_down.yaml').write_text(yaml.safe_dump(data))
    with pytest.raises(ValueError,match='graphics fields'):
        scenario.load_scenario('x500_down',root=tmp_path)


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
    base = yaml.safe_load(path.read_text())

    bad_unknown = yaml.safe_load(yaml.safe_dump(base))
    bad_unknown['mission']['parameters']['route_waypoint_enu_m'] = [0.0, 2.0, 2.0]
    (tmp_path / 'x500_down.yaml').write_text(yaml.safe_dump(bad_unknown))
    with pytest.raises(ValueError, match='unknown mission parameters'):
        scenario.load_scenario('x500_down', root=tmp_path)

    bad_timeout = yaml.safe_load(yaml.safe_dump(base))
    bad_timeout['mission']['parameters']['timeout_s'] = 601.0
    (tmp_path / 'x500_down.yaml').write_text(yaml.safe_dump(bad_timeout))
    with pytest.raises(ValueError, match='600'):
        scenario.load_scenario('x500_down', root=tmp_path)

    bad_yolo = yaml.safe_load(yaml.safe_dump(base))
    bad_yolo['perception'] = {'kind': 'yolo'}
    (tmp_path / 'x500_down.yaml').write_text(yaml.safe_dump(bad_yolo))
    with pytest.raises(ValueError, match='unknown perception kind'):
        scenario.load_scenario('x500_down', root=tmp_path)

    bad_exec_id = yaml.safe_load(yaml.safe_dump(base))
    bad_exec_id['mission']['parameters']['execution_id'] = 'forged'
    (tmp_path / 'x500_down.yaml').write_text(yaml.safe_dump(bad_exec_id))
    with pytest.raises(ValueError, match='unknown mission parameters|execution_id'):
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
    assert set(['x', 'y', 'z', 'takeoff_m', 'tolerance_m', 'hold_s', 'timeout_s']).issubset(
        wp_params['mission_double_keys']
    )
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
    pkg_dir = tmp_path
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
        (tmp_path / 'bad_core.yaml').write_text(yaml.safe_dump({
            'schema': 2,
            'name': 'bad_core',
            'vehicle': 'gz_x500',
            'world': 'marker',
            'camera': {'kind': 'none'},
            'mission': {'package': 'reference_missions', 'name': 'waypoint'},
        }))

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
    import yaml
    from launch import LaunchContext
    from unittest.mock import Mock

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
        value, = kwargs['parameters']
        if isinstance(value, str):
            path = Path(value)
            value = yaml.safe_load(path.read_text())['/**']['ros__parameters']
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


@pytest.mark.parametrize('name,vehicle,expected_target,expected_distractor_count', [
    ('aruco_inspection', 'gz_x500_mono_cam_down', 7, 1),
    ('aruco_front_inspection', 'gz_x500_mono_cam', 7, 1),
])
def test_aruco_scenarios_resolve_360p_ground_truth_and_markers(name, vehicle, expected_target, expected_distractor_count):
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
