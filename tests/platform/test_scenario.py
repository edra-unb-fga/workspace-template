"""Core scenario resolver contract tests independent of named template scenarios."""

import copy
import importlib.util
import json
import os
import subprocess
import sys
from unittest.mock import Mock

import numpy as np
import pytest
import yaml

import edra_pytest
import yamlio
from launch import LaunchContext

sys.path.insert(0, str(edra_pytest.repo_root() / 'src/camera_tools'))
from camera_tools.topics import (
    CAMERA_IMAGE_TOPIC,
    CAMERA_INFO_TOPIC,
    DEPTH_IMAGE_TOPIC,
    DEPTH_INFO_TOPIC,
    OPTICAL_FRAME,
)

ROOT = edra_pytest.repo_root()
spec = importlib.util.spec_from_file_location('scenario', ROOT / 'tools/scenario.py')
scenario = importlib.util.module_from_spec(spec)
spec.loader.exec_module(scenario)


def _base_scenario(kind='mono', name=None):
    vehicle, default_name = {
        'none': ('x500', 'no_cam'),
        'depth': ('x500_depth', 'depth_cam'),
        'mono': ('x500_down', 'mono_cam'),
    }[kind]
    return {
        'schema': 3,
        'name': name or default_name,
        'vehicle': vehicle,
        'world': 'marker',
        'mission': {
            'name': 'waypoint',
            'package': 'reference_missions',
            'parameters': {
                'takeoff_m': 2.0,
                'waypoint_enu_m': [2.0, 0.0, 2.0],
                'hold_s': 2.0,
            },
        },
    }


def _write_scenario(tmp_path, data):
    path = tmp_path / f'{data["name"]}.yaml'
    path.write_text(yaml.safe_dump(data))
    return path


def _variant(tmp_path, kind='mono', **fields):
    data = _base_scenario(kind=kind) | fields
    _write_scenario(tmp_path, data)
    return scenario.load_scenario(data['name'], root=tmp_path)


def test_another_vehicle_brings_its_own_cameras(tmp_path):
    data = _base_scenario(kind='none')
    _write_scenario(tmp_path, data)
    assert scenario.load_scenario(data['name'], root=tmp_path)['vehicle']['cameras'] == {}
    vehicle = scenario.load_scenario(data['name'], vehicle='x500_depth', root=tmp_path)['vehicle']
    assert vehicle['cameras'] == {
        'camera': {
            'depth': True,
            'expected_frame': OPTICAL_FRAME,
            'image_topic': CAMERA_IMAGE_TOPIC,
            'info_topic': CAMERA_INFO_TOPIC,
            'depth_topic': DEPTH_IMAGE_TOPIC,
            'depth_info_topic': DEPTH_INFO_TOPIC,
        }
    }
    assert vehicle['simulation']['cameras'] == {'camera': {'image': 'IMX214', 'depth': 'StereoOV7251'}}


def test_path_traversal_rejected():
    with pytest.raises(ValueError):
        scenario.load_scenario('../secrets')


def test_optional_real_time_factor_cap(tmp_path):
    assert _variant(tmp_path, max_rtf=0.5)['max_rtf'] == 0.5
    assert _variant(tmp_path, max_rtf=5.0)['max_rtf'] == 5.0
    data = _base_scenario(kind='mono')
    _write_scenario(tmp_path, data)
    for cap in (0, 0.1, 5.01, float('nan'), float('inf')):
        with pytest.raises(ValueError, match='max_rtf'):
            scenario.load_scenario(data['name'], max_rtf=cap, root=tmp_path)


def test_legacy_scenario_explains_how_to_update(tmp_path):
    data = _base_scenario(kind='mono')
    data['schema'] = 1
    data['mission'] = data['mission']['parameters']
    data['world'] = 'edra_marker'
    _write_scenario(tmp_path, data)
    with pytest.raises(scenario.ScenarioError, match=r'schema 1.*schema: 3.*mission.parameters'):
        scenario.load_scenario(data['name'], root=tmp_path)


def test_mission_path_traversal_rejected(tmp_path):
    data = _base_scenario(kind='mono')
    _write_scenario(tmp_path, data)
    with pytest.raises(ValueError):
        scenario.load_scenario(data['name'], mission='../bad', root=tmp_path)


def test_graphics_profiles_and_overrides(tmp_path):
    data = _base_scenario(kind='mono')
    _write_scenario(tmp_path, data)
    normal = scenario.load_scenario(data['name'], root=tmp_path)['graphics']
    assert normal['camera_resolution'] == 'stock' and normal['shadows']
    fast = scenario.load_scenario(data['name'], profile='fast', root=tmp_path)['graphics']
    assert fast['camera_resolution'] == '360p' and not fast['shadows']
    changed = scenario.load_scenario(data['name'], profile='fast', camera_resolution='720p', rviz=False, root=tmp_path)[
        'graphics'
    ]
    assert changed['camera_resolution'] == '720p' and not changed['rviz']
    for kwargs in ({'camera_resolution': '1080p'}, {'shadows': 'false'}, {'gui_size': [0, 0]}):
        with pytest.raises(ValueError):
            scenario.load_scenario(data['name'], root=tmp_path, **kwargs)


def test_explicit_profile_replaces_scenario_settings_and_rejects_typos(tmp_path):
    data = _base_scenario(kind='mono')
    data['graphics'] = {'camera_resolution': '360p', 'shadows': False}
    _write_scenario(tmp_path, data)
    assert scenario.load_scenario(data['name'], root=tmp_path)['graphics']['camera_resolution'] == '360p'
    assert (
        scenario.load_scenario(data['name'], root=tmp_path, profile='normal')['graphics']['camera_resolution']
        == 'stock'
    )
    data['graphics']['shadow'] = False
    _write_scenario(tmp_path, data)
    with pytest.raises(ValueError, match=r'graphics\.shadow: unknown field'):
        scenario.load_scenario(data['name'], root=tmp_path)


def test_unknown_or_out_of_range_mission_parameters_fail(tmp_path):
    base = _base_scenario(kind='mono')

    bad_unknown = copy.deepcopy(base)
    bad_unknown['mission']['parameters']['route_waypoint_enu_m'] = [0.0, 2.0, 2.0]
    _write_scenario(tmp_path, bad_unknown)
    with pytest.raises(ValueError, match='unknown mission parameters'):
        scenario.load_scenario(base['name'], root=tmp_path)

    bad_yolo = copy.deepcopy(base)
    bad_yolo['perception'] = {'kind': 'yolo'}
    _write_scenario(tmp_path, bad_yolo)
    with pytest.raises(ValueError, match=r'only \{kind: aruco\} is supported'):
        scenario.load_scenario(base['name'], root=tmp_path)

    unknown = copy.deepcopy(base)
    unknown['mission']['parameters']['mission_id'] = 'forged'
    _write_scenario(tmp_path, unknown)
    with pytest.raises(ValueError, match='unknown mission parameters'):
        scenario.load_scenario(base['name'], root=tmp_path)


def test_scenario_rejects_unsupported_lists_duplicate_blackboard_keys_and_forwards_recovery_timeout(tmp_path):
    orig = scenario.mission_resource

    try:
        scenario.mission_resource = lambda _pkg, _name: {
            'tree': 'Hover',
            'packages': [],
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
            'vehicle': 'x500',
            'world': 'marker',
            'mission': {'package': 'reference_missions', 'name': 'hover'},
        }
        _write_scenario(tmp_path, base)
        with pytest.raises(ValueError, match='unsupported list'):
            scenario.load_scenario('bad_list', root=tmp_path)

        scenario.mission_resource = lambda _pkg, _name: {
            'tree': 'Waypoint',
            'packages': [],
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
            'packages': [],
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
        'demo_launch', ROOT / 'src/reference_missions/launch/demo.launch.py'
    )
    demo_launch = importlib.util.module_from_spec(launch_spec)
    launch_spec.loader.exec_module(demo_launch)
    exec_params = demo_launch._executor_parameters(loaded['mission'])
    assert exec_params['ros_plugins_timeout'] == 5000
    assert exec_params['recovery_timeout_s'] == 20.0
    assert 'recovery_timeout_s' not in exec_params.get('mission_double_keys', [])


def test_malformed_core_flight_defaults_are_rejected_regardless_of_default_type(tmp_path):
    orig = scenario.mission_resource
    try:
        _write_scenario(
            tmp_path,
            {
                'schema': 2,
                'name': 'bad_core',
                'vehicle': 'x500',
                'world': 'marker',
                'mission': {'package': 'reference_missions', 'name': 'waypoint'},
            },
        )

        scenario.mission_resource = lambda _pkg, _name: {
            'tree': 'Waypoint',
            'packages': [],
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
            'packages': [],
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
                'packages': [],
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
    default_result_timeout = scenario.mission_result_timeout_s(default_params, 1.0)
    default_verify_timeout = scenario.verify_mission_timeout_s(default_params, 1.0)
    assert default_result_timeout == 120.0 + 65.0 + scenario.MISSION_RESULT_BUFFER_S
    assert default_verify_timeout > (
        scenario.MISSION_READY_TIMEOUT_S
        + scenario.MISSION_DISCOVERY_TIMEOUT_S
        + default_result_timeout
        + scenario.MISSION_CANCEL_TIMEOUT_S
        + scenario.recovery_timeout_s(default_params)
    )

    custom_params = {'mission_timeout_s': 120.0, 'recovery_timeout_s': 180.0}
    custom_result_timeout = scenario.mission_result_timeout_s(custom_params, 1.0)
    custom_verify_timeout = scenario.verify_mission_timeout_s(custom_params, 1.0)
    assert custom_result_timeout == 120.0 + 180.0 + scenario.MISSION_RESULT_BUFFER_S
    assert custom_verify_timeout > (
        scenario.MISSION_READY_TIMEOUT_S
        + scenario.MISSION_DISCOVERY_TIMEOUT_S
        + custom_result_timeout
        + scenario.MISSION_CANCEL_TIMEOUT_S
        + scenario.recovery_timeout_s(custom_params)
    )

    # A wish for faster flight buys no time. Slow motion stretches both flight and recovery.
    for budget in (scenario.mission_result_timeout_s, scenario.verify_mission_timeout_s):
        assert budget(custom_params, 5.0) == budget(custom_params, 1.0)
        assert budget(custom_params, 0.25) - budget(custom_params, 1.0) >= 3 * (120.0 + 180.0)


def test_package_resources_resolve_without_sim_packages(tmp_path):
    world = {'package': 'training_worlds', 'name': 'yard'}
    rviz = {'package': 'training_views', 'name': 'front'}
    data = _variant(tmp_path, world=world, rviz_config=rviz)
    assert (data['world_package'], data['world']) == ('training_worlds', 'yard')
    assert data['rviz_config'] == rviz
    assert 'rviz_config' not in data['graphics']
    assert 'perception' not in data and data['nodes'] == []
    for name in scenario.WORLDS:
        stock = scenario.load_scenario(data['name'], world=name, root=tmp_path)
        assert stock['world'] == name
        assert stock['world_package'] == (None if name == 'default' else 'reference_sim')
    assert _variant(tmp_path, kind='none')['rviz_config'] == {'package': 'reference_bringup', 'name': 'mission'}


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


def test_nodes_allow_camera_free_and_per_camera_programs(tmp_path):
    node = {
        'package': 'observers',
        'executable': 'detect',
        'camera': 'camera',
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
    second = {'package': 'observers', 'executable': 'track'}
    data = _variant(tmp_path, nodes=[node, second])
    assert data['nodes'] == [node, second | {'parameters': {}}]
    assert 'perception' not in data
    # A program without camera: runs even on a vehicle without any camera.
    no_cam = _variant(tmp_path, kind='none', nodes=[second])
    assert no_cam['nodes'] == [second | {'parameters': {}}]
    with pytest.raises(ValueError, match='vehicle has no cameras'):
        _variant(tmp_path, kind='none', nodes=[node])


def test_perception_preflight_resolves_installed_executables():
    node = {'package': 'camera_tools', 'executable': 'camera_probe', 'parameters': {}}
    scenario.validate_perception_executables([node])
    for invalid in (node | {'package': 'missing_observer'}, node | {'executable': 'missing_node'}):
        with pytest.raises(ValueError, match='node executable unavailable'):
            scenario.validate_perception_executables([node, invalid])


@pytest.mark.parametrize(
    'package,executable',
    [
        ('px4_flight_adapter', 'flight_node'),
        ('mission_executor', 'mission_runner'),
        ('camera_tools', 'camera_frames'),
    ],
)
def test_perception_cannot_duplicate_critical_nodes(tmp_path, package, executable):
    with pytest.raises(ValueError, match='critical node'):
        _variant(tmp_path, nodes=[{'package': package, 'executable': executable}])


def test_custom_aruco_uses_same_evaluation_contract(tmp_path):
    node = {
        'package': 'aruco_perception',
        'executable': 'aruco_node',
        'camera': 'camera',
        'parameters': {'max_age_s': 0.3},
    }
    evaluation = {'ground_truth': True}
    nodes = [{'package': 'observers', 'executable': 'detect'}, node]
    data = _variant(tmp_path, nodes=nodes, evaluation=evaluation)
    aruco = scenario.aruco_node(data)
    assert aruco is not None and aruco['parameters']['target_id'] == data['marker']['id']
    assert data['nodes'][1]['parameters'] == {
        'dictionary': 'DICT_4X4_50',
        'target_id': 7,
        'marker_size_m': 0.5,
        'max_age_s': 0.3,
    }
    assert data['evaluation']['targets'] == ['reference_marker']
    with pytest.raises(ValueError, match='must include reference_marker'):
        _variant(tmp_path, nodes=nodes, evaluation=evaluation | {'targets': ['pad']})
    with pytest.raises(ValueError, match='must match marker'):
        _variant(tmp_path, nodes=[node | {'parameters': {'target_id': 8}}], evaluation=evaluation)
    with pytest.raises(ValueError, match='duplicate ArUco'):
        _variant(tmp_path, nodes=[node, node])


@pytest.mark.parametrize(
    'fields,match',
    [
        ({'nodes': 'invalid'}, 'nodes must be a list'),
        ({'nodes': [{}]}, 'package'),
        ({'nodes': [{'package': '../pkg', 'executable': 'node'}]}, 'package'),
        ({'nodes': [{'package': 'pkg', 'executable': '/bin/node'}]}, 'executable'),
        ({'nodes': [{'package': 'pkg', 'executable': 'node', 'parameters': []}]}, 'parameters'),
        ({'nodes': [{'package': 'pkg', 'executable': 'node', 'name': 'flight_node'}]}, 'unknown field'),
        ({'nodes': [{'package': 'pkg', 'executable': 'node', 'camera': 'front'}]}, 'unknown camera'),
        ({'nodes': [{'package': 'aruco_perception', 'executable': 'aruco_node'}]}, 'aruco_node requires a camera'),
        ({'nodes': [{'package': 'pad_perception', 'executable': 'box_node'}]}, 'box_node requires a camera'),
        ({'nodes': [{'package': 'pad_perception', 'executable': 'pad_node'}]}, 'pad_node requires a camera'),
        ({'perception': {'kind': 'aruco', 'target_id': True}}, 'perception'),
        ({'perception': {'kind': 'aruco', 'marker_size_m': False}}, 'perception'),
        ({'perception': {'kind': 'aruco', 'target_id': 50}}, 'perception'),
        ({'perception': {'kind': 'aruco', 'dictionary': []}}, 'perception'),
        ({'perception': {'kind': 'custom', 'nodes': []}}, 'cannot mix schema 2 and schema 3'),
        ({'perception': {'kind': 'none'}}, 'cannot mix schema 2 and schema 3'),
        ({'perception': {'package': 'p', 'executable': 'n'}}, 'cannot mix schema 2 and schema 3'),
        (
            {'perception': {'kind': 'aruco'}, 'nodes': [{'package': 'pkg', 'executable': 'node'}]},
            'cannot use both perception and nodes',
        ),
        ({'schema': 2, 'nodes': []}, 'cannot mix schema 2 and schema 3'),
        (
            {
                'schema': 2,
                'perception': {
                    'kind': 'custom',
                    'nodes': [{'package': 'pkg', 'executable': 'node', 'camera': 'camera'}],
                },
            },
            r'perception\.nodes\[0\]\.camera: unknown field',
        ),
    ],
)
def test_invalid_perception_and_nodes_configuration(tmp_path, fields, match):
    with pytest.raises(ValueError, match=match):
        _variant(tmp_path, **fields)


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
    with pytest.raises(ValueError, match='parameter'):
        _variant(tmp_path, nodes=[node])


def test_marker_and_observer_defaults_and_negative_control(tmp_path):
    config = {'marker': {}, 'perception': {'kind': 'aruco'}}
    data = _variant(tmp_path, evaluation={'ground_truth': True}, **config)
    assert data['marker'] == {
        'offset_enu_m': [0, 0, 0.001],
        'yaw_rad': 0.0,
        'id': 7,
        'dictionary': 'DICT_4X4_50',
        'size_m': 0.5,
        'required': True,
    }
    params = {'dictionary': 'DICT_4X4_50', 'target_id': 7, 'marker_size_m': 0.5}
    assert 'perception' not in data
    assert data['nodes'] == [
        {'package': 'aruco_perception', 'executable': 'aruco_node', 'camera': 'camera', 'parameters': params}
    ]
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


@pytest.mark.parametrize('kind', ['mono', 'none'])
def test_only_critical_processes_request_shutdown(tmp_path, monkeypatch, kind):
    launch_spec = importlib.util.spec_from_file_location(
        'demo_launch', ROOT / 'src/reference_missions/launch/demo.launch.py'
    )
    app = importlib.util.module_from_spec(launch_spec)
    launch_spec.loader.exec_module(app)
    critical = {'flight_node', 'mission_runner'}
    observers = []
    if kind == 'mono':
        critical.add('camera_frames')
        observers = [
            {'package': 'observers', 'executable': name, 'camera': 'camera', 'parameters': {'threshold': 0.4}}
            for name in ('detect', 'track')
        ]
    data = _variant(tmp_path, kind=kind, **({'nodes': observers} if observers else {}))
    for camera in data['vehicle']['cameras'].values():
        camera['extrinsics'] = {'translation': [0.0, 0.0, -0.1], 'rotation_xyzw': [0.0, 0.0, 0.0, 1.0]}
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
    monkeypatch.setattr(app, 'get_ros_node', Mock())
    context = LaunchContext()
    context.launch_configurations.update({'use_sim_time': 'false', 'landing_timeout_s': '150'})
    app._launch_nodes(context)
    hear = app.get_ros_node.return_value.create_subscription.call_args.args[2]
    hear(app.VehicleState(phase=app.VehicleState.PHASE_IDLE))
    shutdown_targets = []
    for call in app.OnProcessExit.call_args_list:
        try:
            for action in call.kwargs['on_exit']:
                action.execute(context)
        except RuntimeError:  # ends the launch with an error exit code
            shutdown_targets.append(call.kwargs['target_action'])
    assert set(shutdown_targets) == {nodes[name][0] for name in critical}
    view, kwargs = nodes['mission_view']
    assert view not in shutdown_targets and kwargs['respawn'] is True
    for observer in observers:
        node, kwargs = nodes[observer['executable']]
        assert node not in shutdown_targets
        assert kwargs['respawn'] is True and kwargs['respawn_delay'] == 2.0
        assert kwargs['parameters'] == [{'threshold': 0.4, 'use_sim_time': False, 'optical_frame': OPTICAL_FRAME}]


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
    data = _base_scenario(kind='none')
    data['verification'] = config
    _write_scenario(tmp_path, data)
    with pytest.raises(ValueError, match='verification'):
        scenario.load_scenario(data['name'], root=tmp_path)


def test_flight_verification_defaults_on_and_ground_scenarios_give_reason(tmp_path):
    data = _base_scenario(kind='none')
    _write_scenario(tmp_path, data)
    assert scenario.load_scenario(data['name'], root=tmp_path)['verification'] == {'expect_flight': True}
    data['verification'] = {'expect_flight': False, 'reason': 'ground-only diagnostic'}
    _write_scenario(tmp_path, data)
    assert yamlio.load_unique((tmp_path / f'{data["name"]}.yaml').read_text())['verification'] == data['verification']
    assert scenario.load_scenario(data['name'], root=tmp_path)['verification'] == data['verification']


def test_scenario_search_path_rejects_shadowing_across_distinct_directories(tmp_path, monkeypatch):
    platform = tmp_path / 'platform'
    project = tmp_path / 'project'
    platform.mkdir()
    project.mkdir()
    _write_scenario(platform, _base_scenario('none', 'shared'))
    _write_scenario(project, _base_scenario('none', 'custom'))
    monkeypatch.setenv('REFERENCE_SCENARIO_PATH', f'{platform}::{project}:{platform}/.')
    assert scenario.load_scenario('shared')['name'] == 'shared'
    assert scenario.load_scenario('custom')['name'] == 'custom'
    _write_scenario(project, _base_scenario('none', 'shared'))
    with pytest.raises(ValueError, match=r'Duplicate scenario name.*shared'):
        scenario.load_scenario('custom')
    assert scenario.load_scenario('shared', root=platform)['name'] == 'shared'


def _overlay(base, patch):
    for key, value in patch.items():
        if isinstance(value, dict) and isinstance(base.get(key), dict):
            _overlay(base[key], value)
        else:
            base[key] = value
    return base


NODE = {'package': 'observers', 'executable': 'detect'}
DISTRACTOR = {'id': 8, 'size_m': 0.3, 'offset_enu_m': [0, 1, 0.001]}


@pytest.mark.parametrize(
    'patch,message',
    [
        ({'wind': {'mean': 5}}, 'wind: unknown field'),
        ({'cameras': ['a']}, 'cameras: unknown field'),
        ({'spawn_pose': [0] * 6}, 'spawn_pose: unknown field (did you mean spawn_pose_enu?)'),
        ({'verificaton': {}}, 'verificaton: unknown field (did you mean verification?)'),
        ({'parameters': {}}, 'parameters: unknown field'),
        ({1: 2}, '1: unknown field'),
        ({'mission': {'paramters': {}}}, 'mission.paramters: unknown field (did you mean parameters?)'),
        ({'schema': True}, 'unsupported or mismatched scenario schema/name'),
        ({'camera': {'kind': 'none'}}, 'camera: comes from the vehicle now; remove it'),
        ({'marker': {'offset_enu': [3, 0, 0]}}, 'marker.offset_enu: unknown field (did you mean offset_enu_m?)'),
        ({'marker': {'required': True}}, 'marker.required: unknown field'),
        ({'distractors': [DISTRACTOR | {'yaw': 1}]}, 'distractors[0].yaw: unknown field (did you mean yaw_rad?)'),
        ({'launch': {'package': 'p', 'file': 'a.launch.py', 'args': 1}}, 'launch.args: unknown field'),
        ({'world': {'package': 'p', 'name': 'n', 'path': 'x'}}, 'world.path: unknown field'),
        ({'rviz_config': {'package': 'p', 'name': 'n', 'path': 'x'}}, 'rviz_config.path: unknown field'),
        ({'nodes': [NODE | {'params': {}}]}, 'nodes[0].params: unknown field'),
        ({'nodes': [NODE, NODE | {'x': 1}]}, 'nodes[1].x: unknown field'),
        ({'perception': {'kind': 'aruco', 'target': 7}}, 'perception.target: unknown field (did you mean target_id?)'),
        ({'verification': {'expect_flight': True, 'why': 'x'}}, 'verification.why: unknown field'),
        ({'evaluation': {'target': []}}, 'evaluation.target: unknown field (did you mean targets?)'),
        ({'graphics': {'resolution': '360p'}}, 'graphics.resolution: unknown field'),
    ],
)
def test_unknown_field_at_any_level_names_file_and_path(tmp_path, patch, message):
    data = _overlay(_base_scenario(kind='mono'), patch)
    path = _write_scenario(tmp_path, data)
    with pytest.raises(scenario.ScenarioError) as failure:
        scenario.load_scenario(data['name'], root=tmp_path)
    assert str(failure.value).startswith(f'{path}: {message}')
    assert '\n' not in str(failure.value)


@pytest.mark.parametrize('launch', ['demo', {}, {'package': 'reference_missions'}, {'package': 'p', 'file': 5}])
def test_malformed_launch_is_a_user_error(tmp_path, launch):
    with pytest.raises(scenario.ScenarioError, match='launch'):
        _variant(tmp_path, launch=launch)


@pytest.mark.parametrize(
    'fields',
    [
        {'vehicle': {'package': 'mine', 'name': 'hexa'}},
        {'mission': {'package': 'missing_missions', 'name': 'waypoint'}},
        {'graphics': {'profile': 'missing'}},
    ],
)
def test_other_user_mistakes_are_not_crashes(tmp_path, fields):
    with pytest.raises(scenario.ScenarioError):
        _variant(tmp_path, **fields)


def test_shipped_scenario_names_are_suggested():
    with pytest.raises(scenario.ScenarioError, match=r"'x500_dwon' \(did you mean x500_down\?\); available: .*x500"):
        scenario.load_scenario('x500_dwon')


def _run_cli(tmp_path, *args):
    env = os.environ | {'REFERENCE_SCENARIO_PATH': str(tmp_path)}
    command = [sys.executable, str(ROOT / 'tools/scenario.py'), *args]
    return subprocess.run(command, capture_output=True, text=True, env=env)


@pytest.mark.parametrize(
    'patch,message',
    [
        ({'vehicle': 'gz_x500'}, "vehicle: Unknown vehicle 'gz_x500' (did you mean x500?)"),
        ({'launch': {'package': 'missing_pkg', 'file': 'a.launch.py'}}, 'launch.package: package missing_pkg'),
        ({'launch': {'package': 'reference_missions', 'file': 'nope.launch.py'}}, "launch.file: file 'nope.launch.py'"),
        ({'nodes': [{'package': 'camera_tools', 'executable': 'nope'}]}, 'node executable unavailable'),
    ],
)
def test_command_line_reports_one_line_without_traceback(tmp_path, patch, message):
    data = _overlay(_base_scenario(kind='mono'), patch)
    path = _write_scenario(tmp_path, data)
    result = _run_cli(tmp_path, data['name'])
    assert result.returncode == 2 and result.stdout == ''
    assert result.stderr.startswith(f'{path}: {message}'), result.stderr
    assert result.stderr.count('\n') == 1, result.stderr


def test_command_line_reports_broken_yaml_in_one_line(tmp_path):
    (tmp_path / 'broken.yaml').write_text('schema: 2\nname: [broken\n')
    result = _run_cli(tmp_path, 'broken')
    assert result.returncode == 2 and result.stderr.count('\n') == 1, result.stderr
    assert 'broken.yaml: cannot read' in result.stderr


def test_bug_in_the_resolver_is_not_disguised_as_a_user_mistake(tmp_path, monkeypatch):
    def broken(_config):
        raise ValueError('internal bug')

    monkeypatch.setattr(scenario, 'resolve_verification', broken)
    with pytest.raises(ValueError, match=r'^internal bug$') as failure:
        _variant(tmp_path)
    assert not isinstance(failure.value, scenario.ScenarioError)


def _install_launch_package(prefix, content):
    (prefix / 'share/ament_index/resource_index/packages').mkdir(parents=True)
    (prefix / 'share/ament_index/resource_index/packages/own_bringup').write_text('')
    (prefix / 'share/own_bringup/launch').mkdir(parents=True)
    (prefix / 'share/own_bringup/launch/own.launch.py').write_text(content)


def test_launch_preflight_finds_and_parses_the_selected_file(tmp_path, monkeypatch):
    _install_launch_package(tmp_path, 'def generate_launch_description(:\n')
    monkeypatch.setenv('AMENT_PREFIX_PATH', f'{tmp_path}{os.pathsep}{os.environ["AMENT_PREFIX_PATH"]}')
    scenario.validate_launch({'package': 'reference_missions', 'file': 'demo.launch.py'})
    with pytest.raises(scenario.ScenarioError, match=r'^launch\.file: .*own\.launch\.py'):
        scenario.validate_launch({'package': 'own_bringup', 'file': 'own.launch.py'})


@pytest.mark.parametrize(
    'content,reason',
    [
        ('import missing_module\n', "No module named 'missing_module'"),
        ('undefined\n', "name 'undefined' is not defined"),
    ],
)
def test_launch_file_that_fails_to_load_is_a_user_error(tmp_path, monkeypatch, content, reason):
    _install_launch_package(tmp_path, content)
    monkeypatch.setenv('AMENT_PREFIX_PATH', f'{tmp_path}{os.pathsep}{os.environ["AMENT_PREFIX_PATH"]}')
    with pytest.raises(scenario.ScenarioError, match=r'^launch\.file: own\.launch\.py: ') as failure:
        scenario.validate_launch({'package': 'own_bringup', 'file': 'own.launch.py'})
    assert reason in str(failure.value)


def _declared_recovery(monkeypatch, **parameters):
    declared = {'takeoff_m': 2.0, 'mission_timeout_s': 60.0, 'recovery_timeout_s': 65.0} | parameters
    definition = {'tree': 'Hover', 'packages': [], 'parameters': declared}
    monkeypatch.setattr(scenario, 'mission_resource', lambda _package, _name: copy.deepcopy(definition))


def _recovery(tmp_path, value, **fields):
    mission = {'name': 'hover', 'parameters': {'recovery_timeout_s': value}}
    return _variant(tmp_path, mission=mission, **fields)


@pytest.mark.parametrize('key, port', [('tolerance_m', 'tolerance'), ('timeout_s', 'timeout')])
def test_a_limit_that_every_goal_now_has_itself_is_refused(tmp_path, monkeypatch, key, port):
    _declared_recovery(monkeypatch, **{key: 90.0})
    for parameters in ({key: 80.0}, {}):
        with pytest.raises(scenario.ScenarioError, match=f'parameter {key} no longer .* port {port} '):
            _variant(tmp_path, mission={'name': 'hover', 'parameters': parameters})


@pytest.mark.parametrize(
    'parameters,max_rtf,minimum',
    [
        ({}, 1.0, 12),  # 5 + (1 start + 2 m / 0.7 + 1 touchdown + 2 disarm) = 11.86
        ({}, 0.25, 12),
        ({}, 5.0, 12),
        ({'takeoff_m': 12.0}, 1.0, 25),  # 5 + (1 + 10 / 0.7 + 2 / 1.5 + 1 + 2) = 24.62
        ({'waypoint_enu_m': [0.0, 0.0, 5.0]}, 1.0, 17),
        ({'route_waypoint_enu_m': [0.0, 0.0, 4.0]}, 1.0, 15),
    ],
)
def test_recovery_timeout_must_leave_time_to_land(tmp_path, monkeypatch, parameters, max_rtf, minimum):
    _declared_recovery(monkeypatch, **parameters)
    assert _recovery(tmp_path, minimum, max_rtf=max_rtf)['mission']['parameters']['recovery_timeout_s'] == minimum
    with pytest.raises(scenario.ScenarioError) as failure:
        _recovery(tmp_path, minimum - 1, max_rtf=max_rtf)
    assert f'mission.parameters.recovery_timeout_s: {minimum - 1} s is too short to land' in str(failure.value)
    assert f'use at least {minimum} s' in str(failure.value)


def test_a_vehicle_that_descends_slowly_needs_more_time_to_land(tmp_path, monkeypatch):
    _declared_recovery(monkeypatch, takeoff_m=12.0)
    x500 = scenario.load_vehicle('x500_down')
    slow = x500 | {'limits': x500['limits'] | {'descent_speed_m_s': 0.5}}
    monkeypatch.setattr(scenario, 'load_vehicle', lambda *_a, **_kw: slow)
    _recovery(tmp_path, 33)  # 5 + (1 + 12 / 0.5 + 1 + 2)
    with pytest.raises(scenario.ScenarioError, match='32 s is too short to land from 12 m'):
        _recovery(tmp_path, 32)


def test_short_recovery_timeout_in_the_mission_file_names_that_file(tmp_path, monkeypatch):
    _declared_recovery(monkeypatch, recovery_timeout_s=5.0)
    with pytest.raises(scenario.ScenarioError, match=r'reference_missions/config/hover\.yaml: parameters\.recovery'):
        _variant(tmp_path, mission={'name': 'hover'})


def test_marker_placement_and_presence_requests(tmp_path):
    external = {'world': {'package': 'training', 'name': 'yard'}}
    unplaced = _variant(tmp_path, **external)['marker']
    assert unplaced == {'dictionary': 'DICT_4X4_50', 'id': 7, 'size_m': 0.5}
    named = _variant(tmp_path, **external, marker={'id': 3})['marker']
    assert named['required'] and 'offset_enu_m' not in named and 'yaw_rad' not in named
    placed = _variant(tmp_path, **external, marker={'offset_enu_m': [1, 0, 0]})['marker']
    assert placed['offset_enu_m'] == [1, 0, 0] and placed['required']
    for world in ('default', 'aruco', 'marker', 'benchmark_yard'):
        assert _variant(tmp_path, world=world, marker={'id': 3})['marker']['required']
    fixture = _variant(tmp_path, world='default')['marker']
    assert fixture['offset_enu_m'] == [0, 0, 0.001] and 'required' not in fixture


@pytest.mark.parametrize(
    'content,message',
    [
        ('VALUE = 1\n', 'own.launch.py has no generate_launch_description\\(\\) function'),
        ('generate_launch_description = 5\n', 'own.launch.py has no generate_launch_description\\(\\) function'),
    ],
)
def test_launch_file_without_an_entry_point_is_refused(tmp_path, monkeypatch, content, message):
    _install_launch_package(tmp_path, content)
    monkeypatch.setenv('AMENT_PREFIX_PATH', f'{tmp_path}{os.pathsep}{os.environ["AMENT_PREFIX_PATH"]}')
    with pytest.raises(scenario.ScenarioError, match=rf'^launch\.file: {message}'):
        scenario.validate_launch({'package': 'own_bringup', 'file': 'own.launch.py'})


def test_loading_a_launch_file_keeps_stdout_for_the_resolved_scenario(tmp_path, monkeypatch, capsys):
    _install_launch_package(tmp_path, "print('loading')\ndef generate_launch_description():\n    pass\n")
    monkeypatch.setenv('AMENT_PREFIX_PATH', f'{tmp_path}{os.pathsep}{os.environ["AMENT_PREFIX_PATH"]}')
    scenario.validate_launch({'package': 'own_bringup', 'file': 'own.launch.py'})
    output = capsys.readouterr()
    assert output.out == '' and output.err == 'loading\n'


def test_default_recovery_timeout_is_checked_like_a_written_one(tmp_path, monkeypatch):
    definition = {'tree': 'Hover', 'packages': [], 'parameters': {'takeoff_m': 20.0, 'mission_timeout_s': 60.0}}
    monkeypatch.setattr(scenario, 'mission_resource', lambda _package, _name: copy.deepcopy(definition))
    assert _variant(tmp_path, mission={'name': 'hover'}, max_rtf=0.25)
    monkeypatch.setattr(scenario, 'DEFAULT_RECOVERY_TIMEOUT_S', 20)
    with pytest.raises(scenario.ScenarioError) as failure:
        _variant(tmp_path, mission={'name': 'hover'}, max_rtf=5.0)
    message = 'reference_missions/config/hover.yaml: parameters.recovery_timeout_s: the default 20 s is too short'
    assert message in str(failure.value)


@pytest.mark.parametrize(
    'fields,path',
    [
        ({'mission': {'package': '_foo', 'name': 'waypoint'}}, 'mission.package'),
        ({'nodes': [NODE | {'package': '_foo'}]}, 'nodes[0].package'),
        ({'nodes': [NODE | {'package': 'x'}]}, 'nodes[0].package'),
        ({'launch': {'package': '_foo', 'file': 'a.launch.py'}}, 'launch.package'),
        ({'world': {'package': '_foo', 'name': 'yard'}}, 'world.package'),
        ({'rviz_config': {'package': 'caf\u00e9', 'name': 'camera'}}, 'rviz_config.package'),
    ],
)
def test_package_name_ros_rejects_names_its_field(tmp_path, fields, path):
    data = _base_scenario(kind='mono') | fields
    file = _write_scenario(tmp_path, data)
    result = _run_cli(tmp_path, data['name'])
    assert result.returncode == 2 and result.stderr.count('\n') == 1, result.stderr
    assert result.stderr.startswith(f'{file}: {path}: not a valid ROS package name'), result.stderr


def test_unknown_field_in_a_mission_resource(tmp_path, monkeypatch):
    (tmp_path / 'share/ament_index/resource_index/packages').mkdir(parents=True)
    (tmp_path / 'share/ament_index/resource_index/packages/own_missions').write_text('')
    (tmp_path / 'share/own_missions/config').mkdir(parents=True)
    (tmp_path / 'share/own_missions/config/own.yaml').write_text(
        'tree: Own\npackges: [shared_search]\nparameters: {mission_timeout_s: 60.0}\n'
    )
    monkeypatch.setenv('AMENT_PREFIX_PATH', f'{tmp_path}{os.pathsep}{os.environ["AMENT_PREFIX_PATH"]}')
    with pytest.raises(scenario.ScenarioError) as failure:
        _variant(tmp_path, mission={'package': 'own_missions', 'name': 'own'})
    assert 'own_missions/config/own.yaml: packges: unknown field (did you mean packages?)' in str(failure.value)


def _install_mission(prefix, monkeypatch, extra='', tree='<AlwaysSuccess/>'):
    """An own_missions package with the mission `own`, installed the way colcon does it."""
    share = prefix / 'share/own_missions'
    for directory in (prefix / 'share/ament_index/resource_index/packages', share / 'config', share / 'trees'):
        directory.mkdir(parents=True)
    (prefix / 'share/ament_index/resource_index/packages/own_missions').write_text('')
    (share / 'config/own.yaml').write_text(f'tree: Own\n{extra}parameters: {{hold_s: 1.0, mission_timeout_s: 60.0}}\n')
    (share / 'trees/own.xml').write_text(
        f'<root BTCPP_format="4">\n<BehaviorTree ID="Own">\n{tree}\n</BehaviorTree>\n</root>\n'
    )
    monkeypatch.setenv('AMENT_PREFIX_PATH', f'{prefix}{os.pathsep}{os.environ["AMENT_PREFIX_PATH"]}')
    return _base_scenario() | {'mission': {'package': 'own_missions', 'name': 'own'}}


@pytest.mark.parametrize(
    'extra,message',
    [
        ('plugins: [own_missions/plugins]\n', 'plugins: remove it'),
        ('packages: shared_search\n', 'packages: must be a list'),
        ('packages: [../shared]\n', 'packages: not a valid ROS package name'),
    ],
)
def test_packages_of_a_mission_are_names(tmp_path, monkeypatch, extra, message):
    data = _install_mission(tmp_path, monkeypatch, extra)
    with pytest.raises(scenario.ScenarioError, match=rf'own_missions/config/own\.yaml: {message}'):
        _variant(tmp_path, mission=data['mission'])


@pytest.mark.parametrize(
    'extra,tree,message',
    [
        ('', '<Wait seconds="{hold_s}"/>', None),
        ('packages: [downstream_example]\n', '<Airborne topic_name="/flight/state"/>', None),
        (
            '',
            '<Airborne topic_name="/flight/state"/>',
            'own_missions/trees/own.xml:3: node Airborne is in no package of this mission; downstream_example has it',
        ),
        ('packages: [shared_search]\n', '<AlwaysSuccess/>', 'package shared_search is not installed'),
        ('', '<Wait seconds="{hold}"/>', 'own_missions/trees/own.xml:3: {hold} is never set'),
    ],
)
def test_mission_is_checked_before_the_simulator_starts(tmp_path, monkeypatch, extra, tree, message):
    data = _install_mission(tmp_path, monkeypatch, extra, tree)
    file = _write_scenario(tmp_path, data)
    result = _run_cli(tmp_path, data['name'])
    if message is None:
        assert result.returncode == 0 and json.loads(result.stdout)['mission']['tree'] == 'Own', result.stderr
    else:
        assert result.returncode == 2 and result.stdout == ''
        assert result.stderr.startswith(f'{file}: own_missions/config/own.yaml: the mission cannot fly\n{message}'), (
            result.stderr
        )


@pytest.mark.parametrize(('height', 'limit'), [(0.5, 'min_takeoff_height_m is 1 m'), (25, 'max_height_m is 20 m')])
def test_takeoff_height_is_checked_before_startup(tmp_path, height, limit):
    data = _base_scenario()
    data['mission']['parameters']['takeoff_m'] = height
    file = _write_scenario(tmp_path, data)
    result = _run_cli(tmp_path, data['name'])
    assert result.returncode == 2, result.stderr
    assert str(file) in result.stderr and 'waypoint.xml:6' in result.stderr
    assert f'Takeoff height {height:g} m' in result.stderr and limit in result.stderr


def test_only_fixed_takeoff_heights_are_refused(tmp_path, monkeypatch):
    data = _install_mission(tmp_path, monkeypatch, tree='<Takeoff height="0.5"/>')
    _write_scenario(tmp_path, data)
    result = _run_cli(tmp_path, data['name'])
    assert result.returncode == 2 and 'own_missions/trees/own.xml:3: Takeoff height 0.5 m' in result.stderr

    # The initial parameter is too low, but the tree changes it before takeoff.
    data['mission']['parameters'] = {'hold_s': 0.5}
    _write_scenario(tmp_path, data)
    tree = tmp_path / 'share/own_missions/trees/own.xml'
    tree.write_text(
        tree.read_text().replace(
            '<Takeoff height="0.5"/>', '<Sequence><Script code="hold_s = 2.0"/><Takeoff height="{hold_s}"/></Sequence>'
        )
    )
    result = _run_cli(tmp_path, data['name'])
    assert result.returncode == 0, result.stderr


def test_mission_check_that_hangs_does_not_block_startup(tmp_path, monkeypatch):
    data = _variant(tmp_path, mission=_install_mission(tmp_path, monkeypatch)['mission'])

    def hang(command, timeout=None, **_):
        assert timeout, 'would wait for ever'
        raise subprocess.TimeoutExpired(command, timeout)

    monkeypatch.setattr(scenario.subprocess, 'run', hang)
    with pytest.raises(scenario.ScenarioError, match=r'own_missions/config/own\.yaml: the check .* did not end'):
        scenario.validate_mission(data['mission'], data['vehicle'])


@pytest.mark.parametrize(
    'content,message',
    [
        (
            'schema: 1\nname: odd\ncamera_resolution: stock\nshadow: true\n',
            'profiles/odd.yaml: shadow: unknown field (did you mean shadows?)',
        ),
        ('- schema: 1\n', 'invalid graphics profile'),
        ('schema: true\nname: odd\n', 'invalid graphics profile'),
    ],
)
def test_broken_graphics_profile_is_a_user_error(tmp_path, monkeypatch, content, message):
    (tmp_path / 'profiles').mkdir()
    (tmp_path / 'profiles/odd.yaml').write_text(content)
    monkeypatch.setattr(scenario, '__file__', str(tmp_path / 'tools/scenario.py'))
    monkeypatch.setenv('REFERENCE_SCENARIO_PATH', str(ROOT / 'scenarios'))  # for the vehicle
    with pytest.raises(scenario.ScenarioError) as failure:
        _variant(tmp_path, graphics={'profile': 'odd'})
    assert message in str(failure.value)


def test_overridden_world_is_still_checked(tmp_path):
    data = _base_scenario() | {'world': {'package': 'training', 'name': 'yard', 'path': 'x'}}
    _write_scenario(tmp_path, data)
    with pytest.raises(scenario.ScenarioError, match=r'world\.path: unknown field'):
        scenario.load_scenario(data['name'], world='marker', root=tmp_path)


def test_critical_exit_message_names_restart_command():
    launch_spec = importlib.util.spec_from_file_location(
        'demo_launch', ROOT / 'src/reference_missions/launch/demo.launch.py'
    )
    app = importlib.util.module_from_spec(launch_spec)
    launch_spec.loader.exec_module(app)
    context = LaunchContext()
    ending = object.__new__(app._Ending)
    with pytest.raises(RuntimeError, match=r'mission_runner has exited.*tools/demo restart-core'):
        ending.at_once(context, 'mission_runner')


@pytest.mark.parametrize(
    'plan,field',
    [
        ({'kind': 'drop', 'evry': 5}, 'evry: unknown field'),
        ({'kind': 'drpo'}, 'kind'),
        ({'kind': 'drop', 'share': 0.5, 'every': 5}, 'every'),
        ({'kind': 'drop', 'every': True}, 'every'),
        ({'kind': 'drop', 'every': 3, 'burst': 4}, 'burst'),
        ({'kind': 'drop', 'share': 1.1}, 'share'),
        ({'kind': 'drop', 'between_s': [2, 1]}, 'between_s'),
        ({'kind': 'drift', 'x_m_s': float('nan')}, 'x_m_s'),
        ({'kind': 'offset'}, 'x_m'),
    ],
)
def test_detection_error_plan_must_make_sense(tmp_path, plan, field):
    with pytest.raises(scenario.ScenarioError, match=f'detection_errors[.]{field}'):
        _variant(tmp_path, target_map={'detections': '/perception/aruco/optical'}, detection_errors=plan)


def test_only_an_explicit_plan_routes_the_map_through_the_simulator_relay(tmp_path, monkeypatch, capsys):
    spec = importlib.util.spec_from_file_location('demo_launch', ROOT / 'src/reference_missions/launch/demo.launch.py')
    app = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(app)
    monkeypatch.setattr(app, 'get_ros_node', Mock())
    monkeypatch.setattr(app, 'Node', Mock(wraps=app.Node))
    relay = Mock()
    monkeypatch.setattr(app, 'ExecuteProcess', relay, raising=False)

    def launch(data, sim=True):
        data['vehicle']['cameras']['camera']['extrinsics'] = {'translation': [0.0, 0.0, -0.1]}
        monkeypatch.setattr(app, 'Path', lambda _: Mock(**{'read_text.return_value': json.dumps(data)}))
        context = LaunchContext()
        context.launch_configurations['use_sim_time'] = 'true' if sim else 'false'
        for action in app.generate_launch_description().entities:
            action.execute(context)
        started = [call.kwargs for call in app.Node.call_args_list if call.kwargs['executable'] == 'target_map']
        call = started[-1]
        return json.loads(call['parameters'][0]['settings'])['detections']

    source = {'detections': '/other/observer'}
    clean = _variant(tmp_path, target_map=source)
    assert 'detection_errors' not in clean
    assert launch(clean, sim=False) == launch(clean) == source['detections']
    relay.assert_not_called()
    data = _variant(tmp_path, target_map=source, detection_errors={'kind': 'drop', 'every': 10})
    assert 'WARNING' in capsys.readouterr().err
    with pytest.raises(ValueError, match='use_sim_time'):
        launch(data, sim=False)
    relay.assert_not_called()
    output = launch(data)
    relay.assert_called_once()
    assert output != source['detections']
    cmd = relay.call_args.kwargs['cmd']
    assert source['detections'] in cmd and output in cmd


def _turned(rotation, vector):
    x, y, z, w = rotation
    q = np.array([x, y, z])
    return vector + 2 * np.cross(q, np.cross(q, vector) + w * np.asarray(vector))


def test_a_drone_gets_its_camera_place_from_the_vehicle_file_and_no_simulator_clock():
    data = scenario.load_scenario('x500_down')
    with pytest.raises(scenario.ScenarioError, match=r'x500_down does not say where its camera camera sits.*mount'):
        scenario.on_drone(copy.deepcopy(data))
    camera = data['vehicle']['cameras']['camera']
    camera['mount'] = {'position_m': [0.1, 0, -0.05], 'rpy_deg': [0, 90, 0]}
    record = scenario.on_drone(data)
    assert record['use_sim_time'] is False and record['max_rtf'] == 1.0
    pose = record['vehicle']['cameras']['camera']['extrinsics']
    assert pose['translation'] == [0.1, 0.0, -0.05]
    # It looks down, and the top of the image points forward.
    assert _turned(pose['rotation_xyzw'], [0, 0, 1]) == pytest.approx([0, 0, -1], abs=1e-9)
    assert _turned(pose['rotation_xyzw'], [0, -1, 0]) == pytest.approx([1, 0, 0], abs=1e-9)
    data['detection_errors'] = {}
    with pytest.raises(scenario.ScenarioError, match='detection_errors'):
        scenario.on_drone(data)


def test_translation_trap_old_scenario_omitted_target_map_detections(tmp_path, capsys):
    old = _base_scenario(kind='mono') | {'schema': 2, 'perception': {'kind': 'aruco'}, 'target_map': {}}
    _write_scenario(tmp_path, old)
    resolved = scenario.load_scenario(old['name'], root=tmp_path)
    assert resolved['schema'] == 3
    assert resolved['target_map']['detections'] == '/perception/aruco/optical'
    assert 'schema 2' in capsys.readouterr().err

    # A bare `target_map:` (None) in schema 2 also translates cleanly with default detections.
    bare = _base_scenario(kind='mono') | {'schema': 2, 'perception': {'kind': 'aruco'}, 'target_map': None}
    _write_scenario(tmp_path, bare)
    resolved_bare = scenario.load_scenario(bare['name'], root=tmp_path)
    assert resolved_bare['target_map']['detections'] == '/perception/aruco/optical'

    new_missing = _base_scenario(kind='mono') | {'schema': 3, 'perception': {'kind': 'aruco'}, 'target_map': {}}
    _write_scenario(tmp_path, new_missing)
    with pytest.raises(scenario.ScenarioError, match=r'target_map\.detections'):
        scenario.load_scenario(new_missing['name'], root=tmp_path)


def test_translation_trap_old_custom_nodes_without_camera_named_camera(tmp_path, monkeypatch, capsys):
    (tmp_path / 'scenarios').mkdir()
    (tmp_path / 'vehicles').mkdir()
    (tmp_path / 'vehicles/front_only.yaml').write_text(
        yaml.safe_dump(
            {
                'schema': 2,
                'name': 'front_only',
                'based_on': 'x500',
                'simulation': {'model': 'x500_mono_cam', 'cameras': {'front': 'camera'}},
                'cameras': {'front': {}},
            }
        )
    )
    monkeypatch.setenv('REFERENCE_SCENARIO_PATH', str(tmp_path / 'scenarios'))
    old = _base_scenario(kind='mono') | {
        'schema': 2,
        'vehicle': 'front_only',
        'perception': {'kind': 'custom', 'nodes': [{'package': 'observers', 'executable': 'watch'}]},
    }
    _write_scenario(tmp_path / 'scenarios', old)
    resolved = scenario.load_scenario(old['name'], root=tmp_path / 'scenarios')
    assert resolved['nodes'] == [{'package': 'observers', 'executable': 'watch', 'parameters': {}}]
    assert 'camera' not in resolved['nodes'][0]
    assert 'schema 2' in capsys.readouterr().err

    with_cam = old | {'vehicle': 'x500_down'}
    _write_scenario(tmp_path / 'scenarios', with_cam)
    resolved_cam = scenario.load_scenario(with_cam['name'], root=tmp_path / 'scenarios')
    assert resolved_cam['nodes'][0]['camera'] == 'camera'

    # Old custom box_node/pad_node on a vehicle without `camera` says so in schema 2 terms.
    for exe in ('box_node', 'pad_node'):
        old_det = old | {'perception': {'kind': 'custom', 'nodes': [{'package': 'pad_perception', 'executable': exe}]}}
        _write_scenario(tmp_path / 'scenarios', old_det)
        with pytest.raises(scenario.ScenarioError, match=f'perception: {exe}.*no camera called camera'):
            scenario.load_scenario(old_det['name'], root=tmp_path / 'scenarios')


def test_translation_trap_aruco_identity_preserved_across_old_and_new(tmp_path):
    old_aruco = _base_scenario(kind='mono') | {'schema': 2, 'perception': {'kind': 'aruco'}}
    new_aruco = _base_scenario(kind='mono') | {'schema': 3, 'perception': {'kind': 'aruco'}}
    new_nodes = _base_scenario(kind='mono') | {
        'schema': 3,
        'nodes': [{'package': 'aruco_perception', 'executable': 'aruco_node', 'camera': 'camera'}],
    }
    for data in (old_aruco, new_aruco, new_nodes):
        _write_scenario(tmp_path, data)
        resolved = scenario.load_scenario(data['name'], root=tmp_path)
        assert 'perception' not in resolved
        aruco = scenario.aruco_node(resolved)
        assert aruco is not None and aruco['camera'] == 'camera'
        assert aruco['parameters']['target_id'] == 7
        assert aruco['parameters']['dictionary'] == 'DICT_4X4_50'


def test_pad_node_uses_one_row_per_pad_and_checks_camera_match(tmp_path, monkeypatch):
    (tmp_path / 'scenarios').mkdir()
    (tmp_path / 'vehicles').mkdir()
    (tmp_path / 'vehicles/two_cams.yaml').write_text(
        yaml.safe_dump(
            {
                'schema': 2,
                'name': 'two_cams',
                'based_on': 'x500',
                'simulation': {'model': 'x500_mono_cam_down', 'cameras': {'camera': 'camera', 'front': 'front'}},
                'cameras': {'camera': {}, 'front': {}},
            }
        )
    )
    monkeypatch.setenv('REFERENCE_SCENARIO_PATH', f'{tmp_path / "scenarios"}:{ROOT / "scenarios"}')
    good_pads = [
        {'class': 'ref_pad_base', 'file': 'ref_pad_base.svg', 'size_m': [1.5, 1.0]},
        {'class': 'ref_pad_target', 'file': 'ref_pad_target.svg', 'size_m': [1.0, 1.0]},
    ]
    data = _base_scenario(kind='mono') | {
        'vehicle': 'two_cams',
        'nodes': [
            {
                'package': 'pad_perception',
                'executable': 'box_node',
                'camera': 'camera',
                'parameters': {'model': '/m.onnx'},
            },
            {
                'package': 'pad_perception',
                'executable': 'pad_node',
                'camera': 'camera',
                'parameters': {'pads': good_pads},
            },
        ],
    }
    _write_scenario(tmp_path / 'scenarios', data)
    resolved = scenario.load_scenario(data['name'])
    assert resolved['nodes'][1]['parameters']['pads'] == good_pads

    # Box and pad nodes sharing a boxes_topic must read the same camera.
    mismatched = copy.deepcopy(data)
    mismatched['nodes'][1]['camera'] = 'front'
    _write_scenario(tmp_path / 'scenarios', mismatched)
    with pytest.raises(scenario.ScenarioError, match='must use the same camera'):
        scenario.load_scenario(mismatched['name'])

    # Two box_nodes on different cameras sharing one boxes_topic are also refused.
    two_boxes = copy.deepcopy(data)
    two_boxes['nodes'].insert(
        1,
        {'package': 'pad_perception', 'executable': 'box_node', 'camera': 'front', 'parameters': {'model': '/m.onnx'}},
    )
    _write_scenario(tmp_path / 'scenarios', two_boxes)
    with pytest.raises(scenario.ScenarioError, match=r'box_node instances on .* must use the same camera'):
        scenario.load_scenario(two_boxes['name'])

    # Old four-list form and invalid pads rows are refused.
    for bad_params, match in (
        ({'classes': ['a'], 'drawings': ['ref_pad_base.svg'], 'widths_m': [1.5], 'heights_m': [1.0]}, 'use pads:'),
        ({}, 'parameters.pads: missing'),
        ({'pads': []}, 'non-empty list'),
        ({'pads': [good_pads[0], good_pads[0]]}, 'duplicate class'),
        ({'pads': [{'class': 'a', 'file': 'missing.svg', 'size_m': [1.0, 1.0]}]}, 'missing.svg'),
        ({'pads': [{'class': 'a', 'file': 'ref_pad_base.svg', 'size_m': [1.0, 0.0]}]}, 'size_m'),
    ):
        bad = _base_scenario(kind='mono') | {
            'nodes': [
                {'package': 'pad_perception', 'executable': 'pad_node', 'camera': 'camera', 'parameters': bad_params}
            ]
        }
        _write_scenario(tmp_path / 'scenarios', bad)
        with pytest.raises(scenario.ScenarioError, match=match):
            scenario.load_scenario(bad['name'])


def test_v021_scenario_fixtures_translate_cleanly(monkeypatch, capsys):
    monkeypatch.setenv(
        'REFERENCE_SCENARIO_PATH',
        f'{ROOT / "scenarios"}:{ROOT / "tests/platform/fixtures/v021/scenarios"}',
    )
    old = scenario.load_scenario('target_map_old')
    warnings = [line for line in capsys.readouterr().err.splitlines() if 'WARNING:' in line]
    assert warnings and any('scenario schema 2' in line for line in warnings)
    monkeypatch.delenv('REFERENCE_SCENARIO_PATH')
    new = scenario.load_scenario('target_map')
    assert capsys.readouterr().err == ''
    assert (old | {'name': 'target_map'}) == new


def test_non_default_camera_without_depth_still_remaps_depth_topics(tmp_path, monkeypatch):
    launch_spec = importlib.util.spec_from_file_location(
        'demo_launch', ROOT / 'src/reference_missions/launch/demo.launch.py'
    )
    app = importlib.util.module_from_spec(launch_spec)
    launch_spec.loader.exec_module(app)
    data = _variant(tmp_path, kind='depth')
    data['vehicle']['cameras']['front'] = {
        'expected_frame': 'front_optical_frame',
        'image_topic': '/front/image_raw',
        'info_topic': '/front/camera_info',
        'extrinsics': {'translation': [0.1, 0.0, 0.0], 'rotation_xyzw': [0.0, 0.0, 0.0, 1.0]},
    }
    data['vehicle']['cameras']['camera']['extrinsics'] = {
        'translation': [0.0, 0.0, -0.1],
        'rotation_xyzw': [0.0, 0.0, 0.0, 1.0],
    }
    data['nodes'] = [{'package': 'observers', 'executable': 'detect', 'camera': 'front', 'parameters': {}}]
    scenario_file = tmp_path / 'scenario.json'
    scenario_file.write_text(json.dumps(data))
    monkeypatch.setattr(app, 'Path', lambda _: scenario_file)
    recorded = {}
    real_node = app.Node

    def record_node(**kwargs):
        recorded[kwargs['executable']] = kwargs
        return real_node(**kwargs)

    monkeypatch.setattr(app, 'Node', record_node)
    monkeypatch.setattr(app, 'get_ros_node', Mock())
    context = LaunchContext()
    context.launch_configurations.update({'use_sim_time': 'false', 'landing_timeout_s': '150'})
    app._launch_nodes(context)
    assert dict(recorded['detect']['remappings']) == {
        CAMERA_IMAGE_TOPIC: '/front/image_raw',
        CAMERA_INFO_TOPIC: '/front/camera_info',
        DEPTH_IMAGE_TOPIC: '/front/depth/image_raw',
        DEPTH_INFO_TOPIC: '/front/depth/camera_info',
    }


def test_example_workspace_readme_marker_count_snippet_pastes_into_pad_visit(tmp_path, monkeypatch):
    readme = (ROOT / 'example_workspace/README.md').read_text()
    marker = 'in `scenarios/pad_visit.yaml`, add under `nodes:`, beside `front_camera`:'
    after = readme.split(marker, 1)[1]
    snippet = after.split('```yaml\n', 1)[1].split('\n```', 1)[0]
    original = (ROOT / 'example_workspace/scenarios/pad_visit.yaml').read_text()
    anchor = '    executable: front_camera\n'
    assert anchor in original
    pasted = original.replace(anchor, anchor + snippet + '\n', 1)
    # Parse pasted YAML directly first (verifies README indentation), then swap mission to a shipped one for load.
    parsed = yamlio.load_unique(pasted)
    parsed['mission'] = {'package': 'reference_missions', 'name': 'hover'}
    (tmp_path / 'scenarios').mkdir()
    (tmp_path / 'vehicles').symlink_to(ROOT / 'example_workspace/vehicles')
    (tmp_path / 'scenarios/pad_visit.yaml').write_text(yaml.safe_dump(parsed))
    monkeypatch.setenv('REFERENCE_SCENARIO_PATH', f'{tmp_path / "scenarios"}:{ROOT / "scenarios"}')
    loaded = scenario.load_scenario('pad_visit')
    assert [n['executable'] for n in loaded['nodes']] == ['aruco_node', 'front_camera', 'marker_count']
