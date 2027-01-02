"""RViz with the view of the running scenario, or with the default view where there is no run record."""

import json
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from launch import LaunchDescription

DEFAULT_VIEW = {'package': 'reference_bringup', 'name': 'mission'}


def _rviz(context):
    record = LaunchConfiguration('run_record').perform(context)
    view = json.loads(Path(record).read_text())['rviz_config'] if record != 'none' else DEFAULT_VIEW
    config = Path(get_package_share_directory(view['package'])) / 'config' / f'{view["name"]}.rviz'
    simulated = LaunchConfiguration('use_sim_time').perform(context) == 'true'
    return [
        Node(
            package='rviz2', executable='rviz2', arguments=['-d', str(config)], parameters=[{'use_sim_time': simulated}]
        )
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                'use_sim_time',
                default_value='true',
                choices=['true', 'false'],
                description='false for a real drone, or a recording played without --clock',
            ),
            DeclareLaunchArgument(
                'run_record',
                default_value='/run/reference/scenario.json',
                description='The scenario that runs here, which names the view. none: the default view',
            ),
            OpaqueFunction(function=_rviz),
        ]
    )
