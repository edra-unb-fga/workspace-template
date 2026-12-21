import json
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch_ros.actions import Node

from launch import LaunchDescription


def generate_launch_description():
    rviz = json.loads(Path('/run/reference/scenario.json').read_text())['rviz_config']
    config = Path(get_package_share_directory(rviz['package'])) / 'config' / f'{rviz["name"]}.rviz'
    return LaunchDescription(
        [Node(package='rviz2', executable='rviz2', arguments=['-d', str(config)], parameters=[{'use_sim_time': True}])]
    )
