#!/usr/bin/env python3
"""Bridge the vehicle's cameras from Gazebo to their fixed ROS names."""

import argparse
import json
import os
import subprocess
import time
from pathlib import Path

import yaml

CAMERA_INFO_PUBLISHER_QUEUE = 128


def bridge_config(cameras):
    entries = []
    for camera in cameras.values():
        for field, gz_topic in camera['gazebo'].items():
            entry = {
                'gz_topic_name': gz_topic,
                'ros_topic_name': camera[field],
                'direction': 'GZ_TO_ROS',
                'frame_id': camera['expected_frame'],
            }
            if field.endswith('info_topic'):
                # Default QoS is RELIABLE/VOLATILE; a deep queue keeps tiny calibration samples from being lost or
                # evicted while multi-MiB BEST_EFFORT Image fragments share the same UDP sockets.
                entry |= {
                    'ros_type_name': 'sensor_msgs/msg/CameraInfo',
                    'gz_type_name': 'gz.msgs.CameraInfo',
                    'publisher_queue': CAMERA_INFO_PUBLISHER_QUEUE,
                }
            else:
                entry |= {
                    'ros_type_name': 'sensor_msgs/msg/Image',
                    'gz_type_name': 'gz.msgs.Image',
                    'qos_profile': 'SENSOR_DATA',
                }
            entries.append(entry)
    return entries


def missing_topics(config, topics):
    return sorted({entry['gz_topic_name'] for entry in config} - set(topics))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('resolved', type=Path, help='resolved.json, which prepare_sim.py writes')
    parser.add_argument('--output', default='/tmp/reference-bridge.yaml')
    args = parser.parse_args()
    config = bridge_config(json.loads(args.resolved.read_text())['scenario']['vehicle']['cameras'])
    deadline = time.monotonic() + 90
    missing = missing_topics(config, ())
    while time.monotonic() < deadline:
        try:
            raw = subprocess.run(['gz', 'topic', '-l'], capture_output=True, text=True, timeout=10, check=False)
        except subprocess.TimeoutExpired:
            time.sleep(1)
            continue
        if raw.returncode == 0:
            missing = missing_topics(config, raw.stdout.splitlines())
            if not missing:
                output_path = Path(args.output)
                tmp_path = output_path.with_name(f'.{output_path.name}.tmp')
                tmp_path.write_text(yaml.safe_dump(config))
                tmp_path.replace(output_path)
                print(config, flush=True)
                command = ['ros2', 'run', 'ros_gz_bridge', 'parameter_bridge']
                os.execvp('ros2', [*command, '--ros-args', '-p', f'config_file:={args.output}'])
        time.sleep(1)
    raise SystemExit(f'camera topics never appeared in Gazebo: {", ".join(missing)}')


if __name__ == '__main__':
    main()
