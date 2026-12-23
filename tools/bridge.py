#!/usr/bin/env python3
"""Resolve stock Gazebo camera topics at runtime and bridge to fixed ROS names."""

import argparse
import os
import re
import subprocess
import time
from pathlib import Path

import yaml

CAMERA_INFO_PUBLISHER_QUEUE = 128


def select_topics(topics, vehicle, kind, rgb_sensor=None, depth_topic=None, depth_info_topic='/camera_info'):
    if kind == 'none':
        return []
    model = vehicle.removeprefix('gz_')
    model_path = re.compile(rf'/model/{re.escape(model)}(?:_\d+)?/')
    scoped = [t for t in topics if model_path.search(t)]
    if rgb_sensor:
        scoped = [t for t in scoped if f'/sensor/{rgb_sensor}/' in t]

    def is_rgb_stream(topic):
        sensor_path = topic.split('/sensor/', 1)[-1].lower()
        return 'depth' not in sensor_path and 'stereo' not in sensor_path

    rgb = [t for t in scoped if t.endswith('/image') and is_rgb_stream(t)]
    info = [t for t in scoped if t.endswith('/camera_info') and is_rgb_stream(t)]
    if not rgb or not info:
        raise ValueError(f'RGB image and camera_info missing for {model}: {scoped}')
    if len(rgb) != 1 or len(info) != 1:
        raise ValueError(f'ambiguous RGB camera selection for {model}')
    mappings = [
        (rgb[0], '/camera/image_raw', 'sensor_msgs/msg/Image', 'gz.msgs.Image'),
        (info[0], '/camera/camera_info', 'sensor_msgs/msg/CameraInfo', 'gz.msgs.CameraInfo'),
    ]
    if kind == 'depth':
        depth = (
            [t for t in topics if t == depth_topic]
            if depth_topic
            else [
                t
                for t in topics
                if t == '/depth_camera'
                or (('depth' in t.lower() or 'stereo' in t.lower()) and t.endswith(('/image', '/depth_image')))
            ]
        )
        if not depth:
            raise ValueError(f'depth stream missing: {topics}')
        mappings.append((depth[0], '/camera/depth/image_raw', 'sensor_msgs/msg/Image', 'gz.msgs.Image'))
        depth_info = [t for t in topics if t == depth_info_topic]
        if len(depth_info) != 1:
            raise ValueError(f'depth CameraInfo missing for {depth[0]}')
        mappings.append(
            (depth_info[0], '/camera/depth/camera_info', 'sensor_msgs/msg/CameraInfo', 'gz.msgs.CameraInfo')
        )
    return mappings


def bridge_config(mappings):
    entries = []
    for gz, ros, ros_type, gz_type in mappings:
        entry = {
            'gz_topic_name': gz,
            'ros_topic_name': ros,
            'ros_type_name': ros_type,
            'gz_type_name': gz_type,
            'direction': 'GZ_TO_ROS',
        }
        if ros_type == 'sensor_msgs/msg/CameraInfo':
            # Default QoS is RELIABLE/VOLATILE; a deep queue keeps tiny calibration samples from being lost or
            # evicted while multi-MiB BEST_EFFORT Image fragments share the same UDP sockets.
            entry['publisher_queue'] = CAMERA_INFO_PUBLISHER_QUEUE
        else:
            entry['qos_profile'] = 'SENSOR_DATA'
        entries.append(entry)
    return entries


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--vehicle', required=True)
    parser.add_argument('--kind', choices=['none', 'mono', 'depth'], required=True)
    parser.add_argument('--rgb-sensor')
    parser.add_argument('--depth-topic')
    parser.add_argument('--depth-info-topic', default='/camera_info')
    parser.add_argument('--frame', default='camera_optical_frame')
    parser.add_argument('--output', default='/tmp/reference-bridge.yaml')
    args = parser.parse_args()
    if args.kind == 'none':
        return
    deadline = time.monotonic() + 90
    while time.monotonic() < deadline:
        try:
            raw = subprocess.run(['gz', 'topic', '-l'], capture_output=True, text=True, timeout=10, check=False)
        except subprocess.TimeoutExpired:
            time.sleep(1)
            continue
        if raw.returncode == 0:
            try:
                mappings = select_topics(
                    raw.stdout.splitlines(),
                    args.vehicle,
                    args.kind,
                    args.rgb_sensor,
                    args.depth_topic,
                    args.depth_info_topic,
                )
                output_path = Path(args.output)
                tmp_path = output_path.with_name(f'.{output_path.name}.tmp')
                tmp_path.write_text(yaml.safe_dump(bridge_config(mappings)))
                tmp_path.replace(output_path)
                print(mappings, flush=True)
                os.execvp(
                    'ros2',
                    [
                        'ros2',
                        'run',
                        'ros_gz_bridge',
                        'parameter_bridge',
                        '--ros-args',
                        '-p',
                        f'config_file:={args.output}',
                        '-p',
                        f'override_frame_id:={args.frame}',
                    ],
                )
                return
            except ValueError:
                pass
        time.sleep(1)
    raise SystemExit('camera Gazebo topics never appeared')


if __name__ == '__main__':
    main()
