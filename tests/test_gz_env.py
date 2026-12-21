import os
import stat
import subprocess
from pathlib import Path

import pytest

pytestmark = pytest.mark.sim


ROOT = Path(__file__).resolve().parents[1]
GZ_WRAPPER = ROOT / 'tools' / 'bin' / 'gz'
GZ_ENV = ROOT / 'tools' / 'bin' / 'gz-env'


def test_gz_wrapper_strips_ros_gz_vendor_paths():
    assert GZ_WRAPPER.stat().st_mode & stat.S_IXUSR
    assert GZ_ENV.stat().st_mode & stat.S_IXUSR
    env = os.environ.copy()
    env['LD_LIBRARY_PATH'] = ':'.join(
        [
            '/opt/ros/lyrical/opt/rviz_ogre_vendor/lib',
            '/opt/ros/lyrical/opt/gz_transport_vendor/lib',
            '/opt/ros/lyrical/opt/gz_msgs_vendor/lib',
            '/opt/ros/lyrical/opt/gz_math_vendor/lib',
            '/opt/ros/lyrical/opt/gz_utils_vendor/lib',
            '/opt/ros/lyrical/opt/gz_tools_vendor/lib',
            '/opt/ros/lyrical/opt/gz_cmake_vendor/lib',
            '/opt/ros/lyrical/opt/sdformat_vendor/lib',
            '/opt/ros/lyrical/lib/x86_64-linux-gnu',
            '/usr/local/lib',
        ]
    )
    env['GZ_CONFIG_PATH'] = (
        '/opt/ros/lyrical/opt/gz_transport_vendor/share/gz:/opt/ros/lyrical/opt/gz_msgs_vendor/share/gz'
    )
    env['GZ_REAL_BIN'] = '/usr/bin/env'

    proc = subprocess.run([str(GZ_WRAPPER)], env=env, text=True, capture_output=True, check=True)
    lines = dict(line.split('=', 1) for line in proc.stdout.splitlines() if '=' in line)

    assert lines['GZ_CONFIG_PATH'] == '/usr/share/gz'
    ld_entries = lines['LD_LIBRARY_PATH'].split(':')
    assert '/usr/local/lib' in ld_entries
    assert '/opt/ros/lyrical/lib/x86_64-linux-gnu' in ld_entries
    assert '/opt/ros/lyrical/opt/rviz_ogre_vendor/lib' in ld_entries
    assert not any('/opt/gz_' in entry or 'sdformat_vendor' in entry for entry in ld_entries)


def test_gz_wrapper_preserves_clean_env_when_ros_unset():
    env = os.environ.copy()
    env['LD_LIBRARY_PATH'] = '/opt/ros/lyrical/opt/gz_transport_vendor/lib'
    env['GZ_REAL_BIN'] = '/usr/bin/env'

    proc = subprocess.run([str(GZ_WRAPPER)], env=env, text=True, capture_output=True, check=True)
    lines = dict(line.split('=', 1) for line in proc.stdout.splitlines() if '=' in line)

    assert lines['GZ_CONFIG_PATH'] == '/usr/share/gz'
    assert 'LD_LIBRARY_PATH' not in lines
