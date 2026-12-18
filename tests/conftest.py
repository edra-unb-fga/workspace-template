"""New tests must work without simulator assets unless explicitly marked sim."""
import os

import pytest


def pytest_sessionstart(session):
    # Tests publish mock telemetry and flight commands on dedicated DDS domains.
    if 171 <= int(os.environ.get('ROS_DOMAIN_ID', '0') or 0) <= 180:
        raise pytest.UsageError('Domains 171–180 are reserved for mock ROS tests. Use a separate domain for SITL.')


def pytest_ignore_collect(collection_path, config):
    # Marker deselection normally runs after importing every test module. For the
    # host-only run, collect only files that declare the repo marker directly.
    if (config.getoption('markexpr', default='') or '').strip() == 'repo' and collection_path.match('test_*.py'):
        if 'mark.repo' not in collection_path.read_text():
            return True
    return None


@pytest.hookimpl(tryfirst=True)
def pytest_collection_modifyitems(items):
    for item in items:
        if item.get_closest_marker('sim') is None and item.get_closest_marker('repo') is None:
            item.add_marker(pytest.mark.core)
