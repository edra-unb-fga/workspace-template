"""New tests must work without simulator assets unless explicitly marked sim."""
import os

import pytest


def pytest_sessionstart(session):
    # Tests publish mock telemetry and flight commands on dedicated DDS domains.
    if 171 <= int(os.environ.get('ROS_DOMAIN_ID', '0') or 0) <= 180:
        raise pytest.UsageError('Domains 171–180 are reserved for mock ROS tests. Use a separate domain for SITL.')


@pytest.hookimpl(tryfirst=True)
def pytest_collection_modifyitems(items):
    for item in items:
        if item.get_closest_marker('sim') is None:
            item.add_marker(pytest.mark.core)
