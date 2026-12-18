"""New tests must work without simulator assets unless explicitly marked sim."""
import os
import re

import pytest


def pytest_sessionstart(session):
    # Tests publish mock telemetry and flight commands on dedicated DDS domains.
    if 171 <= int(os.environ.get('ROS_DOMAIN_ID', '0') or 0) <= 180:
        raise pytest.UsageError('Domains 171–180 are reserved for mock ROS tests. Use a separate domain for SITL.')


@pytest.hookimpl(tryfirst=True)
def pytest_ignore_collect(collection_path, config):
    # Marker deselection normally runs after importing every test module. Skip
    # non-matching modules before import so core/sim/repo suites stay decoupled.
    markexpr = (config.getoption('markexpr', default='') or '').strip()
    if collection_path.match('test_*.py'):
        text = collection_path.read_text()
        if markexpr == 'repo' and 'mark.repo' not in text:
            return True
        if markexpr == 'sim' and 'mark.sim' not in text:
            return True
        if markexpr == 'core' and re.search(r'^pytestmark\s*=\s*pytest\.mark\.(sim|repo)\b', text, re.MULTILINE):
            return True
    return None


@pytest.hookimpl(tryfirst=True)
def pytest_collection_modifyitems(items):
    for item in items:
        if item.get_closest_marker('sim') is None and item.get_closest_marker('repo') is None:
            item.add_marker(pytest.mark.core)
