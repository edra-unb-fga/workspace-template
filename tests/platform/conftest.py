"""Start a fresh client on a dedicated domain or the shared flight simulator."""

import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).parent))


@pytest.fixture
def world(request, monkeypatch):
    if request.node.get_closest_marker('flight'):
        from flight_sitl import Simulator

        client = Simulator()
    else:
        from flight_samples import Messages

        client = Messages()
    monkeypatch.setenv('ROS_DOMAIN_ID', str(client.domain))
    try:
        client.ready()
        yield client
    finally:
        client.close()
