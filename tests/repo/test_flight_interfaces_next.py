"""The new flight messages are the ones that were agreed. Goes away with the document, at the switch-over."""

import re

import pytest

import edra_pytest

pytestmark = pytest.mark.repo

ROOT = edra_pytest.repo_root()


def test_the_package_is_the_document():
    text = (ROOT / 'docs/flight-behaviour-messages.md').read_text()
    agreed = dict(re.findall(r'^### `(\S+)`\n\n```text\n(.*?)^```$', text, re.M | re.S))
    # The document already uses the name that the package gets at the switch-over.
    agreed = {name: body.replace('flight_interfaces/', '') for name, body in agreed.items()}
    package = ROOT / 'src/flight_interfaces_next'
    built = {path.name: path.read_text() for kind in ('action', 'srv', 'msg') for path in (package / kind).iterdir()}
    assert len(built) == 11 and built == agreed
    cmake = (package / 'CMakeLists.txt').read_text()
    assert all(f'"{name.rsplit(".")[1]}/{name}"' in cmake for name in built)
