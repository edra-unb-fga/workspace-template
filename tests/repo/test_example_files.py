"""The example files that are not in the images load, in the new form and as v0.2.1 had them."""

import pytest

import edra_pytest
import scenario

pytestmark = pytest.mark.repo
ROOT = edra_pytest.repo_root()
V021 = ROOT / 'tests/platform/fixtures/v021/scenarios'
EXAMPLE = ROOT / 'example_workspace/scenarios'


@pytest.mark.parametrize('name', ['x500_survey', 'x500_survey_fisheye'])
def test_vehicles_of_the_v021_example_workspace_mean_the_same(monkeypatch, capsys, name):
    monkeypatch.setenv('REFERENCE_SCENARIO_PATH', str(V021))
    old = scenario.load_vehicle(name)
    assert 'vehicle schema 1 is old' in capsys.readouterr().err
    monkeypatch.setenv('REFERENCE_SCENARIO_PATH', str(EXAMPLE))
    assert scenario.load_vehicle(name) == old
    assert capsys.readouterr().err == ''


def test_the_example_of_a_real_drone_loads_for_the_simulator_and_the_drone(monkeypatch, tmp_path):
    for folder in ('scenarios', 'vehicles'):
        (tmp_path / folder).mkdir()
    (tmp_path / 'vehicles/my_drone.yaml').write_bytes((ROOT / 'drone/my_drone.yaml').read_bytes())
    monkeypatch.setenv('REFERENCE_SCENARIO_PATH', str(tmp_path / 'scenarios'))
    assert scenario.load_vehicle('my_drone', simulated=True)['simulation']['model'] == 'x500_mono_cam_down'
    assert scenario.load_vehicle('my_drone', simulated=False)['cameras']['camera']['mount']['rpy_deg'] == [0, 90, 0]
