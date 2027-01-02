"""The example files that are not in the images load, in the new form and as v0.2.1 had them."""

import pytest
import yaml

import edra_pytest
import scenario
import yamlio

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


def test_example_workspace_readme_marker_count_snippet_pastes_into_pad_visit(tmp_path, monkeypatch):
    readme = (ROOT / 'example_workspace/README.md').read_text()
    marker = 'in `scenarios/pad_visit.yaml`, add under `nodes:`, beside `front_camera`:'
    after = readme.split(marker, 1)[1]
    snippet = after.split('```yaml\n', 1)[1].split('\n```', 1)[0]
    original = (EXAMPLE / 'pad_visit.yaml').read_text()
    anchor = '    executable: front_camera\n'
    assert anchor in original
    pasted = original.replace(anchor, anchor + snippet + '\n', 1)
    # Parse pasted YAML directly first (verifies README indentation), then swap mission to a shipped one for load.
    parsed = yamlio.load_unique(pasted)
    parsed['mission'] = {'package': 'reference_missions', 'name': 'hover'}
    (tmp_path / 'scenarios').mkdir()
    (tmp_path / 'vehicles').symlink_to(ROOT / 'example_workspace/vehicles')
    (tmp_path / 'scenarios/pad_visit.yaml').write_text(yaml.safe_dump(parsed))
    monkeypatch.setenv('REFERENCE_SCENARIO_PATH', f'{tmp_path / "scenarios"}:{ROOT / "scenarios"}')
    loaded = scenario.load_scenario('pad_visit')
    assert [n['executable'] for n in loaded['nodes']] == ['aruco_node', 'front_camera', 'marker_count']
