import importlib.util
from pathlib import Path
import pytest

spec = importlib.util.spec_from_file_location("scenario", Path(__file__).resolve().parents[1] / "tools/scenario.py")
scenario = importlib.util.module_from_spec(spec)
spec.loader.exec_module(scenario)


@pytest.mark.parametrize("name", ["x500", "x500_front", "x500_down", "x500_depth"])
def test_stock_scenarios(name):
    data = scenario.load_scenario(name)
    assert data["schema"] == 2
    assert data["vehicle"] in scenario.VEHICLES


def test_override_cannot_silently_change_sensor_contract():
    with pytest.raises(ValueError, match="camera contract"):
        scenario.load_scenario("x500", vehicle="gz_x500_depth")


def test_path_traversal_rejected():
    with pytest.raises(ValueError):
        scenario.load_scenario("../secrets")


def test_optional_real_time_factor_cap():
    assert scenario.load_scenario("x500_down", max_rtf=0.5)["max_rtf"] == 0.5
    for cap in (0, 0.1, 1.1, float("nan"), float("inf")):
        with pytest.raises(ValueError, match="max_rtf"):
            scenario.load_scenario("x500_down", max_rtf=cap)


def test_legacy_scenario_migrates_without_changing_parameters(tmp_path):
    import yaml
    data = yaml.safe_load((Path(__file__).resolve().parents[1] / 'scenarios/x500_down.yaml').read_text())
    data['schema'] = 1
    data['mission'] = data['mission']['parameters']
    data['world'] = 'edra_marker'
    (tmp_path / 'x500_down.yaml').write_text(yaml.safe_dump(data))
    with pytest.warns(FutureWarning, match='migrated'):
        result = scenario.load_scenario('x500_down', root=tmp_path)
    assert result['schema'] == 2
    assert result['world'] == 'marker'
    assert result['mission']['tree'] == 'Waypoint'
    assert result['mission']['parameters']['waypoint_enu_m'] == [2, 0, 2]


def test_mission_selection_and_resource_validation():
    assert scenario.load_scenario('x500_down', mission='route')['mission']['tree'] == 'Route'
    with pytest.raises(ValueError):
        scenario.load_scenario('x500_down', mission='../bad')


def test_graphics_profiles_and_overrides():
    assert scenario.load_scenario('benchmark')['world'] == 'benchmark_yard'
    normal = scenario.load_scenario('x500_down')['graphics']
    assert normal['camera_resolution'] == 'stock' and normal['shadows']
    fast = scenario.load_scenario('x500_down', profile='fast')['graphics']
    assert fast['camera_resolution'] == '360p' and not fast['shadows']
    changed = scenario.load_scenario('x500_down', profile='fast', camera_resolution='720p', rviz=False)['graphics']
    assert changed['camera_resolution'] == '720p' and not changed['rviz']
    for kwargs in ({'camera_resolution':'1080p'}, {'shadows':'false'}, {'gui_size':[0,0]}):
        with pytest.raises(ValueError):
            scenario.load_scenario('x500_down', **kwargs)


def test_downstream_resources_register_package_local_plugin():
    data = scenario.load_scenario('downstream_example')
    assert data['mission']['tree'] == 'ExampleInspection'
    assert data['mission']['plugins'] == ['downstream_example/plugins']


def test_explicit_profile_replaces_scenario_settings_and_rejects_typos(tmp_path):
    import yaml
    path=Path(__file__).resolve().parents[1]/'scenarios/x500_down.yaml'
    data=yaml.safe_load(path.read_text())
    data['graphics']={'camera_resolution':'360p','shadows':False}
    (tmp_path/'x500_down.yaml').write_text(yaml.safe_dump(data))
    assert scenario.load_scenario('x500_down',root=tmp_path)['graphics']['camera_resolution']=='360p'
    assert scenario.load_scenario('x500_down',root=tmp_path,profile='normal')['graphics']['camera_resolution']=='stock'
    data['graphics']['shadow']=False
    (tmp_path/'x500_down.yaml').write_text(yaml.safe_dump(data))
    with pytest.raises(ValueError,match='graphics fields'):
        scenario.load_scenario('x500_down',root=tmp_path)
