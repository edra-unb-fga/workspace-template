import importlib.util
from pathlib import Path
import pytest

spec = importlib.util.spec_from_file_location("scenario", Path(__file__).resolve().parents[1] / "tools/scenario.py")
scenario = importlib.util.module_from_spec(spec)
spec.loader.exec_module(scenario)


@pytest.mark.parametrize("name", ["x500", "x500_front", "x500_down", "x500_depth"])
def test_stock_scenarios(name):
    data = scenario.load_scenario(name)
    assert data["schema"] == 1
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
