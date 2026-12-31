"""Both pad missions use the same height limits and approach steps."""

import xml.etree.ElementTree as ET

import pytest

import edra_pytest
import yamlio

pytestmark = pytest.mark.repo
ROOT = edra_pytest.repo_root()


@pytest.mark.parametrize(
    'package,mission', [('src/reference_missions', 'rough'), ('example_workspace/src/pad_flight', 'visit')]
)
def test_descent(package, mission):
    base = ROOT / package
    config = yamlio.load_unique((base / 'config' / f'{mission}.yaml').read_text())
    assert config['parameters']['land_height_m'] == 0.65
    trees = ET.parse(base / 'trees' / f'{mission}.xml')
    sequence = trees.find(f"./BehaviorTree[@ID='{config['tree']}']/Sequence")
    assert sequence[0].get('code') == 'land_height_m >= 0.6 && land_height_m <= 1.25'
    approach = sequence.find('.//RetryUntilSuccessful[@num_attempts="2"]/SubTree')
    assert approach.get('_autoremap') == 'true'
    wrapper = trees.find(f"./BehaviorTree[@ID='{approach.get('ID')}']/SubTree")
    assert wrapper is not None and wrapper.get('ID') == 'ApproachTarget'
    assert wrapper.get('target') == '{pad}' and wrapper.get('_autoremap') == 'true'
    if mission == 'visit':
        assert 'reference_missions' in config['packages']
    assert trees.find('.//DescendToTarget') is None


def test_approach_target():
    trees = ET.parse(ROOT / 'src/reference_missions/trees/approach.xml')
    approach = trees.find("./BehaviorTree[@ID='ApproachTarget']")
    assert approach.find('.//Land') is None
    steps, recovery = approach.find('Fallback')
    first, clearance, travel, look, updated, above, correct, watch, start, height, descent = steps
    for place in first, updated:
        assert place.tag == 'TargetPlace' and place.get('remembered') == 'true'
        assert place.get('target') == '{target}'
        assert place.get('x') == '{x}' and place.get('y') == '{y}'
    for move in travel, correct:
        assert move.tag == 'GoTo' and move.get('frame') == 'mission'
        assert move.get('x') == '{x}' and move.get('y') == '{y}'
    assert first.get('z') == '{z}' and travel.get('z') == '{travel_z}'
    assert clearance.get('code') == 'travel_z := z + 2 > operating_m ? z + 2 : operating_m'
    assert look.tag == 'Hold' and float(look.get('duration')) > 0
    assert updated.get('z') == '{z}' and above.get('code') == 'above := z + 2' and correct.get('z') == '{above}'
    assert watch.tag == 'Hold' and watch.get('duration') == '{watch_s}'
    assert start.tag == 'TargetPlace' and start.get('watch') == '{landing_watch}' and 'remembered' not in start.attrib
    assert height.tag == 'ScriptCondition' and 'expected_z' in height.get('code')
    assert descent.tag == 'DescendToTarget'
    assert descent.get('target') == start.get('target') == '{target}'
    assert descent.get('continue_watch') == start.get('watch')
    assert descent.get('land_height_m') == '{land_height_m}'
    assert recovery.tag == 'ForceFailure'
    attempt, climb = recovery.find('Sequence')
    assert attempt.tag == 'ForceSuccess'  # A timed-out Hold must still lead to the vertical climb.
    (brake,) = attempt
    assert brake.tag == 'Hold' and float(brake.get('duration')) > 0
    assert climb.tag == 'GoTo' and climb.get('frame') == 'body_level' and climb.get('z') == '{climb_m}'
    assert climb.get('x') == climb.get('y') == '0'
    defaults = trees.find("./TreeNodesModel/SubTree[@ID='ApproachTarget']")
    assert float(defaults.find("./input_port[@name='climb_m']").get('default')) > 1
