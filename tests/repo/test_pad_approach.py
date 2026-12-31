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
    assert approach.get('ID') == 'ApproachTarget'
    assert approach.get('target') == '{pad}' and approach.get('operating_m') == '{takeoff_m}'
    assert approach.get('watch_s') == '{watch_s}' and approach.get('land_height_m') == '{land_height_m}'
    assert approach.get('x') == '{x}' and approach.get('y') == '{y}'
    if mission == 'visit':
        assert 'reference_missions' in config['packages']
    assert trees.find('.//DescendToTarget') is None


def test_approach_target():
    trees = ET.parse(ROOT / 'src/reference_missions/trees/approach.xml')
    approach = trees.find("./BehaviorTree[@ID='ApproachTarget']")
    assert approach.find('.//Land') is None
    steps = approach.find('Sequence')
    assert steps is not None
    guarded, start, height, fallback = steps
    assert guarded.tag == fallback.tag == 'Fallback'
    guard, climb_back = guarded
    assert guard.tag == 'KeepAboveTarget' and guard.get('target') == '{target}'
    assert 1 < float(guard.get('min_m')) < 1.4  # above the detector's near_m, below what good approaches reached
    first, clearance, travel, look, updated, above, correct, watch = guard.find('Sequence')
    # Only the guard's own stop climbs, by what is missing to the 2 m of the watch. Then the approach fails.
    assert climb_back.tag == 'ForceFailure'
    stopped, missing, back = climb_back.find('Sequence')
    assert stopped.tag == 'ScriptCondition' and stopped.get('code') == 'low_m > 0' and guard.get('low_m') == '{low_m}'
    assert missing.get('code') == 'back_m := 2 - low_m'
    assert (back.tag, back.get('frame'), back.get('z')) == ('GoTo', 'body_level', '{back_m}')
    assert back.get('x') == back.get('y') == '0'
    descent, recovery = fallback
    for place in first, updated:
        assert place.tag == 'TargetPlace' and place.get('remembered') == 'true'
        assert place.get('target') == '{target}'
        assert place.get('x') == '{x}' and place.get('y') == '{y}'
    for move in travel, correct:
        assert move.tag == 'GoTo' and move.get('frame') == 'mission'
        assert move.get('x') == '{x}' and move.get('y') == '{y}'
    assert first.get('z') == '{z}' and travel.get('z') == '{travel_z}'
    assert clearance.get('code') == 'travel_z := operating_m <= 0 || z + 2 > operating_m ? z + 2 : operating_m'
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


def test_nonpositive_height_gate_is_disabled():
    trees = ET.parse(ROOT / 'src/reference_missions/trees/approach.xml')
    guard = trees.find('.//ScriptCondition[@name="target height consistent"]')
    assert guard.get('code').startswith('height_gate_m <= 0 || ')
