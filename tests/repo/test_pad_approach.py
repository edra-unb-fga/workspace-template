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
    # A pad that is seen too far from its place is another target for the map: go there, as the first time.
    skip, other, climb, again = sequence.find('.//RetryUntilSuccessful[@num_attempts="2"]/../Sequence')
    assert (skip.tag, skip.get('target'), skip.get('mark')) == ('MarkTarget', '{pad}', 'skipped')
    assert (other.tag, other.attrib) == ('NextTarget', {'target': '{pad}'}) and again.attrib == approach.attrib
    assert climb.attrib == {'frame': 'body_level', 'x': '0', 'y': '0', 'z': '1'}  # no use of PX4's height
    if mission == 'visit':
        assert 'reference_missions' in config['packages']
    assert trees.find('.//DescendToTarget') is None


def test_several_pads_forgives_only_the_approach():
    tree = ET.parse(ROOT / 'src/reference_missions/trees/several_pads.xml')
    assert tree.find('.//ForceSuccess') is None and tree.find('.//AlwaysSuccess') is None
    approach, landed, skipped = tree.find('.//IfThenElse')
    assert approach.get('num_attempts') == '2' and approach[0].get('ID') == 'ApproachTarget'
    assert [step.tag for step in landed] == ['Land', 'Script', 'MarkTarget', 'Takeoff']
    assert [step.tag for step in skipped] == ['MarkTarget', 'Script', 'GoTo']
    assert skipped[0].get('mark') == 'skipped'
    assert skipped[2].attrib == {'frame': 'body_level', 'x': '0', 'y': '0', 'z': '1'}
    # A failed step ends the loop as the end of the list does. Only `done` tells them apart.
    loop, done = tree.find('.//Repeat/..')
    assert loop.get('num_cycles') == '-1' and done.get('code') == 'done'
    ending = [step.get('code') for step in tree.find('./BehaviorTree/Sequence')[-2:]]
    assert ending == ['skipped == 0', 'landed == target_count']


def test_approach_target():
    trees = ET.parse(ROOT / 'src/reference_missions/trees/approach.xml')
    approach = trees.find("./BehaviorTree[@ID='ApproachTarget']")
    assert approach.find('.//Land') is None
    steps = approach.find('Sequence')
    assert steps is not None
    guard, fallback = steps
    assert guard.tag == 'KeepAboveTarget' and guard.get('target') == '{target}'
    assert 1 < float(guard.get('min_m')) < 1.4  # above the detector's near_m, below what good approaches reached
    flight, climb_back = guard
    first, clearance, travel, look, updated, above, correct, watch, start, height = flight
    # The guard says where the climb goes: to the 2 m of the watch, inside the limits.
    assert guard.get('back_to_m') == '2'
    assert (climb_back.tag, climb_back.get('frame')) == ('GoTo', 'mission')
    assert all(climb_back.get(axis) == guard.get(axis) == f'{{back_{axis}}}' for axis in 'xyz')
    assert fallback.tag == 'Fallback'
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
