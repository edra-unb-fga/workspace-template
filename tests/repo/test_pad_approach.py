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
    steps = trees.find(f"./BehaviorTree[@ID='{approach.get('ID')}']/Sequence")
    start, fallback = steps[-2:]
    assert start.tag == 'TargetPlace' and start.get('watch') == '{landing_watch}'
    descent, recovery = fallback
    assert descent.tag == 'DescendToTarget'
    assert descent.get('target') == start.get('target') == '{pad}'
    assert descent.get('continue_watch') == start.get('watch')
    assert descent.get('land_height_m') == '{land_height_m}'
    assert recovery.tag == 'ForceFailure'
    attempt, climb = recovery.find('Sequence')
    assert attempt.tag == 'ForceSuccess'  # A timed-out Hold must still lead to the vertical climb.
    (brake,) = attempt
    assert brake.tag == 'Hold' and float(brake.get('duration')) > 0
    assert climb.tag == 'GoTo' and climb.get('frame') == 'body_level' and float(climb.get('z')) > 1
