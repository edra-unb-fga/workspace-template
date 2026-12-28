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
def test_last_look_height(package, mission):
    base = ROOT / package
    config = yamlio.load_unique((base / 'config' / f'{mission}.yaml').read_text())
    height = config['parameters']['last_look_m']
    assert type(height) is float and height == 1.0  # The scenario refuses another type than this one.

    trees = ET.parse(base / 'trees' / f'{mission}.xml')
    sequence = trees.find(f"./BehaviorTree[@ID='{config['tree']}']/Sequence")
    guard = sequence[0]
    assert guard.tag == 'ScriptCondition' and 'last_look_m' in guard.get('name')
    assert guard.get('code') == 'last_look_m >= 0.3 && last_look_m <= 2.0'
    approach = sequence.find('.//SubTree')
    assert approach.get('_autoremap') == 'true'  # Without it the approach does not know the setting.
    steps = list(trees.find(f"./BehaviorTree[@ID='{approach.get('ID')}']/Sequence"))
    scripts = [i for i, step in enumerate(steps) if step.tag == 'Script'][-2:]
    assert [steps[i].get('code') for i in scripts] == [
        'above := z + (last_look_m > 1.2 ? last_look_m : 1.2)',
        'above := z + last_look_m',
    ]
    for i in scripts:
        assert steps[i + 1].tag == 'GoTo' and steps[i + 1].get('z') == '{above}'
    # What is asked at the last look, before the landing.
    assert [step.get('name') for step in steps[scripts[-1] :] if step.tag == 'ScriptCondition'] == [
        'fresh sighting at the last look',
        'pad still below',
    ]
