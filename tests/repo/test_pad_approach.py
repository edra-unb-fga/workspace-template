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
    assert config['parameters']['last_look_m'] == 1.0

    trees = ET.parse(base / 'trees' / f'{mission}.xml')
    sequence = trees.find(f"./BehaviorTree[@ID='{config['tree']}']/Sequence")
    guard = sequence[0]
    assert guard.tag == 'ScriptCondition' and 'last_look_m' in guard.get('name')
    assert guard.get('code') == 'last_look_m >= 0.3 && last_look_m <= 2.0'
    approach = sequence.find('.//SubTree').get('ID')
    steps = trees.findall(f"./BehaviorTree[@ID='{approach}']/Sequence/Script")
    assert [step.get('code') for step in steps[-2:]] == [
        'above := z + (last_look_m > 1.2 ? last_look_m : 1.2)',
        'above := z + last_look_m',
    ]
