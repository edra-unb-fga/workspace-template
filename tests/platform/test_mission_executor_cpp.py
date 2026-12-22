import os
import subprocess
from pathlib import Path

import edra_pytest

PLATFORM_ROOT = Path(os.environ.get('REFERENCE_PLATFORM_ROOT') or os.environ.get('REFERENCE_ROOT') or '/opt/reference')
PROJECT_ROOT = Path(os.environ['REFERENCE_PROJECT_ROOT']) if os.environ.get('REFERENCE_PROJECT_ROOT') else None
FALLBACK_ROOT = edra_pytest.repo_root()


def _gtest_binary() -> Path:
    candidates: list[Path] = []
    if PROJECT_ROOT is not None:
        candidates.append(PROJECT_ROOT / 'build-core' / 'mission_executor' / 'test_mission_executor')
    candidates.extend(
        [
            PLATFORM_ROOT / 'build-core' / 'mission_executor' / 'test_mission_executor',
            PLATFORM_ROOT / 'build' / 'mission_executor' / 'test_mission_executor',
            FALLBACK_ROOT / 'build-core' / 'mission_executor' / 'test_mission_executor',
            FALLBACK_ROOT / 'build' / 'mission_executor' / 'test_mission_executor',
        ]
    )
    for candidate in candidates:
        if candidate.is_file():
            return candidate
    raise AssertionError(
        f'Missing compiled gtest binary in {candidates}; run docker build or tools/demo dev-build first'
    )


def test_mission_executor_lifecycle_and_parameter_gtests():
    binary = _gtest_binary()
    proc = subprocess.run([str(binary), '--gtest_brief=1'], text=True, capture_output=True)
    assert proc.returncode == 0, f'{binary} failed:\n{proc.stdout}\n{proc.stderr}'


def test_behaviortree_cpp_matches_qualified_minor_version():
    checker = PLATFORM_ROOT / 'docker' / 'check-bt-version.sh'
    if not checker.is_file():
        checker = FALLBACK_ROOT / 'docker' / 'check-bt-version.sh'
    proc = subprocess.run(['bash', str(checker)], text=True, capture_output=True)
    assert proc.returncode == 0, f'{checker} failed:\n{proc.stdout}\n{proc.stderr}'
