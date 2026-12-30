"""Accept only the complete set of job results expected for this CI event."""

import json
import os

HEAVY = (
    'build-core',
    'build-sim',
    'desktop-core',
    'desktop-missions',
    'desktop-aruco',
    'arm64',
    'core-tests',
    'workspace',
    'flight-tests',
    'repo-in-core',
)


def boolean(name):
    value = os.environ.get(name)
    if value not in ('true', 'false'):
        raise SystemExit(f'{name} must be true or false, got {value!r}')
    return value == 'true'


def main():
    draft = boolean('DRAFT')
    run_docker = boolean('RUN_DOCKER')
    skip = os.environ.get('EVENT') == 'pull_request' and (draft or not run_docker)
    expected = dict.fromkeys(HEAVY, 'skipped' if skip else 'success')
    expected['static-checks'] = expected['host-repo'] = expected['docs-site'] = 'success'
    try:
        needs = json.loads(os.environ.get('NEEDS', ''))
    except ValueError as error:
        raise SystemExit(f'Invalid NEEDS: {error}') from error
    if not isinstance(needs, dict) or needs.keys() != expected.keys():
        raise SystemExit(f'Expected NEEDS for exactly {sorted(expected)}')
    for job, required in expected.items():
        result = needs[job].get('result') if isinstance(needs[job], dict) else None
        if result != required:
            raise SystemExit(f'{job}: expected {required}, got {result!r}')
    print('Static checks passed. Docker jobs were skipped as expected.' if skip else 'All CI jobs passed.')


if __name__ == '__main__':
    main()
