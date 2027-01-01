"""Check workflows and wrap each composite action's steps in a synthetic job."""

import subprocess
from pathlib import Path

import yaml

import yamlio


def main():
    # The example's workflow runs in a team's repository, so nothing else here would check it.
    folders = ('.github/workflows', 'example_workspace/.github/workflows')
    workflows = [path for folder in folders for path in sorted(Path(folder).glob('*.yaml'))]
    if workflows:
        subprocess.run(['actionlint', *workflows], check=True)
    for path in sorted(Path('.github/actions').glob('*/action.yaml')):
        steps = yamlio.load_unique(path.read_text(encoding='utf-8'))['runs']['steps']
        job = {'runs-on': 'ubuntu-24.04', 'steps': steps}
        workflow = {'on': 'workflow_dispatch', 'jobs': {'composite': job}}
        subprocess.run(
            ['actionlint', '-stdin-filename', path, '-'], input=yaml.safe_dump(workflow), text=True, check=True
        )


if __name__ == '__main__':
    main()
