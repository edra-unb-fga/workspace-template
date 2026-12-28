"""Give PX4 a fresh log directory on the artifacts mount before it starts."""

import sys
import time
from pathlib import Path

KEEP_RUNS = 10
PREFIX = 'px4-logs-'


def prepare(artifacts):
    # PX4 can reuse session and file names when its working directory is reset.
    run = artifacts / f'{PREFIX}{time.time_ns()}'
    run.mkdir()
    Path('log').symlink_to(run, target_is_directory=True)
    previous = sorted(
        path
        for path in artifacts.glob(f'{PREFIX}*')
        if path != run and path.name.removeprefix(PREFIX).isdigit() and not path.is_symlink() and path.is_dir()
    )
    for old in previous[: 1 - KEEP_RUNS]:
        for session in old.iterdir():
            if session.is_symlink() or not session.is_dir():
                continue
            for log in session.glob('*.ulg'):
                log.unlink()
            if not any(session.iterdir()):
                session.rmdir()
        if not any(old.iterdir()):
            old.rmdir()


if __name__ == '__main__':
    try:
        prepare(Path(sys.argv[1]))
    except OSError as exc:
        print(f'Cannot prepare or rotate PX4 logs: {exc}', file=sys.stderr)
