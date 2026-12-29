"""Give PX4 a fresh log directory on the artifacts mount before it starts."""

import os
import shutil
import sys
import time
from pathlib import Path

KEEP_RUNS = 10
PREFIX = 'px4-logs-'


def prepare(artifacts):
    # PX4 can reuse session and file names when its working directory is reset.
    run = artifacts / f'{PREFIX}{time.time_ns()}'
    run.mkdir()
    if os.geteuid() == 0:  # The published images run as root. The logs belong to whoever owns the checkout.
        owner = artifacts.stat()
        os.chown(run, owner.st_uid, owner.st_gid)
    Path('log').symlink_to(run, target_is_directory=True)
    runs = sorted(
        path
        for path in artifacts.glob(f'{PREFIX}*')
        if path.name.removeprefix(PREFIX).isdigit() and not path.is_symlink() and path.is_dir()
    )
    for old in runs[:-KEEP_RUNS]:
        shutil.rmtree(old, onexc=lambda _, path, exc: print(f'Cannot remove {path}: {exc}', file=sys.stderr))


if __name__ == '__main__':
    try:
        prepare(Path(sys.argv[1]))
    except OSError as exc:
        print(f'Cannot prepare PX4 logs: {exc}', file=sys.stderr)
