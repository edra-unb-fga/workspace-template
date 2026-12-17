#!/usr/bin/env python3
"""Run fresh Compose trials, preserving raw evidence and cancelling into safe landing."""
import argparse
import datetime
import json
import os
from pathlib import Path
import platform
import subprocess
import sys
import uuid

ROOT = Path(__file__).resolve().parents[1]


def _current_reference_container(compose, env, include_stopped=False):
    if not compose:
        return ''
    cmd = [*compose, 'ps']
    if include_stopped:
        cmd.append('-a')
    cmd.extend(['-q', 'reference'])
    try:
        output = subprocess.check_output(cmd, cwd=ROOT, env=env, text=True)
    except subprocess.SubprocessError:
        return ''
    lines = [line.strip() for line in output.splitlines() if line.strip()]
    return lines[0] if len(lines) == 1 else ''


def _owns_container(compose, env, container, include_stopped=False):
    return bool(
        compose
        and container
        and _current_reference_container(compose, env, include_stopped=include_stopped) == container
    )


def _container_exec(container, *cmd):
    return ['docker', 'exec', container, 'bash', '/opt/reference/tools/inside.sh', *cmd]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--repeats', type=int, default=3)
    parser.add_argument('--warmup', type=float, default=30)
    parser.add_argument('--seconds', type=float, default=120)
    parser.add_argument('--headless', action='store_true')
    parser.add_argument('--output', help='Artifact directory; default is timestamped')
    args, launch = parser.parse_known_args()
    if args.repeats < 1 or args.seconds <= 0 or args.warmup < 0 or args.seconds+args.warmup > 180:
        parser.error('use positive repeats/seconds and a total warmup+measurement <=180 seconds')
    directory = Path(args.output or ROOT/'artifacts'/('benchmark-'+datetime.datetime.now(datetime.timezone.utc).strftime('%Y%m%dT%H%M%SZ'))).resolve()
    directory.mkdir(parents=True, exist_ok=True)
    if not directory.is_relative_to(ROOT/'artifacts'):
        parser.error('output must be under this checkout\'s artifacts directory')
    relative = directory.relative_to(ROOT/'artifacts')
    reports = []
    def demo(*arguments, **kwargs):
        return subprocess.run([str(ROOT/'tools/demo'), *arguments], cwd=ROOT, check=True, **kwargs)
    for index in range(args.repeats):
        trial = directory/f'trial-{index+1}'; trial.mkdir(exist_ok=True)
        mission = None
        started_by_trial = False
        container = ''
        compose = None
        env = None
        script_root = '/opt/reference'
        trial_id = uuid.uuid4().hex
        with (trial/'mission.log').open('w') as log:
            try:
                demo('up' if args.headless else 'gui', 'benchmark', *launch, env=os.environ | {'REFERENCE_TRIAL_ID': trial_id})
                started_by_trial = True
                launch_data = json.loads((ROOT/'.runtime/launch.json').read_text())
                compose = ['docker', 'compose', '-f', 'compose.yaml']
                for overlay in launch_data['overlays']:
                    compose += ['-f', overlay]
                env = os.environ | {'REFERENCE_IMAGE': launch_data['image'], 'REFERENCE_UID': str(os.getuid()), 'REFERENCE_GID': str(os.getgid()), 'REFERENCE_TRIAL_ID': trial_id}
                script_root = '/workspace' if 'compose.dev.yaml' in launch_data['overlays'] else '/opt/reference'
                candidate = _current_reference_container(compose, env)
                if not candidate:
                    raise RuntimeError('benchmark did not start a reference container')
                identity = json.loads(subprocess.check_output(['docker', 'inspect', candidate], text=True))[0]
                labels = identity.get('Config', {}).get('Labels') or {}
                if labels.get('reference.trial_id') != trial_id:
                    raise RuntimeError('reference container changed outside benchmark before ownership check')
                container = candidate
                mission = subprocess.Popen(_container_exec(container, 'python3', f'{script_root}/tools/run_mission.py'), cwd=ROOT, stdout=log, stderr=subprocess.STDOUT)
                output = f'/artifacts/{relative}/trial-{index+1}/sample.json'
                with (trial/'sample.log').open('w') as sample_log:
                    subprocess.run(_container_exec(container, 'python3', f'{script_root}/tools/benchmark_sample.py', '--warmup', str(args.warmup), '--seconds', str(args.seconds), '--output', output), cwd=ROOT, env=env, stdout=sample_log, stderr=subprocess.STDOUT, timeout=args.warmup+args.seconds+180, check=True)
                if not _owns_container(compose, env, container):
                    raise RuntimeError('reference container changed outside benchmark')
                subprocess.run(_container_exec(container, 'python3', f'{script_root}/tools/run_mission.py', '--cancel'), cwd=ROOT, check=True, timeout=15)
                if mission.wait(timeout=80) != 1 or 'landed and disarmed confirmed' not in (trial/'mission.log').read_text():
                    raise RuntimeError('benchmark cancellation did not confirm safe landing')
                report = json.loads((trial/'sample.json').read_text())
                report['image_id'] = identity['Image']
                report['source'] = {'commit': subprocess.check_output(['git','rev-parse','HEAD'],cwd=ROOT,text=True).strip(),
                                    'dirty': bool(subprocess.check_output(['git','status','--porcelain'],cwd=ROOT,text=True).strip())}
                report['launch'] = launch_data
                report['host'] = {'platform': platform.platform(), 'logical_cpus': os.cpu_count(), 'cpu_model': next((line.split(':',1)[1].strip() for line in Path('/proc/cpuinfo').read_text().splitlines() if line.startswith('model name')), 'unknown')}
                report['host']['render_nodes'] = [str(p) for p in Path('/dev/dri').glob('renderD*')]
                report['host']['gpu_counters'] = 'unavailable'
                try:
                    report['host']['pci_drivers'] = subprocess.check_output(['lspci','-nnk'],text=True)
                except (FileNotFoundError, subprocess.CalledProcessError):
                    report['host']['pci_drivers'] = 'unavailable'
                report['safe_landing'] = True
                enriched = trial/'enriched.json'
                enriched.write_text(json.dumps(report, indent=2))
                enriched.replace(trial/'sample.json')
                reports.append(report)
                print(f"trial {index+1}: RTF p10={report['rtf']['p10']:.3f}, median={report['rtf']['median']:.3f}; CPU median={report['cpu_percent']['median']:.1f}%; RAM max={report['memory_mib']['max']:.0f} MiB; camera={report['camera']['wall_hz']:.1f} wall Hz", flush=True)
            finally:
                if started_by_trial:
                    if not container:
                        if mission and mission.poll() is None:
                            mission.terminate()
                        print('benchmark could not verify owned reference container identity; refusing teardown', file=sys.stderr, flush=True)
                    else:
                        # Attempt recovery on any failed sampling path before shutdown.
                        if mission and mission.poll() is None:
                            if _owns_container(compose, env, container):
                                try:
                                    subprocess.run(_container_exec(container, 'python3', f'{script_root}/tools/run_mission.py', '--cancel'), cwd=ROOT, check=True, timeout=15)
                                    mission.wait(timeout=80)
                                except (subprocess.SubprocessError, RuntimeError):
                                    mission.terminate()
                            else:
                                mission.terminate()
                        if _owns_container(compose, env, container, include_stopped=True):
                            with (trial/'container.log').open('w') as container_log:
                                subprocess.run(
                                    ['docker', 'logs', container],
                                    cwd=ROOT,
                                    env=env,
                                    stdout=container_log,
                                    stderr=subprocess.STDOUT,
                                )
                            subprocess.run(['docker', 'stop', '-t', '10', container], cwd=ROOT, env=env)
                            subprocess.run(['docker', 'rm', '-f', container], cwd=ROOT, env=env)
                        else:
                            print('reference container changed outside benchmark; refusing teardown', file=sys.stderr, flush=True)
    (directory/'summary.json').write_text(json.dumps({'schema':1,'trials':reports}, indent=2))
    lines = ['# Benchmark results', '', '| Trial | RTF p10 / median | CPU median | RAM max MiB | Camera wall Hz |', '|---|---:|---:|---:|---:|']
    for i,r in enumerate(reports,1):
        lines.append(f"| {i} | {r['rtf']['p10']:.3f} / {r['rtf']['median']:.3f} | {r['cpu_percent']['median']:.1f}% | {r['memory_mib']['max']:.0f} | {r['camera']['wall_hz']:.1f} |")
    (directory/'summary.md').write_text('\n'.join(lines)+'\n')
    print(f'Evidence: {directory}')


if __name__ == '__main__':
    main()
