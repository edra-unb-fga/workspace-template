#!/usr/bin/env python3
"""Run fresh Compose trials across core + sim containers, preserving raw evidence and cancelling safely."""

import argparse
import datetime
import hashlib
import http.client
import json
import math
import os
import platform
import re
import socket
import subprocess
import sys
import threading
import time
import uuid
from pathlib import Path

if str(Path(__file__).resolve().parent) not in sys.path:
    sys.path.insert(0, str(Path(__file__).resolve().parent))
from benchmark_sample import distribution

DEMO_BIN = Path(__file__).resolve().parent / 'demo'
PLATFORM_DIR = Path(__file__).resolve().parents[1]
ROOT = Path(os.environ['EDRA_PROJECT_ROOT']).resolve() if os.environ.get('EDRA_PLATFORM_JSON') else PLATFORM_DIR
SERVICES = ('sim', 'core')
STACK_LABEL = 'edra-reference'


def _checkout_project_name():
    override = os.environ.get('COMPOSE_PROJECT_NAME', '').strip()
    if override:
        return override
    digest = hashlib.sha256(os.path.realpath(str(ROOT)).encode()).hexdigest()[:12]
    return f'edra-ref-{digest}'


def _inspect_owned_container(cid, trial_id, project_name, expected_service=None):
    identity = json.loads(subprocess.check_output(['docker', 'inspect', cid], text=True))[0]
    labels = identity.get('Config', {}).get('Labels') or {}
    if (
        labels.get('reference.trial_id') != trial_id
        or labels.get('reference.stack') != STACK_LABEL
        or labels.get('com.docker.compose.project') != project_name
        or (expected_service is not None and labels.get('com.docker.compose.service') != expected_service)
    ):
        return None
    return identity


def _discover_owned_trial_containers(trial_id, project_name):
    try:
        output = subprocess.check_output(
            [
                'docker',
                'ps',
                '-a',
                '-q',
                '--filter',
                f'label=reference.trial_id={trial_id}',
                '--filter',
                f'label=reference.stack={STACK_LABEL}',
            ],
            cwd=ROOT,
            text=True,
        )
    except (OSError, subprocess.SubprocessError):
        return {}
    discovered = {}
    for cid in dict.fromkeys(line.strip() for line in output.splitlines() if line.strip()):
        try:
            identity = _inspect_owned_container(cid, trial_id, project_name)
        except (OSError, subprocess.SubprocessError, ValueError, KeyError, IndexError):
            continue
        if identity is None:
            continue
        svc = (identity.get('Config', {}).get('Labels') or {}).get('com.docker.compose.service')
        if svc in SERVICES and svc not in discovered:
            discovered[svc] = cid
    return discovered


def _current_service_container(compose, env, service, include_stopped=False):
    if not compose:
        return ''
    cmd = [*compose, 'ps']
    if include_stopped:
        cmd.append('-a')
    cmd.extend(['-q', service])
    try:
        output = subprocess.check_output(cmd, cwd=ROOT, env=env, text=True)
    except subprocess.SubprocessError:
        return ''
    lines = [line.strip() for line in output.splitlines() if line.strip()]
    return lines[0] if len(lines) == 1 else ''


def _owns_service_container(compose, env, service, container, include_stopped=False):
    return bool(
        compose
        and container
        and _current_service_container(compose, env, service, include_stopped=include_stopped) == container
    )


def _owns_containers(compose, env, containers, include_stopped=False):
    return bool(
        compose
        and containers
        and all(
            service in containers
            and _owns_service_container(compose, env, service, containers[service], include_stopped=include_stopped)
            for service in SERVICES
        )
    )


def _container_exec(container, script_root, script, *args):
    tools = f'{script_root}/tools'
    return ['docker', 'exec', container, 'bash', f'{tools}/inside.sh', 'python3', f'{tools}/{script}', *args]


GOAL_STATUS_NAMES = {
    0: 'UNKNOWN',
    1: 'ACCEPTED',
    2: 'EXECUTING',
    3: 'CANCELING',
    4: 'SUCCEEDED',
    5: 'CANCELED',
    6: 'ABORTED',
}


def parse_terminal_mission_status(log_text):
    for line in reversed(log_text.splitlines()):
        match = re.fullmatch(r'mission status=(\d+):\s*(.*)', line)
        if match:
            return int(match[1]), match[2]
    raise RuntimeError('missing terminal mission status in mission.log')


def verify_cancellation(rc, log_text, elapsed):
    status, message = parse_terminal_mission_status(log_text)
    if rc != 1 or status != 5 or 'landed and disarmed confirmed' not in message:
        raise RuntimeError(
            f'benchmark cancellation did not confirm safe landing: exit {rc}, status {status}: {message}'
        )
    return {
        'exit_code': rc,
        'goal_status': status,
        'goal_status_name': GOAL_STATUS_NAMES.get(status, 'UNKNOWN'),
        'message': message,
        'cancel_to_landed_wall_s': elapsed,
    }


def wait_for_samplers_ready(targets, timeout=150):
    deadline = time.monotonic() + timeout
    while True:
        for path, proc, log_name in targets:
            rc = proc.poll()
            if rc is not None:
                log_file = path.parent / log_name
                tail = log_file.read_text(errors='replace')[-2000:] if log_file.is_file() else ''
                raise RuntimeError(f'benchmark sampler exited before readiness (exit {rc}): {tail}')
        if all(path.is_file() for path, _, _ in targets):
            for path, proc, log_name in targets:
                rc = proc.poll()
                if rc is not None:
                    log_file = path.parent / log_name
                    tail = log_file.read_text(errors='replace')[-2000:] if log_file.is_file() else ''
                    raise RuntimeError(f'benchmark sampler exited before mission launch (exit {rc}): {tail}')
            return
        if time.monotonic() >= deadline:
            raise RuntimeError('timed out waiting for sampler readiness')
        time.sleep(0.1)


def wait_for_ready_file(path, sample_proc, timeout=150, log_name='sample.log'):
    wait_for_samplers_ready([(path, sample_proc, log_name)], timeout=timeout)


def _window_done(window_file):
    try:
        return json.loads(window_file.read_text()).get('state') == 'done'
    except (OSError, ValueError, TypeError):
        return False


def wait_for_samplers_complete(sample_proc, sim_sample_proc, timeout, window_file, trial_dir, sim_grace=30):
    deadline = time.monotonic() + timeout
    while True:
        sample_rc = sample_proc.poll()
        sim_rc = sim_sample_proc.poll()
        if sim_rc is not None:
            if sim_rc != 0:
                log_file = trial_dir / 'sim-sample.log'
                tail = log_file.read_text(errors='replace')[-2000:] if log_file.is_file() else ''
                raise RuntimeError(f'sim benchmark sampler exited early (exit {sim_rc}): {tail}')
            if sample_rc is None and not _window_done(window_file):
                raise RuntimeError('sim benchmark sampler exited before measurement window completed')
        if sample_rc is not None:
            break
        if time.monotonic() >= deadline:
            raise subprocess.TimeoutExpired(getattr(sample_proc, 'args', 'benchmark_sample'), timeout)
        time.sleep(0.2)
    if sample_rc != 0:
        raise subprocess.CalledProcessError(sample_rc, getattr(sample_proc, 'args', ['benchmark_sample.py']))
    sim_sample_rc = sim_sample_proc.wait(timeout=sim_grace)
    if sim_sample_rc != 0:
        raise subprocess.CalledProcessError(
            sim_sample_rc, getattr(sim_sample_proc, 'args', ['benchmark_sim_sample.py'])
        )


def _default_docker_sock():
    host = os.environ.get('DOCKER_HOST', '')
    return host.removeprefix('unix://') if host.startswith('unix://') else '/var/run/docker.sock'


def _parse_docker_mem_bytes(usage_field):
    usage = usage_field.split('/')[0].strip()
    match = re.fullmatch(r'([\d.]+)\s*([KMGT]?)i?B', usage, re.IGNORECASE)
    if not match:
        raise ValueError(f'unknown docker memory unit: {usage}')
    powers = {'': 0, 'K': 1, 'M': 2, 'G': 3, 'T': 4}
    return float(match[1]) * 1024 ** powers[match[2].upper()]


def read_container_stat_unix(container_id, sock_path=None):
    """One snapshot of cumulative cgroup CPU nanoseconds and memory bytes."""
    conn = http.client.HTTPConnection('localhost', timeout=3)
    try:
        conn.sock = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        conn.sock.settimeout(3)
        conn.sock.connect(sock_path or _default_docker_sock())
        conn.request('GET', f'/containers/{container_id}/stats?stream=false&one-shot=true')
        with conn.getresponse() as response:
            if response.status != 200:
                raise OSError(f'Docker stats HTTP {response.status}')
            data = json.load(response)
            return {
                'cpu_ns': int(data['cpu_stats']['cpu_usage']['total_usage']),
                'memory_bytes': int(data['memory_stats']['usage']),
            }
    finally:
        conn.close()


def read_containers_stats_cli(services):
    """Fetch simultaneous docker stats for all services in one CLI command."""
    cids = list(services.values())
    output = subprocess.check_output(
        ['docker', 'stats', '--no-stream', '--no-trunc', '--format', '{{json .}}', *cids],
        text=True,
        timeout=8,
    )
    rows = []
    for raw_line in output.splitlines():
        line = raw_line.strip()
        if not line:
            continue
        data = json.loads(line)
        stat = {
            'cpu_percent': float(data['CPUPerc'].rstrip('%')),
            'memory_bytes': _parse_docker_mem_bytes(data['MemUsage']),
        }
        row_id = str(data.get('ID') or data.get('Container') or '').strip()
        rows.append((row_id, stat))
    if not rows:
        raise ValueError('docker stats CLI returned no rows')
    result = {}
    for name, expected_cid in services.items():
        if len(services) == 1 and len(rows) == 1 and not rows[0][0]:
            result[name] = rows[0][1]
            continue
        matches = [
            stat
            for row_id, stat in rows
            if row_id and (expected_cid.startswith(row_id) or row_id.startswith(expected_cid))
        ]
        if len(matches) != 1:
            raise ValueError(f'docker stats CLI missing unique row for service {name} ({expected_cid})')
        result[name] = matches[0]
    return result


def read_container_stat(container_id):
    try:
        return read_container_stat_unix(container_id)
    except (OSError, http.client.HTTPException, KeyError, TypeError, ValueError):
        # Docker CLI reports an interval CPU percentage and cache-adjusted memory.
        return read_containers_stats_cli({'container': container_id})['container']


_DEFAULT_READ_CONTAINER_STAT = read_container_stat


def read_services_stats(services):
    if read_container_stat is not _DEFAULT_READ_CONTAINER_STAT:
        return {name: read_container_stat(cid) for name, cid in services.items()}
    try:
        return {name: read_container_stat_unix(cid) for name, cid in services.items()}
    except (OSError, http.client.HTTPException, KeyError, TypeError, ValueError):
        return read_containers_stats_cli(services)


def compute_contemporaneous_series(ticks, include_per_service=False, expected_services=None):
    """Ticks are (monotonic seconds, {service: Docker stats}). Advance baselines only on joint snapshots."""
    services = (
        sorted(expected_services)
        if expected_services is not None
        else sorted({name for _, stats in ticks for name in stats})
    )
    cpu, memory = [], []
    per_service = {name: {'cpu_percent': [], 'memory_mib': []} for name in services}
    previous = {}
    in_unix_segment = False
    unix_segments = 0
    for wall, stats in ticks:
        if not services or not all(stats.get(name) for name in services):
            continue
        is_cli = ['cpu_percent' in stats[name] for name in services]
        if all(is_cli):
            tick_cpu, tick_mem = {}, {}
            for name in services:
                stat = stats[name]
                percent = stat['cpu_percent']
                mem = stat['memory_bytes']
                if not math.isfinite(percent) or percent < 0 or not math.isfinite(mem) or mem < 0:
                    tick_cpu = {}
                    break
                tick_cpu[name] = percent
                tick_mem[name] = mem / 1024**2
            if len(tick_cpu) == len(services):
                cpu.append(sum(tick_cpu.values()))
                memory.append(sum(tick_mem.values()))
                for name in services:
                    per_service[name]['cpu_percent'].append(tick_cpu[name])
                    per_service[name]['memory_mib'].append(tick_mem[name])
                # Invalidate Unix cumulative baselines so the next Unix tick cannot
                # double-count CPU time across the already-reported CLI interval.
                previous.clear()
                in_unix_segment = False
            continue
        if any(is_cli):
            continue
        valid_counters = True
        for name in services:
            stat = stats[name]
            cpu_ns = stat.get('cpu_ns')
            mem = stat.get('memory_bytes')
            if cpu_ns is None or mem is None or cpu_ns < 0 or mem < 0:
                valid_counters = False
                break
            prev = previous.get(name)
            if prev is not None and wall <= prev[1]:
                valid_counters = False
                break
        if not valid_counters:
            continue
        tick_cpu, tick_mem = {}, {}
        all_rates_valid = True
        for name in services:
            stat = stats[name]
            prev = previous.get(name)
            if prev is None or stat['cpu_ns'] < prev[0]:
                all_rates_valid = False
                break
            percent = (stat['cpu_ns'] - prev[0]) / 1e9 / (wall - prev[1]) * 100
            if not math.isfinite(percent) or percent < 0:
                all_rates_valid = False
                break
            tick_cpu[name] = percent
            tick_mem[name] = stat['memory_bytes'] / 1024**2
        for name in services:
            previous[name] = (stats[name]['cpu_ns'], wall)
        if not in_unix_segment:
            unix_segments += 1
            in_unix_segment = True
        if all_rates_valid and len(tick_cpu) == len(services):
            cpu.append(sum(tick_cpu.values()))
            memory.append(sum(tick_mem.values()))
            for name in services:
                per_service[name]['cpu_percent'].append(tick_cpu[name])
                per_service[name]['memory_mib'].append(tick_mem[name])
    result = {'cpu_percent': cpu, 'memory_mib': memory}
    if include_per_service:
        result['per_service'] = per_service
        result['unix_segments'] = unix_segments
    return result


class ResourceSampler(threading.Thread):
    def __init__(self, services, window_file):
        super().__init__(daemon=True)
        self.services = services
        self.window_file = window_file
        self.finished = threading.Event()
        self.ticks = []
        self.errors = []

    def window_state(self):
        try:
            state = json.loads(self.window_file.read_text())['state']
        except FileNotFoundError:
            return None
        except (ValueError, KeyError, TypeError, OSError) as exc:
            self.errors.append(f'cannot read measurement window: {exc}')
            return 'done'
        return state

    def run(self):
        while not self.finished.is_set():
            state = self.window_state()
            if state == 'done':
                return
            if state != 'measuring':
                self.finished.wait(0.1)
                continue
            start = time.monotonic()
            try:
                stats = read_services_stats(self.services)
            except (OSError, subprocess.SubprocessError, KeyError, TypeError, ValueError) as exc:
                self.errors.append(str(exc))
                stats = {}
            if self.window_state() != 'measuring':
                return
            self.ticks.append((time.monotonic(), stats))
            self.finished.wait(max(0.0, 1 - (time.monotonic() - start)))

    def stop(self):
        self.finished.set()
        self.join()

    def summary(self):
        series = compute_contemporaneous_series(
            self.ticks, include_per_service=True, expected_services=self.services.keys()
        )
        fallback_ticks = sum(
            1
            for _, stats in self.ticks
            if stats and all(name in stats and 'cpu_percent' in stats[name] for name in self.services)
        )
        return {
            'source': 'docker_host_contemporaneous',
            'services': self.services,
            'ticks': len(self.ticks),
            'complete_ticks': len(series['cpu_percent']),
            'fallback_ticks': fallback_ticks,
            'unix_segments': series['unix_segments'],
            'errors': self.errors,
            'docker_stats_fallback_samples': sum(
                'cpu_percent' in stat for _, stats in self.ticks for stat in stats.values()
            ),
            'cpu_percent': distribution(series['cpu_percent']),
            'memory_mib': distribution(series['memory_mib']),
            'per_service': {
                name: {
                    'container_id': cid,
                    'cpu_percent': distribution(series['per_service'].get(name, {}).get('cpu_percent', [])),
                    'memory_mib': distribution(series['per_service'].get(name, {}).get('memory_mib', [])),
                }
                for name, cid in self.services.items()
            },
        }


def validate_resource_coverage(resource_summary, seconds):
    complete = resource_summary.get('complete_ticks', resource_summary['cpu_percent']['count'])
    if complete < 1:
        raise RuntimeError(f'no contemporaneous host resource samples: {resource_summary}')
    n_services = max(1, len(resource_summary.get('services') or {'reference': ''}))
    fb_ticks = resource_summary.get('fallback_ticks')
    if fb_ticks is None:
        fb_samples = resource_summary.get('docker_stats_fallback_samples', 0)
        fb_ticks = math.ceil(fb_samples / n_services) if fb_samples > 0 else 0
    all_cli_floor = max(1, math.ceil(0.6 * max(1, math.floor(seconds / 2.5))))
    if fb_ticks <= 0:
        expected = max(1, math.floor(seconds) - 1)
        min_complete = max(1, math.ceil(0.8 * expected))
    elif fb_ticks >= complete:
        min_complete = all_cli_floor
    else:
        segments = max(1, int(resource_summary.get('unix_segments', 1) or 1))
        rem = max(0.0, seconds - 2.5 * fb_ticks)
        expected_unix = max(0, math.floor(rem) - segments) if rem >= segments + 1 else 0
        min_complete = max(all_cli_floor, math.ceil(0.6 * fb_ticks + 0.8 * expected_unix))
    if complete < min_complete:
        raise RuntimeError(
            f'insufficient contemporaneous host resource samples: got {complete}, '
            f'need at least {min_complete} over {seconds}s: {resource_summary}'
        )
    return min_complete


def _is_finite_number(value):
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


def merge_sim_report(report, sim_report, seconds=None):
    rtf = sim_report.get('rtf') or {}
    hz = sim_report.get('gazebo_wall_hz') or {}
    min_samples = max(1, math.ceil(0.5 * math.floor(seconds))) if seconds is not None and seconds >= 2 else 1
    if rtf.get('count', 0) < min_samples or hz.get('count', 0) < min_samples:
        raise RuntimeError(
            f'missing Gazebo RTF ({rtf.get("count", 0)}) or camera source rate '
            f'({hz.get("count", 0)}) samples in sim-sample.json (need at least {min_samples})'
        )
    if seconds is not None:
        if not _is_finite_number(seconds) or seconds <= 0:
            raise RuntimeError(f'invalid requested duration {seconds!r} for sim coverage')
        coverage = sim_report.get('coverage')
        if not isinstance(coverage, dict):
            raise RuntimeError(f'missing Gazebo temporal coverage in sim-sample.json for {seconds}s window')
        elapsed_s = coverage.get('elapsed_s')
        tol = min(1.0, 0.1 * seconds)
        min_elapsed = max(0.0, seconds - tol)
        max_elapsed = seconds + max(5.0, 0.25 * seconds)
        if not _is_finite_number(elapsed_s) or elapsed_s <= 0 or elapsed_s < min_elapsed or elapsed_s > max_elapsed:
            raise RuntimeError(
                f'invalid Gazebo measurement window elapsed_s={elapsed_s!r} '
                f'(expected [{min_elapsed:.2f}s, {max_elapsed:.2f}s] for {seconds}s)'
            )
        for key, label, expected_count in (
            ('rtf', 'Gazebo RTF', rtf.get('count')),
            ('gazebo_wall_hz', 'Gazebo camera source rate', hz.get('count')),
        ):
            entry = coverage.get(key)
            if not isinstance(entry, dict):
                raise RuntimeError(f'missing {label} temporal coverage in sim-sample.json')
            span_s = entry.get('span_s')
            max_gap_s = entry.get('max_gap_s')
            last_gap_s = entry.get('last_gap_s')
            if not (_is_finite_number(span_s) and _is_finite_number(max_gap_s) and _is_finite_number(last_gap_s)):
                raise RuntimeError(f'invalid {label} temporal coverage in sim-sample.json: {entry}')
            if span_s < 0 or max_gap_s < 0 or last_gap_s < 0:
                raise RuntimeError(f'invalid negative {label} temporal coverage in sim-sample.json: {entry}')
            eps = 1e-4
            if last_gap_s > max_gap_s + eps or span_s > elapsed_s + eps or max_gap_s > elapsed_s + eps:
                raise RuntimeError(
                    f'inconsistent {label} temporal coverage in sim-sample.json: {entry} (elapsed_s={elapsed_s})'
                )
            entry_elapsed = entry.get('elapsed_s')
            if not _is_finite_number(entry_elapsed) or abs(entry_elapsed - elapsed_s) > eps:
                raise RuntimeError(
                    f'inconsistent {label} coverage elapsed_s={entry_elapsed!r} != {elapsed_s!r} in sim-sample.json'
                )
            entry_count = entry.get('count')
            if not isinstance(entry_count, int) or isinstance(entry_count, bool) or entry_count != expected_count:
                raise RuntimeError(
                    f'inconsistent {label} coverage count={entry_count!r} != {expected_count!r} in sim-sample.json'
                )
            start_gap = elapsed_s - span_s - last_gap_s
            if (
                span_s + last_gap_s > elapsed_s + 2 * eps
                or start_gap > max_gap_s + 2.5 * eps
                or (entry_count == 1 and span_s > eps)
                or (
                    entry_count >= 2
                    and (
                        (max_gap_s + 0.5 * eps) * (entry_count + 1) < elapsed_s - eps
                        or (max_gap_s + 0.5 * eps) * (entry_count - 1) < span_s - eps
                    )
                )
            ):
                raise RuntimeError(
                    f'physically inconsistent {label} temporal coverage in sim-sample.json: '
                    f'{entry} (elapsed_s={elapsed_s})'
                )
            if seconds >= 2:
                max_allowed_gap = max(3.0, min(5.0, 0.25 * seconds))
                min_span = 0.7 * seconds
                if max_gap_s > max_allowed_gap or last_gap_s > max_allowed_gap:
                    raise RuntimeError(
                        f'{label} stream stalled in sim-sample.json: max_gap={max_gap_s:.2f}s '
                        f'last_gap={last_gap_s:.2f}s (limit {max_allowed_gap:.2f}s)'
                    )
                if span_s < min_span:
                    raise RuntimeError(f'{label} stream span {span_s:.2f}s below {min_span:.2f}s in sim-sample.json')
        report['camera']['gazebo_coverage'] = coverage
    report['rtf'] = rtf
    report['camera']['gazebo_wall_hz'] = hz
    report['camera']['gazebo_topic'] = sim_report.get('gazebo_topic')


def enrich_report(report, resources, cancellation, ready_elapsed, launch_epoch, launch_elapsed):
    report['schema'] = 2
    report['sample_container_resources'] = {key: report[key] for key in ('cpu_percent', 'memory_mib')}
    report['resource_accounting'] = resources
    report['cpu_percent'] = resources['cpu_percent']
    report['memory_mib'] = resources['memory_mib']
    report['cancellation'] = cancellation
    timing = report['timing']
    first_armed = timing.get('first_armed_epoch_s')
    report['startup'] = {
        'container_up_to_sampler_ready_wall_s': ready_elapsed,
        'container_up_to_mission_launch_wall_s': launch_elapsed,
        'mission_launch_epoch_s': launch_epoch,
        'mission_launch_to_armed_wall_s': first_armed - launch_epoch if first_armed is not None else None,
        'mission_launch_to_hover_ready_wall_s': timing['hover_ready_epoch_s'] - launch_epoch,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--repeats', type=int, default=3)
    parser.add_argument('--warmup', type=float, default=30)
    parser.add_argument('--seconds', type=float, default=120)
    parser.add_argument('--headless', action='store_true')
    parser.add_argument('--output', help='Artifact directory; default is timestamped')
    args, launch = parser.parse_known_args()
    if (
        not math.isfinite(args.warmup)
        or not math.isfinite(args.seconds)
        or args.repeats < 1
        or args.seconds <= 0
        or args.warmup < 0
        or args.seconds + args.warmup > 180
    ):
        parser.error('use positive repeats/seconds and a total warmup+measurement <=180 seconds')
    timestamp = datetime.datetime.now(datetime.UTC).strftime('%Y%m%dT%H%M%SZ')
    directory = Path(args.output or ROOT / 'artifacts' / f'benchmark-{timestamp}').resolve()
    if not directory.is_relative_to(ROOT / 'artifacts'):
        parser.error("output must be under this checkout's artifacts directory")
    directory.mkdir(parents=True, exist_ok=True)
    relative = directory.relative_to(ROOT / 'artifacts')
    reports = []
    for index in range(args.repeats):
        trial = directory / f'trial-{index + 1}'
        # A previous run's readiness signal must never authorize takeoff.
        try:
            trial.mkdir()
        except FileExistsError:
            parser.error(f'trial already exists, choose a fresh output directory: {trial}')
        sim_sample_proc = None
        sample_proc = None
        mission = None
        attempt_started = False
        containers = {}
        compose = None
        env = None
        script_root = '/opt/reference'
        trial_id = uuid.uuid4().hex
        project_name = _checkout_project_name()
        with (trial / 'mission.log').open('w') as log:
            try:
                trial_start_wall = time.monotonic()
                attempt_started = True
                subprocess.run(
                    [str(DEMO_BIN), 'up' if args.headless else 'gui', 'benchmark', *launch],
                    cwd=ROOT,
                    check=True,
                    env=os.environ | {'REFERENCE_TRIAL_ID': trial_id, 'COMPOSE_PROJECT_NAME': project_name},
                )
                launch_data = json.loads((ROOT / '.runtime/launch.json').read_text())
                project_name = launch_data.get('project_name') or project_name
                compose = [str(DEMO_BIN), '_compose-ps']
                core_image = launch_data.get('core_image', 'reference-core:local')
                sim_image = launch_data.get('sim_image', 'reference-sim:local')
                env = os.environ | {
                    'COMPOSE_PROJECT_NAME': project_name,
                    'REFERENCE_CORE_IMAGE': core_image,
                    'REFERENCE_SIM_IMAGE': sim_image,
                    'REFERENCE_TRIAL_ID': trial_id,
                    'REFERENCE_UID': str(os.getuid()),
                    'REFERENCE_GID': str(os.getgid()),
                }
                script_root = (
                    '/workspace' if 'compose.platform-dev.yaml' in launch_data['overlays'] else '/opt/reference'
                )
                candidates = {svc: _current_service_container(compose, env, svc) for svc in SERVICES}
                if not all(candidates.values()):
                    raise RuntimeError('benchmark did not start both core and sim containers')
                identities = {}
                for svc, candidate in candidates.items():
                    identity = _inspect_owned_container(candidate, trial_id, project_name, expected_service=svc)
                    if identity is None:
                        raise RuntimeError('core or sim container changed outside benchmark before ownership check')
                    identities[svc] = identity
                containers = candidates
                output = Path('/artifacts') / relative / trial.name
                sim_sample_cmd = _container_exec(
                    containers['sim'],
                    script_root,
                    'benchmark_sim_sample.py',
                    '--ready-file',
                    f'{output}/sim-sampler-ready.json',
                    '--window-file',
                    f'{output}/measuring-window.json',
                    '--output',
                    f'{output}/sim-sample.json',
                    '--seconds',
                    str(args.seconds),
                )
                sample_cmd = _container_exec(
                    containers['core'],
                    script_root,
                    'benchmark_sample.py',
                    '--warmup',
                    str(args.warmup),
                    '--seconds',
                    str(args.seconds),
                    '--ready-file',
                    f'{output}/sampler-ready.json',
                    '--window-file',
                    f'{output}/measuring-window.json',
                    '--output',
                    f'{output}/sample.json',
                )
                with (
                    (trial / 'sim-sample.log').open('w') as sim_sample_log,
                    (trial / 'sample.log').open('w') as sample_log,
                ):
                    sim_sample_proc = subprocess.Popen(
                        sim_sample_cmd, cwd=ROOT, env=env, stdout=sim_sample_log, stderr=subprocess.STDOUT
                    )
                    sample_proc = subprocess.Popen(
                        sample_cmd, cwd=ROOT, env=env, stdout=sample_log, stderr=subprocess.STDOUT
                    )
                wait_for_samplers_ready(
                    [
                        (trial / 'sim-sampler-ready.json', sim_sample_proc, 'sim-sample.log'),
                        (trial / 'sampler-ready.json', sample_proc, 'sample.log'),
                    ]
                )
                ready_elapsed = time.monotonic() - trial_start_wall
                mission_launch_epoch_s = time.time()
                mission_launch_wall = time.monotonic()
                mission = subprocess.Popen(
                    _container_exec(containers['core'], script_root, 'run_mission.py'),
                    cwd=ROOT,
                    stdout=log,
                    stderr=subprocess.STDOUT,
                )
                resources = ResourceSampler(
                    {'core': containers['core'], 'sim': containers['sim']},
                    trial / 'measuring-window.json',
                )
                resources.start()
                try:
                    wait_for_samplers_complete(
                        sample_proc,
                        sim_sample_proc,
                        args.warmup + args.seconds + 180,
                        trial / 'measuring-window.json',
                        trial,
                    )
                finally:
                    resources.stop()
                if not _owns_containers(compose, env, containers):
                    raise RuntimeError('core or sim container changed outside benchmark')
                resource_summary = resources.summary()
                validate_resource_coverage(resource_summary, args.seconds)
                cancel_sent_wall = time.monotonic()
                subprocess.run(
                    _container_exec(containers['core'], script_root, 'run_mission.py', '--cancel'),
                    cwd=ROOT,
                    check=True,
                    timeout=15,
                )
                rc = mission.wait(timeout=80)
                cancel_to_landed_wall_s = time.monotonic() - cancel_sent_wall
                cancellation = verify_cancellation(rc, (trial / 'mission.log').read_text(), cancel_to_landed_wall_s)
                report = json.loads((trial / 'sample.json').read_text())
                sim_report = json.loads((trial / 'sim-sample.json').read_text())
                merge_sim_report(report, sim_report, seconds=args.seconds)
                enrich_report(
                    report,
                    resource_summary,
                    cancellation,
                    ready_elapsed,
                    mission_launch_epoch_s,
                    mission_launch_wall - trial_start_wall,
                )
                report['image_ids'] = {
                    'core': identities['core']['Image'],
                    'sim': identities['sim']['Image'],
                }
                report['image_id'] = identities['core']['Image']
                report['source'] = {
                    'commit': subprocess.check_output(['git', 'rev-parse', 'HEAD'], cwd=ROOT, text=True).strip(),
                    'dirty': bool(
                        subprocess.check_output(['git', 'status', '--porcelain'], cwd=ROOT, text=True).strip()
                    ),
                }
                report['launch'] = launch_data
                report['host'] = {
                    'platform': platform.platform(),
                    'logical_cpus': os.cpu_count(),
                    'cpu_model': next(
                        (
                            line.split(':', 1)[1].strip()
                            for line in Path('/proc/cpuinfo').read_text().splitlines()
                            if line.startswith('model name')
                        ),
                        'unknown',
                    ),
                }
                report['host']['render_nodes'] = [str(p) for p in Path('/dev/dri').glob('renderD*')]
                report['host']['gpu_counters'] = 'unavailable'
                try:
                    report['host']['pci_drivers'] = subprocess.check_output(['lspci', '-nnk'], text=True)
                except (FileNotFoundError, subprocess.CalledProcessError):
                    report['host']['pci_drivers'] = 'unavailable'
                report['safe_landing'] = True
                enriched = trial / 'enriched.json'
                enriched.write_text(json.dumps(report, indent=2))
                enriched.replace(trial / 'sample.json')
                reports.append(report)
                print(
                    f'trial {index + 1}: RTF p10={report["rtf"]["p10"]:.3f}, median={report["rtf"]["median"]:.3f}; CPU median={report["cpu_percent"]["median"]:.1f}%; RAM max={report["memory_mib"]["max"]:.0f} MiB; camera={report["camera"]["wall_hz"]:.1f} wall Hz',
                    flush=True,
                )
            finally:
                for proc in (sample_proc, sim_sample_proc):
                    if proc and proc.poll() is None:
                        proc.terminate()
                        try:
                            proc.wait(timeout=5)
                        except subprocess.TimeoutExpired:
                            proc.kill()
                            proc.wait()
                if attempt_started:
                    if not containers:
                        discovered = _discover_owned_trial_containers(trial_id, project_name)
                        if mission and mission.poll() is None:
                            mission.terminate()
                        if not discovered:
                            print(
                                'benchmark could not verify owned core/sim container identities; refusing teardown',
                                file=sys.stderr,
                                flush=True,
                            )
                        else:
                            for svc in ('core', 'sim'):
                                cid = discovered.get(svc)
                                if not cid:
                                    continue
                                with (trial / f'{svc}.log').open('w') as container_log:
                                    subprocess.run(
                                        ['docker', 'logs', cid],
                                        check=False,
                                        cwd=ROOT,
                                        env=env,
                                        stdout=container_log,
                                        stderr=subprocess.STDOUT,
                                    )
                                subprocess.run(['docker', 'stop', '-t', '10', cid], check=False, cwd=ROOT, env=env)
                                subprocess.run(['docker', 'rm', '-f', cid], check=False, cwd=ROOT, env=env)
                            if set(discovered) != set(SERVICES):
                                print(
                                    'partial startup: cleaned verified trial container(s), refusing teardown of missing/unverified service',
                                    file=sys.stderr,
                                    flush=True,
                                )
                    else:
                        # Attempt recovery on any failed sampling path before shutdown.
                        if mission and mission.poll() is None:
                            if _owns_service_container(compose, env, 'core', containers['core']):
                                try:
                                    subprocess.run(
                                        _container_exec(
                                            containers['core'],
                                            script_root,
                                            'run_mission.py',
                                            '--cancel',
                                        ),
                                        cwd=ROOT,
                                        check=True,
                                        timeout=15,
                                    )
                                    mission.wait(timeout=80)
                                except (subprocess.SubprocessError, RuntimeError):
                                    mission.terminate()
                            else:
                                mission.terminate()
                        for svc in ('core', 'sim'):
                            cid = containers[svc]
                            if _owns_service_container(compose, env, svc, cid, include_stopped=True):
                                with (trial / f'{svc}.log').open('w') as container_log:
                                    subprocess.run(
                                        ['docker', 'logs', cid],
                                        check=False,
                                        cwd=ROOT,
                                        env=env,
                                        stdout=container_log,
                                        stderr=subprocess.STDOUT,
                                    )
                                subprocess.run(['docker', 'stop', '-t', '10', cid], check=False, cwd=ROOT, env=env)
                                subprocess.run(['docker', 'rm', '-f', cid], check=False, cwd=ROOT, env=env)
                            else:
                                print(
                                    f'{svc} container changed outside benchmark; refusing teardown',
                                    file=sys.stderr,
                                    flush=True,
                                )
    write_summary(directory, reports)


def write_summary(directory, reports):
    (directory / 'summary.json').write_text(json.dumps({'schema': 2, 'trials': reports}, indent=2))
    lines = [
        '# Benchmark results',
        '',
        '| Trial | RTF p10 / median | CPU median | RAM max MiB | Camera wall Hz | Fresh camera Hz | Latency p95 ms | Cancel s |',
        '|---|---:|---:|---:|---:|---:|---:|---:|',
    ]
    for i, r in enumerate(reports, 1):
        camera = r['camera']
        p95 = camera['latency_wall_s']['p95']
        latency = f'{1000 * p95:.1f}' if p95 is not None else 'unavailable'
        lines.append(
            f'| {i} | {r["rtf"]["p10"]:.3f} / {r["rtf"]["median"]:.3f} | '
            f'{r["cpu_percent"]["median"]:.1f}% | {r["memory_mib"]["max"]:.0f} | '
            f'{camera["wall_hz"]:.1f} | {camera["fresh_wall_hz"]:.1f} | {latency} | '
            f'{r["cancellation"]["cancel_to_landed_wall_s"]:.2f} |'
        )
    (directory / 'summary.md').write_text('\n'.join(lines) + '\n')
    print(f'Evidence: {directory}')


if __name__ == '__main__':
    main()
