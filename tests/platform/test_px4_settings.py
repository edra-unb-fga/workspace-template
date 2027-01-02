"""PX4 must have the agreed settings before anything may fly."""

import contextlib
import json
import lzma
import os
import shutil
import signal
import subprocess
import time

import pytest

import edra_pytest
import px4_settings
import scenario

pytestmark = pytest.mark.sim
ROOT = edra_pytest.repo_root()
PINS = json.loads((ROOT / 'docker/pins.json').read_text())
SERIAL = ('UXRCE_DDS_CFG', 'SER_TEL2_BAUD')  # PX4 for a computer has no serial ports, so its list lacks them.

FAILSAFES = {
    'UXRCE_DDS_SYNCT': 0,
    'COM_OBL_RC_ACT': 4,
    'COM_OF_LOSS_T': 1,
    'COM_LOW_BAT_ACT': 2,
    'COM_DISARM_LAND': 2,
    'COM_DISARM_PRFLT': 10,
    'NAV_RCL_ACT': 3,
    'COM_RCL_EXCEPT': 0,
}
EVERY_SIMULATION = {'SDLOG_ROTATE': 100, 'COM_FAIL_ACT_T': 0, 'COM_ARM_WO_GPS': 1}
SUPERVISED = {
    'nobody': {'NAV_DLL_ACT': 0},
    'radio': {'NAV_DLL_ACT': 0},
    'ground_station': {'NAV_DLL_ACT': 3, 'COM_DLL_EXCEPT': 0},
}
GPS_SETTINGS = {
    'SYS_HAS_GPS': 1,
    'EKF2_GPS_CTRL': 7,
    'EKF2_EV_CTRL': 0,
}
X500 = {
    'MPC_XY_CRUISE': 5,
    'MPC_Z_V_AUTO_UP': 2,
    'MPC_Z_V_AUTO_DN': 1.5,
    'MPC_ACC_HOR': 3,
    'MPC_ACC_UP_MAX': 4,
    'MPC_ACC_DOWN_MAX': 3,
    'MPC_JERK_AUTO': 4,
    'MPC_TILTMAX_AIR': 45,
    'MPC_YAWRAUTO_MAX': 60,
    'MPC_YAWRAUTO_ACC': 20,
}
CASES = [(who, name) for who, extra in SUPERVISED.items() for name in X500 | FAILSAFES | extra]


def settings_for(supervisor='nobody'):
    return px4_settings.px4_settings(scenario.load_vehicle('x500') | {'supervisor': supervisor})


class FakePx4:
    """Answers like PX4 v1.18's own commands. Each look at the controller is one more round of it."""

    def __init__(self, values, on_round=None, topics=None):
        self.values = dict(values)
        self.rounds = 100
        self.on_round = on_round or {}
        self.topics = _good_gps_topics() if topics is None else topics

    def __call__(self, module, *args):
        if module == 'perf':
            self.rounds += 1
            self.values.update(self.on_round.get(self.rounds - 100, {}))
            return 0, f'mc_pos_control: cycle time: {self.rounds} events, 5us elapsed, 5.00us avg\n'
        if module == 'listener':
            return 0, _listener_text(args[0], self.topics[args[0]])
        assert (module, *args[:2]) == ('param', 'show', '-q')
        value = self.values.get(args[2])
        if value is None:
            return 1, ''
        return 0, value if isinstance(value, str) else f'{value:.4f}' if isinstance(value, float) else str(value)


@pytest.fixture
def record(tmp_path):
    path = tmp_path / 'record.json'
    path.write_text(json.dumps({'vehicle': scenario.load_vehicle('x500')}))
    return str(path)


@pytest.fixture
def running(monkeypatch):
    def start(on_round=None, **changed):
        wanted = [*settings_for(), *px4_settings.SIMULATION]
        fake = FakePx4({s.name: s.value for s in wanted} | changed, on_round)
        monkeypatch.setattr(px4_settings, 'px4', fake)
        return fake

    return start


@pytest.mark.parametrize('supervisor', SUPERVISED)
def test_the_x500_translates_to_the_agreed_settings(supervisor):
    settings = settings_for(supervisor)
    assert {s.name: s.value for s in settings} == X500 | FAILSAFES | SUPERVISED[supervisor]
    assert len(settings) == len({s.name for s in settings})
    assert all(s.what and s.meaning for s in settings)


def test_every_setting_has_the_type_that_px4_gives_it():
    """PX4 takes a whole number only for some settings. Its own list says which."""
    packed = (px4_settings.PX4_BIN.parent / 'etc/extras/parameters.json.xz').read_bytes()
    listed = json.loads(lzma.decompress(packed))['parameters']
    types = {p['name']: {'Int32': int, 'Float': float}[p['type']] for p in listed}
    settings = {
        s.name: type(s.value)
        for vehicle in (scenario.load_vehicle('x500'), scenario.load_vehicle('x500_vision'))
        for who in SUPERVISED
        for s in [*px4_settings.px4_settings(vehicle | {'supervisor': who}), *px4_settings.simulation_settings(vehicle)]
    } | {s.name: type(s.value) for s in px4_settings.DRONE if s.name not in SERIAL}
    assert settings == {name: types.get(name) for name in settings}


def test_the_file_for_a_drone_reads_like_one_that_qgroundcontrol_saved(capsys):
    name = 'x500_down'
    px4_settings.main(['file', name])
    lines = capsys.readouterr().out.splitlines()
    first = lines.index('# Vehicle-Id Component-Id Name Value Type') + 1
    assert all(line.startswith('#') for line in lines[:first])
    assert PINS['px4']['version'] in lines[0] and name in lines[0]
    loaded = {}
    # QGroundControl skips lines that start with # and splits the others into these five.
    for reason, line in zip(lines[first::2], lines[first + 1 :: 2], strict=True):
        vehicle, component, setting, value, kind = line.split('\t')
        assert reason.startswith('# ') and (vehicle, component) == ('1', '1')
        loaded[setting] = {'6': int, '9': float}[kind](value)
    agreed = px4_settings.px4_settings(scenario.load_vehicle(name))
    drone_only = {'UXRCE_DDS_CFG': 102, 'SER_TEL2_BAUD': 921600, 'MAN_OVERRIDE_SPD': 1.0}
    assert loaded == {s.name: s.value for s in agreed} | drone_only
    assert {s.name: type(s.value) for s in agreed}.items() <= {k: type(v) for k, v in loaded.items()}.items()
    # These are the pilot's choice on a drone.
    assert not (GPS_SETTINGS.keys() | {'COM_FAIL_ACT_T', 'COM_ARM_WO_GPS'}) & loaded.keys()
    # The simulator's own settings would harm a drone, and its tuning belongs to the frame.
    assert not [k for k in loaded if k.startswith(('SIM_', 'SENS_', 'MC_', 'CA_', 'BAT', 'MPC_THR_', 'MPC_XY_VEL_'))]


def test_a_file_for_an_unknown_vehicle_or_the_simulators_own_position_is_refused(capsys):
    for name, why in (('nowhere', 'Unknown vehicle'), ('x500_vision', 'Write position: {sources: [gps]}')):
        with pytest.raises(SystemExit) as stopped:
            px4_settings.main(['file', name])
        said = capsys.readouterr()
        assert stopped.value.code == 2 and said.out == '' and why in said.err
    with pytest.raises(scenario.ScenarioError, match=r'Write position: \{sources: \[gps\]\}'):
        scenario.on_drone({'vehicle': scenario.load_vehicle('x500_vision')})


def test_x500_vision_translates_to_vision_without_gps_settings():
    vehicle = scenario.load_vehicle('x500_vision')
    settings = {s.name: s.value for s in px4_settings.px4_settings(vehicle)}
    vision_expected = {
        'SYS_HAS_GPS': 0,
        'EKF2_GPS_CTRL': 0,
        'EKF2_EV_CTRL': 15,
        'EKF2_HGT_REF': 3,
        'EKF2_MAG_TYPE': 5,
    }
    assert settings == X500 | FAILSAFES | SUPERVISED['nobody'] | vision_expected
    sim_settings = {s.name: s.value for s in px4_settings.simulation_settings(vehicle)}
    assert sim_settings == EVERY_SIMULATION | {'SIM_GZ_EN_GPS': 0, 'SIM_GZ_EN_ODOM': 1}
    with pytest.raises(
        px4_settings.SettingsError, match=r"no PX4 settings are agreed for position\.sources \['lidar'\]"
    ):
        px4_settings.px4_settings(vehicle | {'position': {'sources': ['lidar']}})


def test_a_supervisor_without_agreed_settings_is_refused():
    with pytest.raises(px4_settings.SettingsError, match='no PX4 settings are agreed for pilot'):
        settings_for('pilot')


@pytest.mark.parametrize(('supervisor', 'name'), CASES)
def test_each_wrong_or_unknown_setting_blocks_and_is_named(supervisor, name):
    settings = settings_for(supervisor)
    right = {s.name: s.value for s in settings}
    px4_settings.check(settings, right)
    (setting,) = (s for s in settings if s.name == name)
    wrong = right[name] + 1
    with pytest.raises(px4_settings.SettingsError) as error:
        px4_settings.check(settings, right | {name: wrong})
    assert f'{setting.what} ({name}): asked for {right[name]:g} ' in str(error.value)
    assert f'PX4 has {wrong:g}' in str(error.value)
    assert str(error.value).count('asked for') == 1
    del right[name]
    with pytest.raises(px4_settings.SettingsError, match=rf'\({name}\).* PX4 does not know this setting'):
        px4_settings.check(settings, right)


def test_small_and_strange_differences():
    settings = settings_for()
    right = {s.name: s.value for s in settings}
    px4_settings.check(settings, right | {'MPC_ACC_HOR': 3.00004})  # PX4 rounds to four decimals
    for value in (3.001, float('nan')):
        with pytest.raises(px4_settings.SettingsError, match='MPC_ACC_HOR'):
            px4_settings.check(settings, right | {'MPC_ACC_HOR': value})


def test_startup_writes_every_setting_it_checks(running, capsys, record):
    running()
    px4_settings.main(['env', record])
    written = dict(line.removeprefix('PX4_PARAM_').split('=') for line in capsys.readouterr().out.splitlines())
    assert {name: float(value) for name, value in written.items()} == (
        X500 | FAILSAFES | SUPERVISED['nobody'] | EVERY_SIMULATION | GPS_SETTINGS | {'SENS_GPS0_DELAY': 0}
    )
    assert written['COM_LOW_BAT_ACT'] == '2' and written['COM_OF_LOSS_T'] == '1.0'
    px4_settings.main(['check', record])
    out = capsys.readouterr().out
    assert f'all {len(written)} agreed settings' in out
    assert 'PX4 reports GPS aiding active and global position valid' in out


@pytest.mark.parametrize(
    ('changed', 'message'),
    [
        ({'COM_LOW_BAT_ACT': 3}, 'reaction to a critical battery (COM_LOW_BAT_ACT): asked for 2 (Land), but PX4 has 3'),
        ({'NAV_DLL_ACT': None}, 'reaction to losing the ground station (NAV_DLL_ACT)'),
        ({'MPC_ACC_HOR': '?'}, "cannot read sideways acceleration (MPC_ACC_HOR) from PX4: '?'"),
        ({'MPC_ACC_HOR': 'nan'}, "cannot read sideways acceleration (MPC_ACC_HOR) from PX4: 'nan'"),
    ],
)
def test_a_failed_check_stops_startup_with_labelled_lines(running, capsys, record, changed, message):
    running(**changed)
    with pytest.raises(SystemExit) as stop:
        px4_settings.main(['check', record])
    error = capsys.readouterr().err
    assert stop.value.code == 1 and message in error
    assert all(line.startswith(px4_settings.ERROR_LABEL) for line in error.splitlines())


@pytest.mark.parametrize('late', [1, 2, 3])
def test_a_change_by_px4_itself_is_seen(running, late):
    running(on_round={late: {'MPC_ACC_HOR': 4.5}})
    assert px4_settings.read_settled(settings_for())['MPC_ACC_HOR'] == 4.5


def test_px4_that_never_settles_blocks(running):
    fake = running(on_round={n: {'MPC_ACC_HOR': 10.0 + n} for n in range(10_000)})
    with pytest.raises(px4_settings.SettingsError, match='still changes'):
        px4_settings.read_settled(settings_for(), timeout=0.2)
    fake.on_round = {}
    fake.rounds = 0
    px4_settings.read_settled(settings_for(), timeout=0.2)


@pytest.mark.parametrize(
    ('answer', 'message'),
    [('mc_pos_control: cycle time: 7 events, 0us elapsed', 'stands still'), ('', 'is not running')],
)
def test_a_controller_that_does_not_run_blocks(running, monkeypatch, answer, message):
    fake = running()
    monkeypatch.setattr(px4_settings, 'px4', lambda module, *a: (0, answer) if module == 'perf' else fake(module, *a))
    with pytest.raises(px4_settings.SettingsError, match=message):
        px4_settings.read_settled(settings_for(), timeout=0.1)


def test_px4_that_is_not_running_blocks(monkeypatch):
    monkeypatch.setattr(px4_settings, 'px4', lambda *_: (255, 'ERROR [px4] PX4 server not running\n'))
    with pytest.raises(px4_settings.SettingsError, match=r'cannot read .* PX4 server not running'):
        px4_settings.read(settings_for())


def test_px4_that_dies_while_the_controller_is_watched_is_named(running, monkeypatch):
    fake = running()
    gone = (255, 'ERROR [px4] PX4 server not running\n')
    monkeypatch.setattr(px4_settings, 'px4', lambda module, *a: gone if module == 'perf' else fake(module, *a))
    with pytest.raises(px4_settings.SettingsError, match=r'PX4 gave no answer .* PX4 server not running'):
        px4_settings.read_settled(settings_for())


def test_px4_that_does_not_answer_blocks(monkeypatch, tmp_path):
    monkeypatch.setattr(px4_settings, 'PX4_BIN', tmp_path)
    with pytest.raises(px4_settings.SettingsError, match='cannot ask PX4'):
        px4_settings.read(settings_for())


# Stands in for every program that the startup script runs. $FAKE holds what happened.
FAKE_PROGRAM = r"""#!/usr/bin/env bash
note() {
  echo "$*" >> "$FAKE/events"
  if [[ -e "$FAKE/reference-sim-ready" ]]; then echo 'ready too early' >> "$FAKE/events"; fi
}
case "${0##*/} $*" in
  'px4 '*)
    note PX4
    echo "$PX4_SIM_MODEL $PX4_SYS_AUTOSTART" > "$FAKE/model"
    env | sed -n 's/^PX4_PARAM_//p' > "$FAKE/settings"
    if [[ "$PROBLEM" == 'PX4 dies' ]]; then exit 1; fi
    if [[ "$PROBLEM" == 'script hangs' ]]; then sleep 1000; fi
    # Its startup script goes on after the controller has started, and has the last word.
    bash -c 'touch "$FAKE/controller"; sleep 0.4; if [[ "$PROBLEM" == "wrong value" ]]; then echo COM_LOW_BAT_ACT=3 >> "$FAKE/settings"; fi'
    exec sleep 1000;;
  'px4-param show -q '*) note read; sed -n "s/^$3=//p" "$FAKE/settings" | tail -1 | grep .;;
  'px4-perf '*) echo "mc_pos_control: cycle time: ${EPOCHREALTIME/./} events, 5us elapsed";;
  'px4-mc_pos_control status') [[ -e "$FAKE/controller" ]];;
  'px4-uxrce_dds_client status') if grep -q agent "$FAKE/events"; then echo 'Running, connected'; fi;;
  'pgrep '*) # does not work the first time
    if mkdir "$FAKE/pgrep-failed" 2>/dev/null; then exit 3; fi
    exec /usr/bin/pgrep "$@";;
  'MicroXRCEAgent '*) if [[ "$PROBLEM" != 'no link' ]]; then note agent; fi; exec sleep 1000;;
  'ros2 topic list '*) echo /clock; if [[ -e "$FAKE/topics" ]]; then cat "$FAKE/topics"; fi;;
  *) exec sleep 1000;; # Gazebo and the bridges
esac
"""


@pytest.fixture
def startup(tmp_path):
    """Runs the real docker/entrypoint-sim.sh with fake programs, in a folder of its own."""
    fake, root = tmp_path / 'fake', tmp_path / 'root'
    for name in ('docker', 'tools/bin'):
        shutil.copytree(ROOT / name, root / name)
    for name in ('px4_settings.py', 'platform_meta.py'):  # the last one with a development build
        shutil.copy2(ROOT / 'tools' / name, root / 'tools')
    for folder in ('px4/bin', 'px4/rootfs'):
        (fake / folder).mkdir(parents=True)
    programs = [root / 'tools/bin' / name for name in ('gz', 'ros2', 'pgrep', 'MicroXRCEAgent')]
    modules = ('px4', 'px4-param', 'px4-perf', 'px4-mc_pos_control', 'px4-uxrce_dds_client')
    for path in [*programs, *(fake / 'px4/bin' / name for name in modules)]:
        path.write_text(FAKE_PROGRAM)
        path.chmod(0o755)
    (fake / 'topics.json').write_text(json.dumps(_good_gps_topics()))
    listener = fake / 'px4/bin/px4-listener'
    listener.write_text(
        '#!/usr/bin/env python3\n'
        'import json, os, sys\n'
        'topics = json.loads(open(os.environ["FAKE"] + "/topics.json").read())\n'
        'fields = topics[sys.argv[1]]\n'
        'if fields is None:\n'
        '    print("never published")\n'
        'else:\n'
        '    print(f"TOPIC: {sys.argv[1]}")\n'
        '    for k, v in fields.items():\n'
        '        print(f"    {k}: {v}")\n'
    )
    listener.chmod(0o755)
    (root / 'tools/bridge.py').write_text('import time\ntime.sleep(1000)\n')
    (root / 'tools/prepare_sim.py').write_text(
        'import pathlib\n'
        f'assets = pathlib.Path("{fake}/reference-assets")\n'
        'assets.mkdir()\n'
        """(assets / 'resolved.json').write_text('{"resource_paths": []}')\n"""
        'print(__file__)\n'
    )
    script = root / 'docker/entrypoint-sim.sh'
    places = {
        '/opt/px4/build/px4_sitl_default': f'{fake}/px4',
        '/opt/reference/platform-meta.json': f'{fake}/none',
        '/run/reference/scenario.json': f'{fake}/scenario.json',
        '/tmp/reference-': f'{fake}/reference-',
        'sleep 0.5': 'sleep 0.05',
    }
    text = script.read_text()
    for old, new in places.items():
        assert old in text, old
        text = text.replace(old, new)
    script.write_text(text)
    settings = root / 'tools/px4_settings.py'
    settings.write_text(settings.read_text().replace('/opt/px4/build/px4_sitl_default', f'{fake}/px4'))
    vehicle = scenario.load_vehicle('x500')
    record = {'vehicle': vehicle, 'world': 'default', 'graphics': {'rviz': False}}
    (fake / 'scenario.json').write_text(json.dumps(record))
    (fake / 'events').touch()
    ready = fake / 'reference-sim-ready'
    ready.touch()  # left behind by an earlier start

    def run(problem='', **env):
        env = os.environ | {'REFERENCE_PLATFORM_ROOT': str(root), 'FAKE': str(fake), 'PROBLEM': problem} | env
        env['EDRA_SKIP_DEV_OVERLAY'] = '1'  # Its check needs tools that this folder does not have.
        with (fake / 'output').open('w') as output:
            process = subprocess.Popen(['bash', script], env=env, stdout=output, stderr=output, start_new_session=True)
        try:
            deadline = time.monotonic() + 30
            while process.poll() is None and not (ready.exists() and 'agent' in (fake / 'events').read_text()):
                assert time.monotonic() < deadline, (fake / 'output').read_text()
                time.sleep(0.02)
            run.ready = ready.exists()
        finally:
            with contextlib.suppress(ProcessLookupError):
                os.killpg(process.pid, signal.SIGKILL)
            code = process.wait()
        run.events = (fake / 'events').read_text().splitlines()
        run.output = (fake / 'output').read_text()
        return code

    run.script, run.fake, run.record = script, fake, record
    return run


def test_startup_lets_ros_reach_px4_only_after_the_check(startup):
    startup(PX4_PARAM_MPC_Z_VEL_ALL='2', PX4_PARAM_MPC_ACC_HOR='9')
    assert startup.ready, startup.output
    assert 'PX4 has all 26 agreed settings' in startup.output
    assert 'PX4 reports GPS aiding active and global position valid' in startup.output
    assert startup.events.count('agent') == 1 and startup.events[-1] == 'agent'
    assert startup.events.count('read') >= 2 * 26 and 'ready too early' not in startup.events
    # Settings from outside would reach PX4 unchecked.
    assert (
        'Ignored PX4 settings from the environment: PX4_PARAM_MPC_ACC_HOR PX4_PARAM_MPC_Z_VEL_ALL\n' in startup.output
    )
    written = (startup.fake / 'settings').read_text()
    assert 'MPC_Z_VEL_ALL' not in written and 'MPC_ACC_HOR=3.0\n' in written


def test_the_numbers_model_and_airframe_of_the_run_record_reach_px4(startup):
    vehicle = startup.record['vehicle'] | {
        'simulation': startup.record['vehicle']['simulation'] | {'model': 'my_drone', 'airframe': 4002}
    }
    vehicle['limits'] = vehicle['limits'] | {'climb_speed_m_s': 1.25}
    (startup.fake / 'scenario.json').write_text(json.dumps(startup.record | {'vehicle': vehicle}))
    startup()
    assert startup.ready, startup.output
    assert 'MPC_Z_V_AUTO_UP=1.25\n' in (startup.fake / 'settings').read_text()
    assert (startup.fake / 'model').read_text() == 'gz_my_drone 4002\n'


@pytest.mark.parametrize('complete', [False, True])
def test_startup_waits_for_every_camera_topic(startup, complete):
    vehicle = scenario.load_vehicle('x500_depth')
    (startup.fake / 'scenario.json').write_text(json.dumps(startup.record | {'vehicle': vehicle}))
    (startup.fake / 'reference-bridge.yaml').write_text('there')
    text = startup.script.read_text()
    # The script removes what an earlier start left, and the fake bridge writes nothing.
    text = text.replace(f'rm -rf {startup.fake}/reference-bridge.yaml', 'rm -rf')
    assert 'SECONDS + 90' in text
    startup.script.write_text(text.replace('SECONDS + 90', 'SECONDS + 3'))
    camera = vehicle['cameras']['camera']
    topics = sorted(value for field, value in camera.items() if field.endswith('_topic'))
    assert len(topics) == 4
    (startup.fake / 'topics').write_text('\n'.join(topics if complete else topics[1:]) + '\n')
    startup()
    assert startup.ready is complete, startup.output
    missing = f'Simulator bridges did not become ready (missing: {topics[0]})'
    assert (missing in startup.output) is not complete


@pytest.mark.parametrize(
    ('problem', 'reason'),
    [
        ('wrong value', '  reaction to a critical battery (COM_LOW_BAT_ACT): asked for 2 (Land), but PX4 has 3'),
        ('PX4 dies', 'PX4 stopped. tools/demo logs shows its output'),
        ('script hangs', 'PX4 did not finish its startup script'),
        ('no link', 'PX4 did not connect to ROS (MicroXRCEAgent)'),
    ],
)
def test_startup_stops_and_says_why(startup, problem, reason):
    if problem in ('script hangs', 'no link'):  # do not wait for 90 s
        text = startup.script.read_text()
        assert '{1..180}' in text
        startup.script.write_text(text.replace('{1..180}', '{1..20}'))
    assert startup(problem) == 1, startup.output
    assert f'{px4_settings.ERROR_LABEL}{reason}\n' in startup.output
    assert not startup.ready and 'agent' not in startup.events and 'ready too early' not in startup.events


def test_an_old_ready_file_is_gone_even_if_startup_stops_at_once(startup):
    assert startup(EDRA_SERVICE='wrong') == 2, startup.output
    assert not startup.ready


def _listener_text(topic, fields):
    if fields is None:
        return 'never published\n'
    body = '\n'.join(f'    {key}: {value}' for key, value in fields.items())
    return f'TOPIC: {topic}\n {topic}\n{body}\n'


def _good_gps_topics():
    return {
        'estimator_status_flags': {
            'cs_gnss_pos': True,
            'cs_gnss_vel': True,
            'cs_ev_pos': False,
            'cs_ev_hgt': False,
            'cs_ev_vel': False,
            'cs_ev_yaw': False,
        },
        'vehicle_local_position': {
            'xy_valid': True,
            'z_valid': True,
            'v_xy_valid': True,
            'v_z_valid': True,
            'xy_global': True,
            'z_global': True,
        },
        'failsafe_flags': {
            'global_position_invalid': False,
            'local_position_invalid': False,
            'local_altitude_invalid': False,
            'local_velocity_invalid': False,
        },
    }


def _good_vision_topics():
    return {
        'estimator_status_flags': {
            'cs_ev_pos': True,
            'cs_ev_hgt': True,
            'cs_ev_vel': True,
            'cs_ev_yaw': True,
            'cs_gnss_pos': False,
            'cs_gnss_vel': False,
            'cs_gps_hgt': False,
            'cs_gnss_yaw': False,
            'cs_aux_gpos': False,
        },
        'vehicle_local_position': {
            'xy_valid': True,
            'z_valid': True,
            'v_xy_valid': True,
            'v_z_valid': True,
            'xy_global': False,
            'z_global': False,
        },
        'failsafe_flags': {
            'global_position_invalid': True,
            'global_position_invalid_relaxed': True,
            'local_position_invalid': False,
            'local_altitude_invalid': False,
            'local_velocity_invalid': False,
        },
        'sensor_gps': None,
        'vehicle_gps_position': None,
        'vehicle_global_position': None,
    }


def test_vision_aiding_check_passes_when_px4_reports_vision_without_gps(monkeypatch):
    topics = _good_vision_topics()

    def fake_px4(module, *args):
        assert module == 'listener' and args[1:] == ('-n', '1')
        return 0, _listener_text(args[0], topics[args[0]])

    monkeypatch.setattr(px4_settings, 'px4', fake_px4)
    px4_settings.check_vision_aiding(timeout=0.2)


@pytest.mark.parametrize(
    ('topic', 'patch', 'match'),
    [
        ('estimator_status_flags', {'cs_ev_pos': False}, 'vision aiding not active'),
        ('estimator_status_flags', {'cs_ev_hgt': False}, 'vision aiding not active'),
        ('estimator_status_flags', {'cs_ev_vel': False}, 'vision aiding not active'),
        ('estimator_status_flags', {'cs_ev_yaw': False}, 'vision aiding not active'),
        ('estimator_status_flags', {'cs_gnss_pos': True}, 'fusing GPS or global position'),
        ('estimator_status_flags', {'cs_gnss_vel': True}, 'fusing GPS or global position'),
        ('estimator_status_flags', {'cs_gps_hgt': True}, 'fusing GPS or global position'),
        ('estimator_status_flags', {'cs_gnss_yaw': True}, 'fusing GPS or global position'),
        ('estimator_status_flags', {'cs_aux_gpos': True}, 'fusing GPS or global position'),
        ('vehicle_local_position', {'xy_global': True}, 'global local-position reference'),
        ('vehicle_local_position', {'z_global': True}, 'global local-position reference'),
        ('vehicle_local_position', {'xy_valid': False}, 'local position not valid'),
        ('failsafe_flags', {'global_position_invalid': False}, 'reports a valid global position'),
        ('failsafe_flags', {'global_position_invalid_relaxed': False}, 'reports a valid global position'),
        ('estimator_status_flags', {'cs_gnss_pos': None}, 'GNSS flags missing or not False'),
        ('vehicle_local_position', {'xy_global': None}, 'xy_global/z_global missing or not False'),
        ('failsafe_flags', {'local_position_invalid': True}, 'invalid local position'),
        ('sensor_gps', {'fix_type': 3}, 'published sensor_gps'),
        ('vehicle_gps_position', {'fix_type': 3}, 'published vehicle_gps_position'),
        ('vehicle_global_position', {'timestamp': 100}, 'lat_lon_valid/alt_valid missing or not False'),
        ('vehicle_global_position', {'lat_lon_valid': False, 'alt_valid': 'false'}, 'alt_valid missing or not False'),
        ('vehicle_global_position', {'lat_lon_valid': True, 'alt_valid': False}, 'valid vehicle_global_position'),
        ('vehicle_global_position', {'lat_lon_valid': False, 'alt_valid': True}, 'valid vehicle_global_position'),
    ],
)
def test_vision_aiding_check_fails_when_px4_reports_gps_global_or_no_vision(monkeypatch, topic, patch, match):
    topics = _good_vision_topics()
    topics[topic] = (topics[topic] or {}) | patch

    def fake_px4(module, *args):
        assert module == 'listener'
        return 0, _listener_text(args[0], topics[args[0]])

    monkeypatch.setattr(px4_settings, 'px4', fake_px4)
    with pytest.raises(px4_settings.SettingsError, match=match):
        px4_settings.check_vision_aiding(timeout=0.05)


def test_vision_aiding_check_allows_invalid_vehicle_global_position(monkeypatch):
    topics = _good_vision_topics()
    topics['vehicle_global_position'] = {'lat_lon_valid': False, 'alt_valid': False}
    monkeypatch.setattr(px4_settings, 'px4', lambda module, *args: (0, _listener_text(args[0], topics[args[0]])))
    px4_settings.check_vision_aiding(timeout=0.1)


def test_gps_aiding_check_passes_when_px4_reports_gps(monkeypatch):
    topics = _good_gps_topics()
    monkeypatch.setattr(px4_settings, 'px4', lambda module, *args: (0, _listener_text(args[0], topics[args[0]])))
    px4_settings.check_gps_aiding(timeout=0.2)


@pytest.mark.parametrize(
    ('topic', 'patch', 'match'),
    [
        ('estimator_status_flags', {'cs_gnss_pos': False}, 'GPS aiding not active'),
        ('estimator_status_flags', {'cs_gnss_vel': False}, 'GPS aiding not active'),
        ('vehicle_local_position', {'xy_global': False}, 'local/global position not valid'),
        ('vehicle_local_position', {'z_global': False}, 'local/global position not valid'),
        ('vehicle_local_position', {'xy_valid': False}, 'local/global position not valid'),
        ('failsafe_flags', {'global_position_invalid': True}, 'failsafe_flags still reports invalid position'),
        ('failsafe_flags', {'local_position_invalid': True}, 'failsafe_flags still reports invalid position'),
    ],
)
def test_gps_aiding_check_fails_when_px4_lacks_gps(monkeypatch, topic, patch, match):
    topics = _good_gps_topics()
    topics[topic] = topics[topic] | patch
    monkeypatch.setattr(px4_settings, 'px4', lambda module, *args: (0, _listener_text(args[0], topics[args[0]])))
    with pytest.raises(px4_settings.SettingsError, match=match):
        px4_settings.check_gps_aiding(timeout=0.05)


@pytest.mark.parametrize('source', ['gps', 'vision'])
def test_a_topic_that_px4_announced_but_did_not_send_yet_is_asked_again(monkeypatch, source):
    topics = _good_gps_topics() if source == 'gps' else _good_vision_topics()
    asked = []

    def slow_px4(module, topic, *args):
        asked.append(topic)
        if asked.count(topic) == 1 and topics[topic]:
            return 0, f'\nTOPIC: {topic}\n'
        return 0, _listener_text(topic, topics[topic])

    monkeypatch.setattr(px4_settings, 'px4', slow_px4)
    check = px4_settings.check_gps_aiding if source == 'gps' else px4_settings.check_vision_aiding
    check(timeout=5)
    assert asked.count('estimator_status_flags') == 2
    monkeypatch.setattr(px4_settings, 'px4', lambda module, topic, *args: (0, f'\nTOPIC: {topic}\n'))
    with pytest.raises(px4_settings.SettingsError, match='estimator_status_flags not yet published'):
        check(timeout=0.05)


def test_startup_blocks_gps_vehicle_when_px4_is_not_fusing_gps(startup):
    topics = _good_gps_topics()
    topics['estimator_status_flags']['cs_gnss_pos'] = False
    (startup.fake / 'topics.json').write_text(json.dumps(topics))
    settings = startup.fake.parent / 'root/tools/px4_settings.py'
    settings.write_text(settings.read_text().replace('SETTLE_TIMEOUT_S = 30.0', 'SETTLE_TIMEOUT_S = 0.2'))
    assert startup() == 1 and not startup.ready
    assert 'agent' not in startup.events
    assert 'GPS aiding not active' in startup.output


@pytest.mark.parametrize('gps_leaked', [False, True])
def test_startup_checks_vision_reports_before_agent_connects(startup, gps_leaked):
    vehicle = scenario.load_vehicle('x500_vision')
    (startup.fake / 'scenario.json').write_text(json.dumps(startup.record | {'vehicle': vehicle}))
    topics = _good_vision_topics()
    if gps_leaked:
        topics['estimator_status_flags']['cs_gnss_pos'] = True
    (startup.fake / 'topics.json').write_text(json.dumps(topics))
    listener = startup.fake / 'px4/bin/px4-listener'
    listener.write_text(
        '#!/usr/bin/env python3\n'
        'import json, os, sys\n'
        'topics = json.loads(open(os.environ["FAKE"] + "/topics.json").read())\n'
        'fields = topics[sys.argv[1]]\n'
        'if fields is None:\n'
        '    print("never published")\n'
        'else:\n'
        '    print(f"TOPIC: {sys.argv[1]}")\n'
        '    for k, v in fields.items():\n'
        '        print(f"    {k}: {v}")\n'
    )
    listener.chmod(0o755)
    code = startup()
    if gps_leaked:
        assert code == 1 and not startup.ready
        assert 'agent' not in startup.events
        assert 'fusing GPS or global position' in startup.output
    else:
        assert startup.ready, startup.output
        assert 'PX4 has all 29 agreed settings' in startup.output
        assert 'PX4 reports vision aiding active, no GPS and no global position' in startup.output
        assert startup.events[-1] == 'agent'


def _vision_flight_streams(times=(10.0, 12.0, 14.0, 16.0, 18.0, 20.0)):
    est = [
        {
            't': t,
            **dict.fromkeys(px4_settings.VISION_REQUIRED_ESTIMATOR, True),
            **dict.fromkeys(px4_settings.VISION_FORBIDDEN_ESTIMATOR, False),
        }
        for t in times
    ]
    pos = [{'t': t, **dict.fromkeys(px4_settings.VISION_FORBIDDEN_LOCAL, False)} for t in times]
    fs = [{'t': t, **dict.fromkeys(px4_settings.VISION_REQUIRED_FAILSAFE, True)} for t in times]
    return est, pos, fs


def test_check_vision_flight_passes_within_max_gap():
    est = _vision_flight_streams((13.5, 16.5))[0]
    _, pos, fs = _vision_flight_streams((12.5, 15.0, 17.5))
    assert px4_settings.check_vision_flight(est, pos, fs, 10.0, 20.0) == []


def test_two_lost_estimator_messages_in_a_row_are_not_a_gap():
    every_second = [10.0 + i for i in range(11)]
    est = _vision_flight_streams([t for t in every_second if t not in (14.0, 15.0)])[0]
    _, pos, fs = _vision_flight_streams()
    assert px4_settings.check_vision_flight(est, pos, fs, 10.0, 20.0) == []


@pytest.mark.parametrize('stream_idx', [0, 1, 2])
@pytest.mark.parametrize(
    ('times', 'match'),
    [
        ((), 'no samples during flight'),
        ((15.0,), 'gap at start'),
        # Just above the limit of the estimator (3.5 s), then just above that of the others (2.5 s).
        ((13.6, 15.0, 17.5, 19.5), 'gap at start'),
        ((10.5, 12.0, 15.6, 17.0, 19.5), 'gap during flight'),
        ((10.5, 13.0, 15.5, 16.4), 'gap at end'),
        ((10.5, 12.5, 12.0, 14.5, 17.0, 19.0), 'timestamps moved backwards'),
        ((10.5, float('nan'), 15.0, 19.0), 'non-finite timestamp'),
    ],
)
def test_check_vision_flight_rejects_gaps_and_bad_timestamps(stream_idx, times, match):
    streams = list(_vision_flight_streams())
    streams[stream_idx] = _vision_flight_streams(times)[stream_idx]
    failures = px4_settings.check_vision_flight(*streams, 10.0, 20.0)
    assert any(match in item for item in failures), failures


@pytest.mark.parametrize('stream_idx', [1, 2])
@pytest.mark.parametrize('times', [(12.6, 15.0, 17.5, 19.5), (10.5, 12.0, 14.6, 17.0, 19.5), (10.5, 13.0, 15.5, 17.4)])
def test_the_faster_streams_have_the_tighter_limit(stream_idx, times):
    streams = list(_vision_flight_streams())
    streams[stream_idx] = _vision_flight_streams(times)[stream_idx]
    assert any('limit 2.5 s' in item for item in px4_settings.check_vision_flight(*streams, 10.0, 20.0))


@pytest.mark.parametrize(
    ('stream_idx', 'patch', 'expected'),
    [
        (0, {'cs_ev_pos': False}, 'vision aiding'),
        (0, {'cs_ev_vel': False}, 'vision aiding'),
        (0, {'cs_gnss_pos': True}, 'no GPS'),
        (1, {'xy_global': True}, 'no global position'),
        (2, {'global_position_invalid': False}, 'no global position'),
        (2, {'global_position_invalid_relaxed': False}, 'no global position'),
    ],
)
def test_check_vision_flight_rejects_bad_flags(stream_idx, patch, expected):
    streams = list(_vision_flight_streams())
    streams[stream_idx][2] = streams[stream_idx][2] | patch
    assert expected in px4_settings.check_vision_flight(*streams, 10.0, 20.0)
