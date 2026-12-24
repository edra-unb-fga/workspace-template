"""PX4 must have the agreed settings before anything may fly."""

import pytest

import edra_pytest
import px4_settings
import yamlio

pytestmark = pytest.mark.sim

FAILSAFES = {
    'COM_OBL_RC_ACT': 4,
    'COM_OF_LOSS_T': 1,
    'COM_LOW_BAT_ACT': 2,
    'COM_DISARM_LAND': 2,
    'COM_DISARM_PRFLT': 10,
    'COM_ARM_WO_GPS': 1,
}
SUPERVISED = {
    'nobody': {'COM_FAIL_ACT_T': 0, 'NAV_DLL_ACT': 0},
    'radio': {'NAV_RCL_ACT': 3, 'COM_RCL_EXCEPT': 0, 'NAV_DLL_ACT': 0},
    'ground_station': {'NAV_DLL_ACT': 3, 'COM_DLL_EXCEPT': 0},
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
    return px4_settings.px4_settings(px4_settings.load_vehicle() | {'supervisor': supervisor})


class FakePx4:
    """Answers like PX4 v1.18's own commands. Each look at the controller is one more round of it."""

    def __init__(self, values, on_round=None):
        self.values = dict(values)
        self.rounds = 100
        self.on_round = on_round or {}

    def __call__(self, module, *args):
        if module == 'perf':
            self.rounds += 1
            self.values.update(self.on_round.get(self.rounds - 100, {}))
            return 0, f'mc_pos_control: cycle time: {self.rounds} events, 5us elapsed, 5.00us avg\n'
        assert (module, *args[:2]) == ('param', 'show', '-q')
        value = self.values.get(args[2])
        if value is None:
            return 1, ''
        return 0, value if isinstance(value, str) else f'{value:.4f}' if isinstance(value, float) else str(value)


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


def test_startup_writes_every_setting_it_checks(running, capsys):
    running()
    px4_settings.main(['env'])
    written = dict(line.removeprefix('PX4_PARAM_').split('=') for line in capsys.readouterr().out.splitlines())
    assert {name: float(value) for name, value in written.items()} == X500 | FAILSAFES | SUPERVISED['nobody'] | {
        'UXRCE_DDS_SYNCT': 0
    }
    px4_settings.main(['check'])
    assert f'all {len(written)} agreed settings' in capsys.readouterr().out


@pytest.mark.parametrize(
    ('changed', 'message'),
    [
        ({'COM_LOW_BAT_ACT': 3}, 'reaction to a critical battery (COM_LOW_BAT_ACT): asked for 2 (Land), but PX4 has 3'),
        ({'NAV_DLL_ACT': None}, 'reaction to losing the ground station (NAV_DLL_ACT)'),
        ({'MPC_ACC_HOR': '?'}, "cannot read sideways acceleration (MPC_ACC_HOR) from PX4: '?'"),
    ],
)
def test_a_failed_check_stops_startup_with_labelled_lines(running, capsys, changed, message):
    running(**changed)
    with pytest.raises(SystemExit) as stop:
        px4_settings.main(['check'])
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


def test_px4_that_does_not_answer_blocks(monkeypatch, tmp_path):
    monkeypatch.setattr(px4_settings, 'PX4_BIN', tmp_path)
    with pytest.raises(px4_settings.SettingsError, match='cannot ask PX4'):
        px4_settings.read(settings_for())


def edit(**changes):
    vehicle = yamlio.load_unique((edra_pytest.repo_root() / 'vehicles/x500.yaml').read_text())
    limits = vehicle['limits'] | changes.pop('limits', {})
    return {k: v for k, v in (vehicle | {'limits': limits} | changes).items() if v is not None}


@pytest.mark.parametrize(
    ('changes', 'message'),
    [
        ({'supervisor': 'radio'}, 'supervisor: radio cannot take over yet. Only nobody is supported'),
        ({'supervisor': 'ground_station'}, 'supervisor: ground_station cannot take over yet'),
        ({'supervisor': 'pilot'}, 'supervisor: pilot cannot take over yet'),
        ({'supervisor': None}, 'supervisor: missing'),
        ({'schema': 2}, 'schema must be 1'),
        ({'mass_kg': 2}, 'mass_kg: unknown field'),
        ({'limits': {'tilt': 30}}, 'limits.tilt: unknown field'),
        ({'limits': {'tilt_deg': 0}}, 'limits.tilt_deg must be a number above 0, not 0'),
        ({'limits': {'tilt_deg': True}}, 'limits.tilt_deg must be a number'),
        ({'limits': {'tilt_deg': float('nan')}}, 'limits.tilt_deg must be a number'),
    ],
)
def test_a_vehicle_mistake_is_refused_and_named(tmp_path, changes, message):
    path = tmp_path / 'x500.yaml'
    path.write_text(yamlio.yaml.safe_dump(edit(**changes)))
    with pytest.raises(px4_settings.SettingsError) as error:
        px4_settings.load_vehicle(path)
    assert str(error.value).startswith('vehicles/x500.yaml: ') and message in str(error.value)


def test_an_unreadable_vehicle_file_is_refused(tmp_path):
    for text in (None, 'limits: [', '- a list'):
        path = tmp_path / 'x500.yaml'
        if text is not None:
            path.write_text(text)
        with pytest.raises(px4_settings.SettingsError, match=r'^vehicles/x500\.yaml: '):
            px4_settings.load_vehicle(path)
