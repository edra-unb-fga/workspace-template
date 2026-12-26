"""Every cell of the contract's table: 22 events in 9 phases. The table is written out here by hand."""

import math
import re
import sys

import pytest

import edra_pytest

sys.path.insert(0, str(edra_pytest.repo_root() / 'tests/platform'))
from flight_world import COMMAND, LAND, LANDING, POSITION_MODE, STICK, UNUSED, Rig, ft

Phase, Code = ft.Phase, ft.Code

# * and ** of the contract have tests of their own below.
TABLE = """
event            | Idle      | Waiting   | Preparing      | Taking off         | Moving             | Holding            | Hovering    | Landing | Handed over
takeover         | SILENT    | SILENT    | SILENT         | SILENT             | SILENT             | SILENT             | SILENT      | SILENT  | note
battery critical | not ready | not ready | fail, ground   | SILENT             | SILENT             | SILENT             | SILENT      | SILENT  | note
data lost        | not ready | not ready | fail, ground   | SILENT             | SILENT             | SILENT             | SILENT      | SILENT  | note
clock stopped    | not ready | not ready | fail, ground   | SILENT             | SILENT             | SILENT             | SILENT      | SILENT  | note
landed, disarmed | normal    | normal    | normal         | fail, ground       | END, ground        | END, ground        | END, ground | done    | release
position lost    | not ready | not ready | fail, ground   | SILENT             | SILENT             | SILENT             | SILENT      | SILENT  | note
land now         | note      | end       | end            | LAND               | LAND               | LAND               | LAND        | final   | refuse
mission end      | note      | end       | end            | LAND               | LAND               | LAND               | LAND        | final   | note
missed jump      | end       | end       | end            | LAND               | LAND               | LAND               | LAND        | final   | note
large jump       | shift     | shift     | shift          | shift, fail, hover | shift, fail, hover | shift, fail, hover | shift       | shift   | shift
small jump       | shift     | shift     | shift          | shift              | shift              | shift              | shift       | shift   | shift
heading jump     | shift     | shift     | shift          | shift              | shift              | shift              | shift       | shift   | shift
program dead     | never     | end       | end            | LIMIT              | LIMIT              | LIMIT              | LIMIT       | final   | never
hovers too long  | never     | never     | never          | never              | never              | never              | LIMIT       | never   | never
goal cancelled   | note      | note      | cancel, ground | cancel, hover      | cancel, hover      | cancel, hover      | note        | refuse  | note
goal too long    | never     | never     | fail, ground   | fail, hover        | fail, hover        | fail, hover        | never       | log     | never
new goto         | refuse    | refuse    | refuse         | refuse             | replace            | replace            | start       | refuse  | refuse
new hold         | refuse    | refuse    | refuse         | refuse             | replace            | replace            | start       | refuse  | refuse
new takeoff      | refuse    | start     | refuse         | refuse             | refuse             | refuse             | refuse      | refuse  | refuse
new land         | refuse    | done      | replace, done  | replace            | replace            | replace            | start       | refuse  | refuse
battery low      | note      | note      | note           | note               | note               | note               | note        | note    | note
px4 refuses      | never     | never     | fail, ground   | fail, ground       | never              | never              | never       | note    | never
px4 is mute      | never     | never     | fail, ground   | open arm           | never              | never              | never       | note    | never
not landing      | never     | never     | never          | never              | never              | never              | never       | SILENT  | never
new mission      | start     | refuse    | refuse         | refuse             | refuse             | refuse             | refuse      | refuse  | refuse
"""
ROWS = [[cell.strip() for cell in line.split('|')] for line in TABLE.strip().splitlines()]
CELLS = [(row[0], phase, word) for row in ROWS[1:] for phase, word in zip(Phase, row[1:], strict=True)]

# How a goal ends that the event ends. Preparing always fails with PREPARATION_FAILED.
CODES = {
    'takeover': Code.PILOT_TOOK_OVER,
    'battery critical': Code.PX4_FAILSAFE,
    'data lost': Code.PX4_DATA_LOST,
    'clock stopped': Code.PX4_DATA_LOST,
    'landed, disarmed': Code.LANDED_UNEXPECTEDLY,
    'position lost': Code.POSITION_LOST,
    'land now': Code.LAND_NOW,
    'mission end': Code.MISSION_ENDED,
    'missed jump': Code.MAP_LOST,
    'large jump': Code.POSITION_JUMP,
    'program dead': Code.MISSION_PROGRAM_DEAD,
    'hovers too long': Code.HOVERED_TOO_LONG,
    'goal cancelled': Code.CANCELLED,
    'goal too long': Code.TIMEOUT,
    'px4 refuses': Code.PREPARATION_FAILED,
    'px4 is mute': Code.ARM_NOT_ANSWERED,
    'not landing': Code.LAND_NOT_CONFIRMED,
}
NEW = {'new goto', 'new hold', 'new takeoff', 'new land'}


def stay(r, seconds):
    """Let time pass, for as long as the phase lasts."""
    phase, end = r.phase, r.real + seconds
    while r.phase == phase and r.real < end:
        r.tick()


def happen(r, event, phase):
    """Make it happen. Returns the answer to a request, if it is one."""
    px4 = r.px4
    match event:
        case 'takeover' if px4.armed:
            px4.pilot_takes()
            r.give(r.status())
        case 'takeover':
            px4.arm(STICK)
            r.give(r.status())
        case 'battery critical' | 'battery low':
            level = ft.BatteryLevel.LOW if event == 'battery low' else ft.BatteryLevel.CRITICAL
            px4.battery = level
            r.give(r.battery(level))
        case 'data lost':
            r.down.cut = {ft.Position}
            r.run(0.7)
        case 'clock stopped':
            r.paused = True
            r.run(10.2)
        case 'landed, disarmed' if phase == Phase.LANDING:
            r.run(30.0, until=lambda: r.phase != phase)
        case 'landed, disarmed' if phase == Phase.HANDED_OVER:
            px4.pilot_since = r.now
            r.run(30.0, until=lambda: r.phase != phase)
        case 'landed, disarmed' if px4.armed:
            px4.place[2], px4.velocity, px4.landed = 0.0, [0.0, 0.0, 0.0], True
            px4.disarm(LANDING if phase != Phase.TAKING_OFF else UNUSED)
            r.give(r.status())
            r.give(r.landed(True))
        case 'landed, disarmed':
            r.run(0.5)
        case 'position lost':
            px4.valid = False
            r.give(r.position())
        case 'land now':
            return r.ask(ft.LandNow('test'))
        case 'mission end':
            return r.ask(ft.EndMission('m1', completed=False))
        case 'missed jump':
            px4.jump((0.1, 0.0), times=2)
            r.give(r.position())
        case 'large jump':
            px4.jump((2.0, 0.0))
            r.give(r.position())
        case 'small jump':
            px4.jump((0.6, -0.3), height=0.2)
            r.give(r.position())
        case 'heading jump':
            px4.jump(heading=0.5)
            r.give(r.position())
        case 'program dead':
            r.alive = False
            r.run(5.2)
        case 'hovers too long':
            stay(r, 30.1)
        case 'goal too long' if phase == Phase.LANDING:
            for _ in range(610):
                px4.place[2] = 5.0  # a landing that never gets down
                r.run(0.1)
        case 'goal too long' if phase == Phase.HOLDING:
            end = r.real + 22.0  # it may still be braking, for 10 s at most
            while r.phase == phase and r.real < end:
                px4.velocity[0] = 1.0  # wind that the drone cannot stop
                r.tick()
        case 'goal too long':
            stay(r, 12.0)
        case 'px4 refuses' | 'px4 is mute' if phase == Phase.PREPARING:
            px4.answers_commands = False
            r.run(1.0, until=lambda: r.sent(ft.SelectOffboard))
            r.give(r.ack('OFFBOARD', 2)) if event == 'px4 refuses' else r.run(5.2)
        case 'px4 refuses':
            for sender in ft.Sender:
                r.give(r.ack(sender.name, 2))
        case 'px4 is mute':
            r.down.cut = {ft.Ack}
            stay(r, 5.2)
        case 'not landing' if phase == Phase.LANDING:
            r.run(5.0, until=lambda: r.sent(ft.AskToLand))
            px4.answers_commands = False
            px4.heartbeat_at = math.inf  # and its failsafe does not act either
            r.run(3.2)
        case 'not landing':
            stay(r, 3.2)
        case 'goal cancelled':
            return r.ask(ft.Cancel('m1', r.last.sequence if r.last else 1))
        case 'new goto':
            r.goto(1.0, 2.0, 6.0)
        case 'new hold':
            r.hold(3.0)
        case 'new takeoff':
            r.takeoff()
        case 'new land':
            r.land()
        case 'new mission':
            return r.ask(ft.BeginMission('m2'))
    return None


@pytest.mark.parametrize('event, phase, word', CELLS, ids=[f'{e}-{p.name}' for e, p, _ in CELLS])
def test_table_cell(event, phase, word):
    check_cell(event, phase, word)


def check_cell(event, phase, word):
    r = Rig()
    before_answer = event in ('px4 refuses', 'px4 is mute') and phase == Phase.TAKING_OFF
    if event == 'program dead' and phase == Phase.PREPARING:
        r.px4.healthy = False  # so that preparing takes long enough
    if event == 'goal too long' and phase == Phase.PREPARING:
        r.px4.healthy = False
    on_ground = before_answer or (event == 'landed, disarmed' and phase == Phase.TAKING_OFF)
    r.to(phase, on_ground=on_ground, armed=not before_answer, timeout=4.0 if event == 'goal too long' else 0.0)
    if phase == Phase.HOLDING and event == 'goal too long':
        r.hold(0.5)  # one without a duration has no limit
    if phase == Phase.HANDED_OVER:
        r.px4.pilot_since = math.inf  # the pilot stays in the air
    old, old_code, epoch, since = r.last, r.last and r.code(), r.core.vehicle_state().estimate_epoch, r.mark()
    held = r.aimed_at() if r.sent(ft.GotoSetpoint) else None
    answer = happen(r, event, phase)
    state = r.core.vehicle_state()
    code = Code.PREPARATION_FAILED if phase == Phase.PREPARING and word == 'fail, ground' else CODES.get(event)

    if event in NEW and word not in ('refuse', 'done', 'replace, done'):
        assert r.phase == {'g': Phase.MOVING, 'h': Phase.HOLDING, 't': Phase.PREPARING, 'l': Phase.LANDING}[event[4]]
        assert r.code() is None
        if word == 'replace':
            assert r.code(old) == Code.REPLACED
    elif word in ('done', 'replace, done') and event == 'new land':
        assert (r.phase, r.code()) == (Phase.WAITING, Code.OK)
        assert word == 'done' or r.code(old) == Code.REPLACED
    elif word == 'refuse':
        assert r.phase == phase
        refusal = r.code() if event in NEW else answer.code
        if event in NEW and phase == Phase.IDLE:
            assert refusal == Code.WRONG_MISSION
        else:
            assert refusal == (Code.NOT_IN_CONTROL if phase == Phase.HANDED_OVER else Code.WRONG_PHASE)
        assert answer is None or not answer.accepted
        assert old is None or r.code(old) == old_code
    elif word == 'start':
        assert answer.accepted and r.phase == Phase.WAITING
    elif word == 'SILENT':
        assert r.phase == Phase.HANDED_OVER
        assert old is None or r.code(old) == (old_code if phase == Phase.HOVERING else code)
        r.run(0.1)  # what was sent before is on its way
        since = r.mark()
        r.run(2.0)
        assert not r.sent(since=since)
        if phase != Phase.IDLE and event != 'takeover':
            assert r.core.vehicle_state().mission_ending
    elif word in ('end', 'END, ground', 'release', 'open arm') and phase != Phase.IDLE:
        assert (r.phase, state.last_mission_id) == (Phase.IDLE, 'm1')
        assert state.last_mission_code == (Code.PILOT_TOOK_OVER if word == 'release' else code)
        assert old is None or old_code is not None or r.code(old) == code
        since = r.mark()
        r.takeoff()
        r.run(3.0)
        assert r.code() == Code.WRONG_MISSION
        assert not r.sent(since=since) or (word == 'open arm' and not r.sent(ft.Heartbeat, ft.Arm, since=since))
        assert r.reports() == ([code] if event == 'program dead' else [])
    elif word in ('fail, ground', 'cancel, ground'):
        if event == 'landed, disarmed':
            code = Code.DID_NOT_TAKE_OFF
        assert (r.phase, r.code(old), state.mission_id, state.mission_ending) == (Phase.WAITING, code, 'm1', False)
        since = r.mark()
        r.run(2.0)
        assert not r.sent(since=since) and not r.px4.armed
    elif word in ('LAND', 'LIMIT'):
        assert r.phase == Phase.LANDING and state.mission_ending
        assert r.code(old) == (old_code if phase == Phase.HOVERING else code)
        assert r.reports() == ([code] if word == 'LIMIT' else [])
        r.run(40.0, until=lambda: r.phase != Phase.LANDING)
        assert (r.phase, r.core.vehicle_state().last_mission_code) == (Phase.IDLE, code)
        assert len(r.sent(ft.AskToLand)) == 1 and r.px4.landed and not r.px4.armed
    elif word == 'final':
        assert r.phase == Phase.LANDING and state.mission_ending and r.code(old) is None
        r.run(40.0, until=lambda: r.phase != Phase.LANDING)
        assert (r.phase, r.code(old), r.core.vehicle_state().last_mission_code) == (Phase.IDLE, Code.OK, code)
        assert len(r.sent(ft.AskToLand)) == 1
    elif word in ('fail, hover', 'cancel, hover', 'shift, fail, hover'):
        assert (r.phase, r.code(old), state.mission_ending) == (Phase.HOVERING, code, False)
        r.run(4.0)
        there = r.here
        r.run(4.0)
        assert math.dist(there, r.here) < 0.1 and there[2] > 1.5 and not r.sent(ft.AskToLand)
    elif word == 'done':
        assert (r.phase, r.code(old)) == (Phase.WAITING, Code.OK)
    elif word == 'log':
        assert r.phase == phase and r.code(old) is None and r.reports() == [Code.TIMEOUT]
    elif word == 'never' and event in ('hovers too long', 'goal too long', 'not landing', 'px4 is mute'):
        # Time passes and other things may happen in it, but not this.
        ends = {item.code for _, item in r.outputs[since:] if isinstance(item, ft.Result | ft.Report)}
        assert CODES[event] not in ends
    else:
        # normal, note, not ready, never, shift, and an end without a mission
        assert r.phase == phase
        assert old is None or r.code(old) == old_code
        assert not state.mission_ending or phase == Phase.HANDED_OVER
        if phase == Phase.IDLE and event == 'mission end':
            assert (answer.accepted, answer.code) == (False, Code.WRONG_MISSION)  # nothing flew yet
        elif answer is not None and phase != Phase.IDLE:
            assert answer.accepted
        if word == 'shift':
            assert state.estimate_epoch == epoch + 1
        if word == 'not ready':
            assert state.ground < ft.Ground.CAN_BE_PREPARED and state.not_ready_reason
            refused = r.takeoff() if phase == Phase.WAITING else r.ask(ft.BeginMission('m2'))
            assert (r.code(refused) if phase == Phase.WAITING else refused.code) == Code.NOT_READY
            assert r.phase == phase
        if event == 'battery low':
            assert state.battery == ft.BatteryLevel.LOW
        if phase in (Phase.TAKING_OFF, Phase.MOVING, Phase.HOLDING, Phase.HOVERING):
            since = r.mark()
            r.run(0.3)
            assert r.sent(ft.Heartbeat, since=since) and r.sent(ft.GotoSetpoint, since=since)
            if word == 'shift' and phase in (Phase.TAKING_OFF, Phase.MOVING):
                assert math.dist(held, r.aimed_at()) < 1e-6


def test_the_table_is_complete():
    assert len(ROWS) == 1 + 22 + 3  # three rows of the contract are split in two here
    assert all(re.fullmatch(r'[A-Za-z, ]+', word) for _, _, word in CELLS)


@pytest.mark.parametrize('event', ['goal cancelled', 'large jump', 'goal too long'])
def test_a_takeoff_that_ends_on_the_ground_lands_and_disarms(event):
    """** in the table."""
    r = Rig()
    r.to(Phase.TAKING_OFF, on_ground=True, timeout=0.3 if event == 'goal too long' else 0.0)
    r.up.cut, r.up.waiting = {ft.GotoSetpoint}, []  # it does not climb
    happen(r, event, Phase.MOVING) if event != 'goal too long' else r.run(0.5)
    assert (r.phase, r.code()) == (Phase.LANDING, CODES[event])
    assert not r.core.vehicle_state().mission_ending
    r.run(15.0, until=lambda: r.phase == Phase.WAITING)
    assert len(r.sent(ft.AskToLand)) == 1 and not r.px4.armed and r.here[2] == 0.0


def test_disarmed_is_old_news_until_px4_has_reported_armed():
    """* in the table."""
    r = Rig().to(Phase.TAKING_OFF, on_ground=True, armed=False)
    r.run(1.5)  # landed and disarmed are reported again and again
    assert r.phase == Phase.TAKING_OFF and r.code() is None
    r.px4.answers_commands = True
    r.run(20.0, until=lambda: r.code() is not None)
    assert r.code() == Code.OK


@pytest.mark.parametrize('ended', ['on the ground', 'handed over'])
def test_ending_a_mission_again_is_accepted_only_for_the_last_one(ended):
    """*** in the table."""
    r = Rig().to(Phase.WAITING if ended == 'on the ground' else Phase.HANDED_OVER)
    first = r.ask(ft.EndMission('m1'))
    again, other = r.ask(ft.EndMission('m1')), r.ask(ft.EndMission('m0'))
    assert first.accepted and again.accepted and again.on_ground == (ended == 'on the ground')
    assert (other.accepted, other.code) == (False, Code.WRONG_MISSION)


def test_land_mode_counts_as_a_takeover_until_the_adapter_asks_for_it():
    r = Rig().to(Phase.LANDING)
    assert not r.sent(ft.AskToLand)
    r.give(r.status(nav=LAND, selected_mode=LAND))
    assert (r.phase, r.code()) == (Phase.HANDED_OVER, Code.PILOT_TOOK_OVER)


@pytest.mark.parametrize(
    'change, code',
    [
        ({'nav': POSITION_MODE, 'selected_mode': POSITION_MODE}, Code.PILOT_TOOK_OVER),
        ({'nav': 5, 'failsafe': True}, Code.PX4_FAILSAFE),
        ({'failsafe': True}, Code.PX4_FAILSAFE),
        ({'failsafe': True, 'pilot_took_over': True, 'nav': POSITION_MODE}, Code.PILOT_TOOK_OVER),
        ({'nav': 4}, Code.TAKEN_OVER),
        ({'armed': False, 'disarm_reason': STICK}, Code.PILOT_TOOK_OVER),
        ({'armed': False, 'disarm_reason': COMMAND}, Code.TAKEN_OVER),
        ({'armed': False, 'disarm_reason': 14}, Code.PX4_FAILSAFE),
    ],
)
def test_who_took_over(change, code):
    r = Rig().to(Phase.MOVING)
    r.give(r.status(**change))
    assert (r.phase, r.code()) == (Phase.HANDED_OVER, code)
