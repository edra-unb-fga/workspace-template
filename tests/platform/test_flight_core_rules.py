"""The contract's rules, one by one: priority, arming, goals, frames, headings, limits, braking, jumps and clocks."""

import itertools
import math
from dataclasses import fields, replace

import pytest
from flight_world import (
    COMMAND,
    DT,
    KILL,
    LAND,
    LANDING,
    OFFBOARD,
    POSITION_MODE,
    RADIO,
    STICK,
    UNUSED,
    Rig,
    flight_core,
    ft,
)

Phase, Code, Ground = ft.Phase, ft.Code, ft.Ground


def near(a, b, within=1e-6):
    return math.dist(a, b) <= within


# ---- priority ----
# From the contract's order, highest first, with how the goal ends when it wins.
ORDER = {
    'takeover': Code.PILOT_TOOK_OVER,
    'battery critical': Code.PX4_FAILSAFE,
    'data lost': Code.PX4_DATA_LOST,
    'landed': Code.LANDED_UNEXPECTEDLY,
    'position lost': Code.POSITION_LOST,
    'land now': Code.LAND_NOW,
    'mission end': Code.MISSION_ENDED,
    'large jump': Code.POSITION_JUMP,
    'program dead': Code.MISSION_PROGRAM_DEAD,
    'succeeds': Code.OK,
    'cancelled': Code.CANCELLED,
    'too long': Code.TIMEOUT,
    'new goal': Code.REPLACED,
}
# One message of PX4 is one step, so events of two different messages cannot happen together.
MESSAGE = {'takeover': 1, 'landed': 1, 'battery critical': 2, 'position lost': 3, 'large jump': 3, 'succeeds': 3}
IMPOSSIBLE = [
    {'takeover', 'landed'},  # one status cannot say both
    {'data lost', 'position lost'},  # no position message, or one that says "invalid"
    {'data lost', 'large jump'},
    {'data lost', 'succeeds'},
    {'land now', 'mission end'},  # equal: the first one names the reason
    {'succeeds', 'too long'},  # only after wind, see the tests of Hold
]
PAIRS = [
    pair
    for pair in itertools.combinations(ORDER, 2)
    if set(pair) not in IMPOSSIBLE and len({MESSAGE[event] for event in pair if event in MESSAGE}) < 2
]


def together(events, *, backwards=False):
    """One step of the core in which all of these happen. Returns the world and the goal that was flown."""
    r = Rig().to(Phase.HOVERING)
    if 'program dead' in events:
        r.alive = False
        r.run(3.0)
    # What is due after 2 s, or 5 s after the program died, is due in the last step.
    if 'succeeds' in events:
        r.hold(1.9)
    else:
        r.goto(30.0, 0.0, 5.0, timeout=2.0 if 'too long' in events else 0.0)
    goal, inputs = r.last, []
    r.run(1.5)
    if 'data lost' in events:
        r.down.cut = {ft.Position}
    r.run(0.4)
    if 'landed' in events:
        r.give(r.landed(True))
    r.px4.time += 0.15
    if 'program dead' not in events:
        inputs.append(r.progress(1))
    if 'takeover' in events:
        inputs.append(r.status(nav=POSITION_MODE, selected_mode=POSITION_MODE))
    if 'landed' in events:
        inputs.append(r.status(armed=False, disarm_reason=LANDING))
    if 'battery critical' in events:
        inputs.append(r.battery(ft.BatteryLevel.CRITICAL))
    if 'large jump' in events:
        r.px4.jump((3.0, 0.0))
    if {'large jump', 'position lost', 'succeeds'} & set(events):
        inputs.append(r.position(valid='position lost' not in events))
    if 'land now' in events:
        inputs.append(ft.LandNow())
    if 'mission end' in events:
        inputs.append(ft.EndMission('m1'))
    if 'cancelled' in events:
        inputs.append(ft.Cancel('m1', goal.sequence))
    if 'new goal' in events:
        inputs.append(ft.GoTo('m1', goal.sequence + 1, ft.Point('mission', 5.0, 0.0, 5.0)))
    assert r.code(goal) is None
    r.give(*(reversed(inputs) if backwards else inputs))
    return r, goal


@pytest.mark.parametrize('higher, lower', PAIRS)
def test_the_higher_event_wins(higher, lower):
    check_priority(higher, lower)


def check_priority(higher, lower):
    for backwards in (False, True):
        r, goal = together((higher, lower), backwards=backwards)
        assert r.code(goal) == ORDER[higher]
        if higher in ('takeover', 'battery critical', 'data lost', 'position lost'):
            assert r.phase == (Phase.IDLE if lower == 'landed' else Phase.HANDED_OVER)  # down: released at once
            if lower in ('land now', 'mission end'):  # whatever wins, the order is not forgotten
                assert r.core.vehicle_state().mission_ending
        elif lower in ('land now', 'mission end'):
            assert r.phase == Phase.IDLE
        if 'program dead' in (higher, lower):
            assert r.core.vehicle_state().mission_ending or r.phase == Phase.IDLE
        if lower == 'new goal':
            assert (r.phase == Phase.MOVING) == (higher in ('large jump', 'succeeds', 'cancelled', 'too long'))


@pytest.mark.parametrize('completed, code', [(True, Code.OK), (False, Code.MISSION_ENDED)])
def test_an_order_to_end_in_the_step_that_finishes_a_landing_is_not_lost(completed, code):
    r = Rig().to(Phase.LANDING)
    r.run(20.0, until=lambda: r.px4.landed)
    disarmed = {'armed': False, 'disarm_reason': LANDING}
    r.give(r.landed(True))
    r.give(r.status(**disarmed), ft.EndMission('m1', completed))
    assert (r.code(), r.phase) == (Code.OK, Phase.IDLE)
    assert r.core.vehicle_state().last_mission_code == code


@pytest.mark.parametrize('order', [ft.LandNow(), ft.EndMission('m1')])
@pytest.mark.parametrize('first', [True, False])
def test_an_order_to_end_that_comes_with_the_start_of_a_mission_ends_it(order, first):
    r = Rig().to(Phase.IDLE)
    begin = ft.BeginMission('m1')
    r.give(*((order, begin) if first else (begin, order)))
    r.takeoff()
    r.run(5.0)
    assert r.phase == Phase.IDLE and not r.sent(ft.Arm)


@pytest.mark.parametrize('lost', ['nothing', 'data', 'landed'])
def test_land_now_without_a_mission_says_what_is_true(lost):
    r = Rig().to(Phase.IDLE)
    assert r.core.vehicle_state().detail == 'landed and disarmed'  # it does not wait for that any more
    if lost == 'data':
        r.paused = True
        r.run(10.2)
    elif lost == 'landed':
        r.give(r.landed(False))
    reply = r.ask(ft.LandNow('test'))
    assert (reply.accepted, reply.code, r.phase) == (True, Code.OK, Phase.IDLE)
    unknown = {'data': 'clock', 'landed': 'PX4 does not report landed and disarmed'}.get(lost, '')
    assert reply.message.startswith('no mission is running, so there is nothing to land')
    assert ('nobody knows whether the drone is on the ground: ' in reply.message) == (lost != 'nothing')
    assert unknown in reply.message


def test_land_now_that_ends_a_waiting_mission_says_so():
    r = Rig().to(Phase.WAITING)
    assert r.ask(ft.LandNow('test')).message == 'land now: test' and r.phase == Phase.IDLE


def test_a_dead_program_is_seen_before_a_long_hover():
    r = Rig().to(Phase.HOVERING)
    r.run(24.0)
    r.alive = False
    r.run(6.0)
    assert r.reports() == [Code.MISSION_PROGRAM_DEAD]


def test_the_battery_does_not_keep_a_drone_handed_over():
    r = Rig().to(Phase.HANDED_OVER)
    r.px4.battery = ft.BatteryLevel.CRITICAL
    r.run(20.0, until=lambda: r.phase == Phase.IDLE)
    assert r.ask(ft.BeginMission('m2')).code == Code.NOT_READY


# ---- on the ground ----
def test_after_a_start_the_adapter_is_silent_until_five_quiet_seconds():
    r = Rig()
    r.run(4.0)
    assert r.phase == Phase.HANDED_OVER and r.ask(ft.BeginMission('m1')).code == Code.NOT_IN_CONTROL
    r.px4.arm(STICK)  # a pilot, before the five seconds are over
    r.run(1.0)
    r.px4.disarm(STICK)
    r.run(4.5)
    assert r.phase == Phase.HANDED_OVER
    r.run(1.0)
    assert r.phase == Phase.IDLE and not r.sent()


def test_the_five_quiet_seconds_are_real_ones():
    """The first status can come late. When a faster message shows that, flight time moves forward at once."""
    r = Rig()
    r.run(1.0)
    r.px4.time += 1.9
    r.run(3.7)
    assert r.phase == Phase.HANDED_OVER
    r.run(0.8)
    assert r.phase == Phase.IDLE


@pytest.mark.parametrize('reason', [RADIO, COMMAND])  # COMMAND: a ground station. Nothing of ours is open
def test_a_flight_during_the_quiet_time_starts_it_again_also_when_no_status_showed_it(reason):
    r = Rig()
    r.run(4.3)
    unseen_cycle(r, reason, reason)
    r.run(4.9)
    assert r.phase == Phase.HANDED_OVER and r.ask(ft.BeginMission('m1')).code == Code.NOT_IN_CONTROL
    r.run(0.2)
    assert r.phase == Phase.IDLE and r.ask(ft.BeginMission('m2')).accepted


def test_landed_and_disarmed_needs_no_position():
    r = Rig()
    r.px4.valid = False
    r.run(6.0)
    state = r.core.vehicle_state()
    assert (r.phase, state.ground) == (Phase.IDLE, Ground.SAFE) and 'position' in state.not_ready_reason
    r.down.cut = {ft.Position}  # not even a message
    r.run(5.0)
    assert r.core.vehicle_state().ground == Ground.SAFE


@pytest.mark.parametrize(
    'spoil, word',
    [
        (lambda r: setattr(r.px4, 'valid', False), 'position'),
        (lambda r: setattr(r.px4, 'aligned', False), 'heading'),
        (lambda r: setattr(r.px4, 'place', [0.0, 0.0, 50.0]), 'landed'),
        (lambda r: r.down.cut.add(ft.Status), 'status'),
        (lambda r: r.down.cut.add(ft.Landed), 'landed'),
        (lambda r: r.down.cut.add(ft.Position), 'position'),
        (lambda r: setattr(r.px4, 'battery', ft.BatteryLevel.CRITICAL), 'battery'),
        (lambda r: setattr(r, 'paused', True), 'clock'),
    ],
)
def test_what_keeps_a_drone_from_being_prepared(spoil, word):
    r = Rig().to(Phase.WAITING)
    assert r.core.vehicle_state().ground == Ground.CAN_BE_PREPARED
    spoil(r)
    r.run(11.0 if word == 'clock' else 4.0)
    state = r.core.vehicle_state()
    assert state.ground < Ground.CAN_BE_PREPARED and word in state.not_ready_reason
    r.takeoff()
    assert (r.code(), r.phase) == (Code.NOT_READY, Phase.WAITING)


# ---- a pilot who chooses a mode on the ground ----
@pytest.mark.parametrize('mode', [POSITION_MODE, 4])
@pytest.mark.parametrize('when', ['before the first flight', 'between two flights', 'after Offboard', 'after arm'])
def test_a_mode_chosen_on_the_ground_ends_the_mission(when, mode):
    r = Rig()
    r.px4._mode(3)
    r.to(Phase.WAITING)
    if when == 'between two flights':
        r.takeoff()
        r.run(30.0, until=lambda: r.code() == Code.OK)
        r.land()
        r.run(60.0, until=lambda: r.phase == Phase.WAITING)
    elif when != 'before the first flight':
        r.takeoff()
        r.run(5.0, until=lambda: r.px4.nav == OFFBOARD and (when == 'after Offboard' or r.sent(ft.Arm)))
        r.px4.answers_commands = False  # an arm command of ours stays on its way
    goal, since = r.last, r.mark()
    r.px4._mode(mode)
    r.run(8.0)
    assert r.phase == Phase.IDLE and r.core.last_mission == ('m1', Code.PILOT_TOOK_OVER)
    assert not r.sent(since=since + 2)  # at most what left before the news arrived
    if when.startswith('after'):
        assert r.code(goal) == Code.PILOT_TOOK_OVER
    r.takeoff()
    assert r.code() == Code.WRONG_MISSION


def test_a_switch_that_never_moves_and_px4s_own_changes_do_not_end_a_mission():
    r = Rig()
    r.px4._mode(POSITION_MODE)
    r.to(Phase.WAITING)
    for _ in range(2):
        r.takeoff()
        r.run(30.0, until=lambda: r.code() == Code.OK)
        r.land()
        r.run(60.0, until=lambda: r.phase == Phase.WAITING)
        r.give(r.status(nav=LAND, failsafe=True))  # only the selected mode is the pilot's
        r.give(r.status())
        r.run(3.0)
        assert r.phase == Phase.WAITING and r.core.status.selected_mode == OFFBOARD
        r.px4._mode(LAND)  # our own command, which came after the disarming
        r.run(3.0)
        assert r.phase == Phase.WAITING and r.core.status.selected_mode == LAND


def test_a_mode_chosen_without_a_mission_means_nothing():
    r = Rig().to(Phase.IDLE)
    r.px4._mode(POSITION_MODE)
    r.run(1.0)
    assert r.phase == Phase.IDLE and not r.reports('warning') and r.begin().accepted


# ---- preparing ----
def test_preparing_goes_in_order():
    r = Rig().to(Phase.WAITING)
    r.takeoff(2.0)
    r.run(5.0, until=lambda: r.phase == Phase.TAKING_OFF)
    kinds = [(at, type(item)) for at, item in r.outputs if isinstance(item, ft.TO_PX4)]
    order = list(dict.fromkeys(kind for _, kind in kinds))
    assert order == [ft.Heartbeat, ft.SelectOffboard, ft.GotoSetpoint, ft.Arm]
    at = {kind: next(t for t, k in kinds if k is kind) for kind in order}
    assert 1.2 <= at[ft.SelectOffboard] - at[ft.Heartbeat] < 1.3
    assert at[ft.Arm] > at[ft.GotoSetpoint]
    assert len(r.sent(ft.Arm)) == len(r.sent(ft.SelectOffboard)) == 1
    assert all(goal.heading is None and near(goal.position, (3.0, 4.0, 1.0)) for goal in r.sent(ft.GotoSetpoint))


def test_commands_keep_their_distance_when_ticks_come_close_together():
    """After a late tick the next one can come at once. The world itself checks what leaves, see flight_world.py."""
    r = Rig().to(Phase.WAITING)
    for goal in (lambda: r.takeoff(2.0), r.land):
        goal()
        for _ in range(1000):
            r.tick()
            r.real += 0.005
            r.px4.time += 0.005
            r.give(ft.Tick())
            if r.code() is not None:
                break
        assert r.code() == Code.OK
    assert [len(r.sent(kind)) for kind in ft.PX4_COMMANDS] == [1, 1, 0, 1]


@pytest.mark.parametrize('jump', [False, True])
def test_no_messages_in_quick_succession_hold_up_a_landing(jump):
    r = Rig().to(Phase.HOVERING)

    def soon(*inputs, after=0.02):
        r.real += after
        r.px4.time += after
        r.give(*inputs)

    r.real += 0.01
    r.px4.time += 0.01
    r.land()
    if jump:
        r.px4.jump((0.3, 0.0))
    for _ in range(3):
        soon(r.position())
        soon(r.progress(1), ft.Tick(), after=0.001)
    assert len(r.sent(ft.AskToLand)) == 1


def test_a_jump_right_behind_the_arm_command_waits():
    r = Rig().to(Phase.WAITING)
    r.takeoff(5.0)
    r.run(5.0, until=lambda: r.sent(ft.Arm))
    r.px4.arm(COMMAND)
    r.px4.landed = False
    for message in (r.px4.status, lambda: r.landed(False), None):
        r.real += 0.007
        r.px4.time += 0.007
        if message is None:
            r.px4.jump((0.2, 0.0))
        r.give(message() if message else r.position())
    assert not r.sent(ft.RestartSetpoint)
    for _ in range(4):
        r.real += 0.02
        r.px4.time += 0.02
        r.give(r.position())
    assert len(r.sent(ft.RestartSetpoint)) == 3


def test_it_climbs_only_after_px4_reports_armed():
    r = Rig().to(Phase.TAKING_OFF, on_ground=True, armed=False)
    r.run(1.0)
    assert r.aimed_at()[2] == 0.0
    r.px4.answers_commands = True
    r.run(0.3)
    assert r.aimed_at()[2] == 15.0


@pytest.mark.parametrize(
    'spoil, word', [('healthy', 'checks'), ('aligned', 'heading')], ids=['checks fail', 'heading not aligned']
)
def test_preparing_gives_up_after_ten_seconds_and_says_why(spoil, word):
    r = Rig().to(Phase.WAITING)
    r.takeoff()
    setattr(r.px4, spoil, False)
    r.run(3.0)
    assert word in r.core.vehicle_state().not_ready_reason
    r.run(8.0)
    assert not r.code()
    r.run(1.0)
    assert (r.code(), r.phase) == (Code.PREPARATION_FAILED, Phase.WAITING) and word in r.answers()[0].message
    setattr(r.px4, spoil, True)
    r.run(0.6)
    r.takeoff()
    r.run(20.0, until=lambda: r.code() is not None)
    assert r.code() == Code.OK


def test_ready_to_arm_is_seen_only_while_preparing():
    r = Rig().to(Phase.WAITING)
    r.px4.healthy = False
    r.takeoff()
    r.run(2.0)
    assert r.core.vehicle_state().ground == Ground.CAN_BE_PREPARED
    r.give(r.status(checks_pass=True))
    assert r.core.vehicle_state().ground == Ground.READY_TO_ARM


# ---- an open arm command ----
def unanswered(r):
    r.to(Phase.TAKING_OFF, on_ground=True, armed=False)
    r.run(5.1)
    assert (r.phase, r.code()) == (Phase.IDLE, Code.ARM_NOT_ANSWERED)
    return r


def test_an_open_arm_command_is_settled_by_an_answered_disarm():
    r = Rig()
    r.up.lost, r.up.rng = 0.0, None
    r = unanswered(r)
    r.run(30.0)
    # Time alone never closes it. A normal disarm each second, and nothing else.
    since = r.mark()
    r.run(10.0)
    assert r.sent(since=since) == [ft.Disarm()] * 10
    assert 'arm command' in r.core.vehicle_state().not_ready_reason
    assert r.ask(ft.BeginMission('m2')).code == Code.NOT_READY
    r.up.waiting = [item for item in r.up.waiting if isinstance(item[2], ft.Disarm)]  # the arm command was lost
    r.px4.answers_commands = True
    r.run(2.0)
    since = r.mark()
    r.run(3.0)
    assert not r.sent(since=since) and r.ask(ft.BeginMission('m3')).accepted


def test_an_accepted_disarm_is_not_enough_without_fresh_reports():
    r = unanswered(Rig())
    r.run(1.0)
    r.give(r.ack('DISARM'))
    r.give(r.status(), ft.Tick())
    assert r.ask(ft.BeginMission('m2')).code == Code.NOT_READY  # "landed" is older than the answer
    r.give(r.landed(True), ft.Tick())
    assert r.ask(ft.BeginMission('m3')).accepted


@pytest.mark.parametrize('sender, result', [('ARM', 0), ('LAND', 0), ('OFFBOARD', 0), ('DISARM', 2), ('DISARM', 5)])
def test_other_answers_do_not_settle_it(sender, result):
    r = unanswered(Rig())
    r.run(1.0)
    r.down.cut = {ft.Ack}
    r.give(r.ack(sender, result))
    r.run(2.5)
    assert r.ask(ft.BeginMission('m2')).code == Code.NOT_READY
    assert r.sent(ft.Disarm, since=r.mark() - 200)


@pytest.mark.parametrize('last', ['status', 'landed'])
def test_whichever_report_comes_last_completes_the_proof(last):
    r = after_a_pilot()
    since = r.mark()
    r.ask(ft.BeginMission('first'))
    r.give(r.ack('DISARM'))
    first, second = (r.landed(True), r.status) if last == 'status' else (r.status(), lambda: r.landed(True))
    r.give(first)
    assert r.ask(ft.BeginMission('second')).code == Code.NOT_READY
    r.give(second())
    assert r.ask(ft.BeginMission('third')).accepted  # and no tick had to come first
    assert r.sent(since=since) == [ft.Disarm()]


def test_a_disarm_with_the_stamp_of_its_answer_proves_nothing():
    r = after_a_pilot()
    r.ask(ft.BeginMission('first'))
    r.give(ft.Ack(r.core.newest, ft.Sender.DISARM, 0))
    r.hear(r.status(), r.landed(True))
    assert r.ask(ft.BeginMission('second')).code == Code.NOT_READY


def test_an_interrupted_link_needs_a_new_answer():
    r = unanswered(Rig())
    r.run(0.5)
    r.down.cut = {ft.Landed, ft.Status}
    r.give(r.ack('DISARM'))
    r.run(3.0)  # the reports that would complete the proof never come, and the link counts as lost
    r.down.cut = {ft.Ack}
    since = r.mark()
    r.run(3.0)
    assert r.sent(ft.Disarm, since=since) and r.ask(ft.BeginMission('m2')).code == Code.NOT_READY


def test_a_late_arm_after_giving_up_hands_the_drone_over():
    r = unanswered(Rig())
    r.give(r.status(armed=True, nav=OFFBOARD, selected_mode=OFFBOARD, arm_reason=COMMAND))
    assert r.phase == Phase.HANDED_OVER
    since = r.mark()
    r.run(0.05)
    assert not r.sent(since=since)


@pytest.mark.parametrize('given_up', [False, True])
@pytest.mark.parametrize('reason', [STICK, COMMAND])  # COMMAND: from a ground station
def test_a_pilot_who_arms_does_not_settle_our_arm_command(given_up, reason):
    r = unanswered(Rig()) if given_up else Rig().to(Phase.TAKING_OFF, on_ground=True, armed=False)
    r.px4.arm(reason)
    r.px4.pilot_takes()
    r.run(2.0)
    assert r.phase == Phase.HANDED_OVER
    since = r.mark()
    r.run(4.0)
    assert not r.sent(since=since)
    r.run(20.0, until=lambda: not r.px4.armed)
    r.run(4.0)
    # The pilot has landed and disarmed. Our command could still arm the drone in the middle of the next mission,
    # and a disarm of ours could stop a pilot who has just armed again. So it stays silent, until a mission asks.
    r.up.waiting, r.px4.answers_commands = [], True
    r.run(10.0)
    assert r.phase == Phase.IDLE and not r.sent(since=since)
    assert 'next mission' in r.core.vehicle_state().not_ready_reason
    reply = r.ask(ft.BeginMission('m2'))
    assert (reply.code, reply.message) == (Code.NOT_READY, 'clearing an old arm command, try again')
    r.run(3.0)
    assert r.sent(since=since) == [ft.Disarm()]
    assert r.ask(ft.BeginMission('m3')).accepted


def after_a_pilot():
    """Our arm command is still open, and a pilot has flown and landed."""
    r = asked()
    r.px4.arm(STICK)
    r.px4.pilot_takes()
    r.run(5.0)
    r.px4.disarm(STICK)
    r.run(3.0)
    assert r.phase == Phase.IDLE
    return r


def test_each_request_causes_one_disarm_and_no_more_than_one_a_second():
    r = after_a_pilot()
    since = r.mark()
    for n, disarms in enumerate([1, 1, 1, 2, 2]):  # a request each 0.4 s, and PX4 does not answer
        assert r.ask(ft.BeginMission(f'x{n}')).message == 'clearing an old arm command, try again'
        assert len(r.sent(since=since)) == disarms
        r.run(0.4)
    r.give(r.ack('DISARM'))
    assert r.ask(ft.BeginMission('early')).code == Code.NOT_READY  # the reports after it are still missing
    r.give(r.landed(True))
    r.give(r.status(), ft.Tick())
    r.run(2.0)
    assert len(r.sent(since=since)) <= 3 and r.ask(ft.BeginMission('m2')).accepted


def test_an_accepted_disarm_is_the_last_one():
    r = after_a_pilot()
    since = r.mark()
    r.ask(ft.BeginMission('first'))
    r.give(r.ack('DISARM'))
    r.down.cut = {ft.Landed}
    r.run(1.2)
    assert r.ask(ft.BeginMission('second')).code == Code.NOT_READY  # "landed" is still missing
    r.give(r.landed(True))
    assert r.ask(ft.BeginMission('third')).accepted  # proven, and no tick had to come first
    assert r.sent(since=since) == [ft.Disarm()]


@pytest.mark.parametrize('missing', ['landed', 'fresh reports', 'disarmed'])
def test_a_request_causes_no_disarm_unless_the_drone_is_down(missing):
    r = after_a_pilot()
    if missing == 'fresh reports':
        r.down.cut = {ft.Status}
        r.run(3.0)
    elif missing == 'landed':
        r.give(r.landed(False))
    else:
        r.px4.arm(STICK)
        r.give(r.status())
    since = r.mark()
    assert r.ask(ft.BeginMission('m2')).code == (Code.NOT_IN_CONTROL if missing == 'disarmed' else Code.NOT_READY)
    r.run(3.0)
    assert not r.sent(since=since)


@pytest.mark.parametrize('order', ['cancel', 'end', 'land now', 'land'])
@pytest.mark.parametrize('outcome', ['armed', 'refused', 'lost'])
def test_ending_a_takeoff_while_the_arm_command_is_on_its_way(order, outcome):
    check_arm_on_its_way(order, outcome)


def check_arm_on_its_way(order, outcome):
    r = Rig().to(Phase.TAKING_OFF, on_ground=True, armed=False)
    goal = r.last
    {
        'cancel': r.cancel,
        'end': lambda: r.ask(ft.EndMission('m1')),
        'land now': lambda: r.ask(ft.LandNow()),
        'land': r.land,
    }[order]()
    assert r.code(goal) is not None and r.phase == Phase.LANDING
    since = r.mark()
    r.run(1.5)
    assert r.phase == Phase.LANDING and not r.sent(since=since)  # "landed and disarmed" is still old news
    if outcome == 'refused':
        r.px4.healthy = False
    if outcome == 'lost':
        r.up.waiting.clear()
        r.run(4.0)
        assert r.phase == Phase.IDLE and r.core.vehicle_state().last_mission_code == Code.ARM_NOT_ANSWERED
    r.px4.answers_commands = True
    for _ in range(400):
        r.tick()
        assert r.here[2] == 0.0  # it never leaves the ground
    mission_goes_on = order in ('cancel', 'land') and outcome != 'lost'
    assert r.phase == (Phase.WAITING if mission_goes_on else Phase.IDLE)
    assert not r.px4.armed and len(r.sent(ft.Arm)) == 1
    if order == 'land':
        assert r.code() == (Code.ARM_NOT_ANSWERED if outcome == 'lost' else Code.OK)


# ---- whose flight is it? ----
def asked():
    """Our arm command is on its way."""
    return Rig().to(Phase.TAKING_OFF, on_ground=True, armed=False)


def is_silent(r, seconds=0.2):
    """It has handed the drone over, and sends nothing."""
    since = r.mark()
    r.run(seconds)
    return r.phase == Phase.HANDED_OVER and not r.sent(since=since)


ENDS = {
    'nothing': lambda r: None,
    'cancel': lambda r: r.cancel(),
    'land': lambda r: r.land(),
    'end': lambda r: r.ask(ft.EndMission('m1')),
    'land now': lambda r: r.ask(ft.LandNow()),
    'large jump': lambda r: jump_now(r, (3.0, 0.0)),
}


@pytest.mark.parametrize('end', ENDS)
@pytest.mark.parametrize(
    'reason', [STICK, RADIO, 13, 5, 0], ids=['stick', 'radio', 'radio button', 'mission start', 'unknown']
)
def test_only_a_command_can_make_it_ours(end, reason):
    """PX4 stays in Offboard when somebody arms with the radio."""
    r = asked()
    ENDS[end](r)
    r.px4.arm(reason)
    assert not [item for item in r.give(r.status()) if isinstance(item, ft.TO_PX4)]
    assert is_silent(r, 2.0)


@pytest.mark.parametrize('phase', [Phase.TAKING_OFF, Phase.MOVING, Phase.HOLDING, Phase.HOVERING, Phase.LANDING])
@pytest.mark.parametrize('reason', [RADIO, 3, COMMAND])  # 3 and COMMAND: from inside PX4, and a ground station
def test_an_arming_by_somebody_else_that_hides_a_disarm_is_a_takeover(phase, reason):
    r = Rig().to(phase)
    r.px4.arm(reason)  # it disarmed as well, and that status was lost
    r.give(r.status())
    assert is_silent(r)


@pytest.mark.parametrize('phase', [Phase.TAKING_OFF, Phase.MOVING, Phase.HOLDING, Phase.HOVERING, Phase.LANDING])
def test_a_pilot_who_gives_offboard_back_unseen_has_still_taken_over(phase):
    """The status in between was lost. The time at which PX4 entered its mode shows it."""
    r = Rig().to(phase)
    r.down.cut = {ft.Status}
    r.px4.pilot_takes()
    r.run(0.3)
    r.px4.pilot_returns_offboard()
    r.down.cut = set()
    r.give(r.status())
    assert is_silent(r)


def unseen_cycle(r, armed_by=RADIO, disarmed_by=RADIO):
    """Somebody arms and disarms again, and no status in between arrives."""
    r.down.cut = {ft.Status}
    r.px4.arm(armed_by)
    r.run(0.35)
    r.px4.disarm(disarmed_by)
    r.down.cut = set()
    return r.give(r.status())


@pytest.mark.parametrize('phase', [Phase.WAITING, Phase.PREPARING, Phase.TAKING_OFF, Phase.LANDING])
def test_a_flight_of_somebody_else_shows_after_it_has_ended(phase):
    arming = phase in (Phase.TAKING_OFF, Phase.LANDING)
    r = asked() if arming else Rig().to(phase)
    goal = r.last
    if phase == Phase.LANDING:
        r.land()
    unseen_cycle(r)
    assert r.phase in (Phase.IDLE, Phase.HANDED_OVER)
    assert r.core.vehicle_state().last_mission_code == Code.PILOT_TOOK_OVER
    assert goal is None or r.code() == Code.PILOT_TOOK_OVER
    since = r.mark()
    r.run(8.0)
    assert r.phase == Phase.IDLE and not r.sent(since=since)  # also no disarm, which could stop that pilot
    reply = r.ask(ft.BeginMission('m2'))
    assert reply.accepted != arming and (not arming or 'old arm command' in reply.message)


@pytest.mark.parametrize('phase', [Phase.WAITING, Phase.PREPARING])
@pytest.mark.parametrize('end', [COMMAND, LANDING])
def test_with_nothing_of_ours_open_a_command_is_somebody_elses(phase, end):
    """A ground station has flown."""
    r = Rig().to(phase)
    unseen_cycle(r, COMMAND, end)
    assert r.core.vehicle_state().last_mission_code == Code.TAKEN_OVER
    since = r.mark()
    r.run(8.0)
    assert r.phase == Phase.IDLE and not r.sent(since=since) and r.ask(ft.BeginMission('m2')).accepted


@pytest.mark.parametrize('landing', [False, True])
@pytest.mark.parametrize('answered', [False, True])
@pytest.mark.parametrize(
    'reason, code',
    [
        (STICK, Code.PILOT_TOOK_OVER),
        (RADIO, Code.PILOT_TOOK_OVER),
        (13, Code.PILOT_TOOK_OVER),
        (KILL, Code.PILOT_TOOK_OVER),
        (14, Code.PX4_FAILSAFE),
        (COMMAND, Code.TAKEN_OVER),  # a ground station: we have not sent a disarm yet
    ],
)
def test_a_pilot_who_switches_our_flight_off_before_any_armed_status_has_taken_over(landing, answered, reason, code):
    r = asked()
    if landing:
        r.land()
    if answered:
        r.give(r.ack('ARM', 0))
    unseen_cycle(r, COMMAND, reason)
    assert r.code() == code
    since = r.mark()
    r.run(8.0)  # a disarm of ours could stop that pilot, who may arm again
    assert r.phase == Phase.IDLE and not r.sent(since=since)
    assert r.ask(ft.BeginMission('m2')).message == 'clearing an old arm command, try again'


@pytest.mark.parametrize('end', [LANDING, UNUSED, COMMAND])
def test_our_own_flight_explains_how_it_ended_also_when_no_status_showed_it(end):
    r = unanswered(Rig())
    unseen_cycle(r, COMMAND, end)
    assert r.phase == Phase.IDLE and not r.core.flight.others
    since = r.mark()
    r.run(1.5)
    assert r.sent(since=since)  # it goes on to clear its arm command by itself


@pytest.mark.parametrize('end', [LANDING, UNUSED])
def test_a_pilots_flight_is_not_ours_however_it_ended(end):
    r = asked()
    unseen_cycle(r, RADIO, end)
    assert r.code() == Code.PILOT_TOOK_OVER and r.core.flight.others


@pytest.mark.parametrize('armed_by, code', [(RADIO, Code.PILOT_TOOK_OVER), (COMMAND, Code.TAKEN_OVER)])
def test_a_flight_of_somebody_else_shows_after_one_of_ours(armed_by, code):
    """Only one of the two reasons is new."""
    r = Rig().to(Phase.HOVERING)
    r.land()
    r.run(20.0, until=lambda: r.phase == Phase.WAITING)
    assert r.code() == Code.OK
    unseen_cycle(r, armed_by, LANDING if armed_by == RADIO else UNUSED)
    assert r.core.vehicle_state().last_mission_code == code


@pytest.mark.parametrize('open_arm', [False, True])
def test_a_flight_after_px4_started_again_shows_also_when_it_looks_like_the_one_before(open_arm):
    """PX4 forgets its reasons when it starts, so any reason to arm is a new one."""
    r = Rig()
    r.px4.arm(RADIO)
    r.px4.disarm(RADIO)
    if open_arm:
        r.to(Phase.TAKING_OFF, on_ground=True, armed=False)
    else:
        r.run(4.3)
    r.down.cut = {ft.Status}
    r.px4.restart()
    unseen_cycle(r)
    if open_arm:
        assert r.code() == Code.PILOT_TOOK_OVER and r.core.flight.others
    else:
        r.run(4.9)
        assert r.phase == Phase.HANDED_OVER


def test_a_restart_of_px4_alone_is_nobodys_flight():
    r = Rig()
    r.px4.arm(RADIO)
    r.px4.disarm(RADIO)
    r.to(Phase.WAITING)
    r.px4.restart()
    r.give(r.status())
    assert not r.core.stepped_in and r.core.vehicle_state().last_mission_code == Code.MAP_LOST


def test_another_end_of_the_same_kind_of_flight_shows_a_new_flight():
    """The pilot armed with the same switch as before."""
    r = Rig()
    r.px4.arm(RADIO)
    r.run(1.0)
    r.px4.disarm(LANDING)
    r.to(Phase.WAITING)
    unseen_cycle(r, RADIO, RADIO)
    assert r.core.vehicle_state().last_mission_code == Code.PILOT_TOOK_OVER


def test_old_reasons_that_do_not_change_mean_nothing():
    """A pilot flew before the mission. PX4 still says so, and the first armed statuses of ours are lost."""
    r = Rig()
    r.px4.arm(RADIO)
    r.run(1.0)
    r.px4.disarm(RADIO)
    r.to(Phase.WAITING)
    r.takeoff()
    r.run(5.0, until=lambda: r.phase == Phase.TAKING_OFF)
    r.down.cut = {ft.Status}
    r.run(0.75)
    r.down.cut = set()
    r.run(20.0, until=lambda: r.code() is not None)
    assert r.code() == Code.OK
    r.land()
    r.run(20.0, until=lambda: r.code() is not None)
    assert (r.phase, r.code()) == (Phase.WAITING, Code.OK)


def test_somebody_elses_flight_never_settles_our_arm_command():
    """A ground station arms, flies in another mode, and selects Offboard later."""
    r = asked()
    r.px4.pilot_takes()
    r.px4.arm(COMMAND)
    r.give(r.status())
    r.px4.pilot_returns_offboard()
    r.give(r.status())
    r.px4.disarm(COMMAND)
    r.give(r.status())
    r.run(1.5)
    assert r.phase == Phase.IDLE
    assert r.ask(ft.BeginMission('m2')).message == 'clearing an old arm command, try again'


def test_a_pilot_who_was_there_before_the_armed_status_has_taken_over():
    r = asked()
    r.down.cut = {ft.Status}
    r.px4.arm(COMMAND)
    r.px4.pilot_takes()
    r.run(0.3)
    r.px4.pilot_returns_offboard()
    r.down.cut = set()
    r.give(r.status())
    assert is_silent(r)


@pytest.mark.parametrize('asked_to_land', [False, True])
def test_a_pilot_who_takes_over_during_a_failsafe_is_enough(asked_to_land):
    r = Rig().to(Phase.LANDING if asked_to_land else Phase.MOVING)
    if asked_to_land:
        r.run(5.0, until=lambda: r.sent(ft.AskToLand))
        r.run(0.2)
    r.give(r.status(pilot_took_over=True))
    assert (r.phase, r.code()) == (Phase.HANDED_OVER, Code.PILOT_TOOK_OVER)


@pytest.mark.parametrize('phase', [Phase.TAKING_OFF, Phase.MOVING, Phase.HOLDING, Phase.HOVERING, Phase.LANDING])
@pytest.mark.parametrize('reason', [RADIO, COMMAND])
def test_a_flight_is_over_once_px4_has_disarmed(phase, reason):
    r = Rig().to(phase)
    if phase == Phase.HOVERING:
        r.goto(0.0, 0.0, 5.0, settle_time=0.1)  # it is there already
    since = r.mark()
    r.down.cut = {ft.Status, ft.Landed}  # "landed" does not come
    r.give(r.status(armed=False, disarm_reason=LANDING))
    r.run(1.0)
    assert not r.sent(since=since) and r.code() is None  # no command, and nothing succeeds
    r.hold(0.1)
    r.run(1.0)
    assert not r.sent(since=since) and r.code() != Code.OK
    r.give(r.status(armed=True, arm_reason=reason))  # whoever it was, it was not us
    assert is_silent(r)


@pytest.mark.parametrize('end', ['cancel', 'large jump', 'end', 'land'])
def test_until_it_is_ours_only_the_ground_is_commanded(end):
    """Also when PX4 does not report the drone as landed. And five seconds without an answer are the limit."""
    r = asked()
    r.px4.landed, r.px4.down_since = False, math.inf
    r.give(r.landed(False))
    assert setpoints(jump_now(r, (0.4, 0.0), height=0.1)) == []
    r.run(0.3)
    assert near(r.aimed_at(), (0.0, 0.0, 0.0)) and not r.sent(ft.RestartSetpoint)
    ENDS[end](r)
    late = r.hold(until_replaced=True)
    since = r.mark()
    assert r.phase == Phase.LANDING and r.code(late) == Code.WRONG_PHASE
    r.run(5.0)
    assert r.phase == Phase.IDLE and not r.sent(ft.Heartbeat, ft.GotoSetpoint, ft.RestartSetpoint, since=since)
    assert r.core.vehicle_state().last_mission_code == Code.ARM_NOT_ANSWERED


def test_an_old_refusal_does_not_close_a_new_arm_command():
    """The first one is answered twice, and a report from before that answer comes late."""
    r = asked()
    r.px4.time += 0.01
    late = r.px4.status()
    refusal = r.ack('ARM', 1)
    r.give(refusal)
    r.up.waiting, r.up.cut, r.px4.answers_commands = [], {ft.Arm}, True
    second = r.takeoff()
    r.down.cut = {ft.Status}
    r.run(1.5)
    r.give(late)
    r.run(0.1)
    r.down.cut = set()
    r.run(2.0, until=lambda: len(r.sent(ft.Arm)) == 2)
    r.give(refusal)
    assert (r.phase, r.code(second)) == (Phase.TAKING_OFF, None)
    r.land()
    r.give(refusal)
    r.run(0.1)
    assert (r.phase, r.code()) == (Phase.LANDING, None)


@pytest.mark.parametrize('lead', [0.0, 0.1])
def test_our_own_armed_status_may_carry_the_stamp_of_the_command(lead):
    """The clock of a slow simulation stands still between the two. And a position may be ahead of the status."""
    r = Rig().to(Phase.PREPARING)
    r.run(2.0, until=lambda: r.px4.nav == OFFBOARD)
    r.px4.answers_commands = False
    while not r.sent(ft.Arm):
        r.px4.advance(DT)
        r.real += DT
        r.hear(r.px4.status(), r.landed(True), replace(r.px4.position(), stamp=r.now + 0.01 + lead))
        r.px4.time += 0.01
        r.give(r.progress(), ft.Tick())
    r.px4.arm(COMMAND)
    r.give(r.px4.status())
    assert r.phase == Phase.TAKING_OFF and r.core.vehicle_state().control == ft.Control.ADAPTER


@pytest.mark.parametrize('result', [1, 2, 3, 4, 6])
def test_a_refusal_may_carry_the_stamp_of_the_command(result):
    r = Rig().to(Phase.PREPARING)
    r.run(2.0, until=lambda: r.sent(ft.SelectOffboard))
    r.give(ft.Ack(r.now, ft.Sender.OFFBOARD, result))
    assert (r.phase, r.code()) == (Phase.WAITING, Code.PREPARATION_FAILED)
    r = asked()
    r.give(ft.Ack(r.now, ft.Sender.ARM, result))
    assert (r.phase, r.code()) == (Phase.WAITING, Code.PREPARATION_FAILED)


def test_in_progress_is_no_answer():
    r = Rig().to(Phase.PREPARING)
    r.px4.answers_commands = False
    r.run(2.0, until=lambda: r.sent(ft.SelectOffboard))
    r.give(r.ack('OFFBOARD', 5))
    r.run(5.1)
    assert (r.phase, r.code()) == (Phase.WAITING, Code.PREPARATION_FAILED)
    assert 'did not answer' in r.answers()[0].message
    r = asked()
    r.give(r.ack('ARM', 5))
    r.run(5.1)
    assert (r.phase, r.code()) == (Phase.IDLE, Code.ARM_NOT_ANSWERED)


def test_an_old_answer_about_offboard_does_not_count():
    r = Rig().to(Phase.PREPARING)
    old = [r.ack('OFFBOARD', result) for result in (2, 0)]
    r.px4.answers_commands = False
    r.run(2.0, until=lambda: r.sent(ft.SelectOffboard))
    for answer in old:
        r.give(answer)
    assert r.phase == Phase.PREPARING and r.code() is None
    r.run(5.1)
    assert (r.phase, r.code()) == (Phase.WAITING, Code.PREPARATION_FAILED)  # nor did "accepted" count


def test_an_old_answer_to_a_disarm_does_not_settle_an_arm_command():
    r = asked()
    r.run(4.0)
    old = r.ack('DISARM')
    r.run(1.2)
    assert r.sent(ft.Disarm)
    r.give(old)
    r.run(2.0)
    assert r.ask(ft.BeginMission('m2')).code == Code.NOT_READY


@pytest.mark.parametrize('kind', [ft.Status, ft.Landed])
def test_any_gap_in_the_reports_voids_an_answered_disarm(kind):
    r = unanswered(Rig())
    r.run(0.1)
    r.give(r.ack('DISARM'))
    old = {ft.Status: r.core.status, ft.Landed: r.core.landed}[kind]
    limit = {ft.Status: 2.5, ft.Landed: 3.5}[kind]
    r.px4.time = old.stamp + limit - 0.01
    r.hear(r.position(), r.landed(True) if kind is ft.Status else r.status())
    r.px4.time += 0.02  # one moment too long, and no tick sees it
    r.hear(r.status(), r.landed(True), r.position())
    r.give(ft.Tick())
    assert r.ask(ft.BeginMission('m2')).code == Code.NOT_READY


# ---- goals: order, cancelling, answers ----
def test_goals_that_come_together_keep_their_order():
    r = Rig().to(Phase.WAITING)
    high, low = ft.Takeoff('m1', 2, 0.2), ft.Takeoff('m1', 1, 4.0)
    r.give(high, low)
    assert (r.code(high), r.code(low), r.phase) == (Code.INVALID_REQUEST, Code.OUT_OF_ORDER, Phase.WAITING)


def test_a_finished_takeoff_is_off_the_ground():
    r = Rig().to(Phase.WAITING)
    r.takeoff()
    r.run(5.0, until=lambda: r.core.vehicle_state().armed)
    r.down.cut = {ft.Landed}
    for _ in range(300):
        r.give(r.landed(True))  # PX4 has not seen yet that it left the ground
        r.tick()
    assert abs(r.here[2] - 5.0) < 0.1 and r.code() is None
    r.down.cut = set()
    r.run(3.0, until=lambda: r.code() == Code.OK)


def test_nothing_is_reached_while_no_position_comes():
    r = Rig().to(Phase.HOVERING)
    r.goto(0.0, 0.0, 5.0, settle_time=0.4)  # it is there already
    r.run(0.2)
    r.down.cut = {ft.Position}
    r.run(1.0)
    assert (r.code(), r.phase) == (Code.PX4_DATA_LOST, Phase.HANDED_OVER)


def test_a_position_from_before_the_goal_does_not_count():
    r = Rig().to(Phase.HOVERING)
    r.down.cut = {ft.Position}
    r.run(0.4)
    r.goto(0.0, 0.0, 5.0, settle_time=0.3)  # it is there already
    r.give(r.status())
    r.give(r.position())
    r.px4.time += 0.29
    r.give(r.position())
    assert r.code() is None
    r.px4.time += 0.02
    r.give(r.position())
    assert r.code() == Code.OK


@pytest.mark.parametrize('height', [19.95, 1.0])
def test_the_ground_may_drift_in_the_last_step_before_arming(height):
    r = Rig().to(Phase.WAITING)
    r.takeoff(height)
    r.run(3.0, until=lambda: r.sent(ft.GotoSetpoint))
    r.px4.offset[2] += 0.1
    r.tick()
    if height == 1.0:
        assert r.sent(ft.Arm)
        r.run(1.0)
        assert near(r.aimed_at(), (0.0, 0.0, 1.0))
    else:
        assert r.code() == Code.OUTSIDE_LIMITS and not r.sent(ft.Arm)


def test_the_ground_may_drift_before_a_takeoff():
    r = Rig().to(Phase.WAITING)
    r.takeoff(20.0)
    r.px4.offset[2] += 0.2  # slowly, so PX4 counts no jump
    r.run(2.0)
    assert (r.code(), r.phase) == (Code.OUTSIDE_LIMITS, Phase.WAITING) and not r.sent(ft.Arm)
    r.takeoff(19.5)
    r.run(5.0, until=lambda: r.sent(ft.Arm))


def test_only_the_present_mission_can_be_ended():
    r = Rig().to(Phase.WAITING)
    r.ask(ft.EndMission('m1'))
    assert r.ask(ft.EndMission('m1')).accepted and not r.ask(ft.EndMission('')).accepted
    r.begin('m2')
    reply = r.ask(ft.EndMission('m1'))
    assert (reply.accepted, reply.code, r.phase) == (False, Code.WRONG_MISSION, Phase.WAITING)


def test_an_end_that_overtakes_its_begin_still_ends_that_mission():
    r = Rig().to(Phase.IDLE)
    assert r.ask(ft.EndMission('m1')).code == Code.WRONG_MISSION
    reply = r.begin()
    assert (reply.accepted, reply.code, r.phase) == (False, Code.WRONG_MISSION, Phase.IDLE)
    assert r.begin('m2').accepted


def test_goal_numbers_only_grow_also_after_a_refusal():
    r = Rig().to(Phase.HOVERING)
    r.sequence = 9
    r.goto(100.0, 0.0, 5.0)
    assert r.code() == Code.OUTSIDE_LIMITS
    r.sequence = 7
    late = r.goto(5.0, 0.0, 5.0)
    r.sequence = 9
    same = r.goto(5.0, 0.0, 5.0)
    assert r.code(late) == r.code(same) == Code.OUT_OF_ORDER and r.phase == Phase.HOVERING
    assert r.core.vehicle_state().last_sequence == 10


def test_a_goal_of_another_mission_does_not_count():
    r = Rig().to(Phase.HOVERING)
    stray = ft.Hold('m0', 50, 1.0)
    r.give(stray)
    assert r.code(stray) == Code.WRONG_MISSION
    r.goto(5.0, 0.0, 5.0)
    assert r.phase == Phase.MOVING


def test_a_refused_goal_does_not_touch_the_motion():
    r = Rig().to(Phase.MOVING)
    goal, aim = r.last, r.aimed_at()
    r.goto(100.0, 0.0, 5.0)
    r.run(0.5)
    assert r.code() == Code.OUTSIDE_LIMITS and r.code(goal) is None and r.aimed_at() == aim


def test_a_cancelled_goal_cannot_start_later():
    r = Rig().to(Phase.MOVING)
    going = r.last
    r.cancelled_through = going.sequence + 1
    r.run(0.1)
    assert r.code(going) == Code.CANCELLED and r.phase == Phase.HOVERING
    late = r.goto(5.0, 0.0, 5.0)
    assert r.code(late) == Code.CANCELLED and r.phase == Phase.HOVERING
    r.goto(5.0, 0.0, 5.0)
    assert r.code() is None and r.phase == Phase.MOVING


def test_a_cancel_and_its_goal_in_the_same_step():
    r = Rig().to(Phase.HOVERING)
    goal = ft.GoTo('m1', 5, ft.Point('mission', 5.0, 0.0, 5.0))
    r.give(goal, ft.Cancel('m1', 5))
    assert r.code(goal) == Code.CANCELLED and r.phase == Phase.HOVERING


def test_a_late_cancel_does_not_stop_the_goal_that_replaced_it():
    r = Rig().to(Phase.MOVING)
    old = r.last
    r.goto(5.0, 5.0, 5.0)
    r.cancel(old)
    assert r.code(old) == Code.REPLACED and r.code() is None and r.phase == Phase.MOVING


def test_cancelling_is_answered_when_braking_begins():
    r = Rig().to(Phase.MOVING)
    r.cancel()
    assert r.code() == Code.CANCELLED and math.hypot(*r.px4.velocity) > 1.5
    assert r.answers()[0].final_pose[:3] == pytest.approx(r.here)
    r.goto(5.0, 0.0, 5.0)  # the next goal may come while it brakes
    assert r.phase == Phase.MOVING


def test_a_landing_cannot_be_cancelled():
    r = Rig().to(Phase.LANDING)
    reply = r.cancel()
    r.cancelled_through = r.last.sequence
    assert (reply.accepted, reply.code) == (False, Code.WRONG_PHASE)
    r.run(30.0, until=lambda: r.code() is not None)
    assert (r.code(), r.phase) == (Code.OK, Phase.WAITING)


def test_a_mission_may_fly_again_after_an_ordinary_landing_but_not_after_its_end():
    r = Rig().to(Phase.LANDING)
    r.run(30.0, until=lambda: r.phase == Phase.WAITING)
    r.takeoff()
    r.run(20.0, until=lambda: r.code() is not None)
    assert r.code() == Code.OK
    r.ask(ft.EndMission('m1'))
    r.takeoff()
    assert r.code() == Code.WRONG_PHASE
    r.run(30.0, until=lambda: r.phase == Phase.IDLE)
    r.takeoff()
    assert r.code() == Code.WRONG_MISSION and len(r.sent(ft.Arm)) == 2


@pytest.mark.parametrize(
    'goal',
    [
        ft.Takeoff('m1', 1, 0.9),
        ft.Takeoff('m1', 1, math.nan),
        ft.Takeoff('m1', 1, 3.0, timeout=-1.0),
        ft.Takeoff('m1', 1, 3.0, max_climb_speed=math.inf),
    ],
)
def test_bad_takeoffs(goal):
    r = Rig().to(Phase.WAITING)
    r.give(goal)
    assert (r.code(goal), r.phase) == (Code.INVALID_REQUEST, Phase.WAITING)


@pytest.mark.parametrize(
    'changes',
    [
        {'tolerance': math.nan},
        {'tolerance': -1.0},
        {'settle_time': math.inf},
        {'timeout': -1.0},
        {'max_horizontal_speed': -1.0},
        {'heading': math.nan},
        {'heading_mode': 9},
        {'target': ft.Point('mission', math.nan, 0.0, 5.0)},
    ],
)
def test_bad_gotos(changes):
    r = Rig().to(Phase.HOVERING)
    goal = replace(ft.GoTo('m1', 5, ft.Point('mission', 1.0, 0.0, 5.0)), **changes)
    r.give(goal)
    assert (r.code(goal), r.phase) == (Code.INVALID_REQUEST, Phase.HOVERING)


NUMBERS = [f.name for f in fields(ft.Numbers) if f.name != 'supervisor']


@pytest.mark.parametrize('value', [math.nan, math.inf, -math.inf, -1.0])
@pytest.mark.parametrize('name', NUMBERS)
def test_a_vehicle_with_a_number_that_is_none_does_not_start(name, value):
    with pytest.raises(ValueError, match=f'{name} is {value}: it must be a finite number'):
        Rig(ft.Numbers(**{name: value}))


@pytest.mark.parametrize(
    'name',
    [
        'brake_divisor',
        'default_horizontal_speed',
        'default_vertical_speed',
        'default_yaw_rate',
        'max_horizontal_speed',
        'max_climb_speed',
        'max_descent_speed',
        'max_yaw_rate',
    ],
)
def test_a_vehicle_that_cannot_work_out_a_time_or_a_stop_does_not_start(name):
    with pytest.raises(ValueError, match=f'{name} is 0'):
        Rig(ft.Numbers(**{name: 0.0}))


@pytest.mark.parametrize('supervisor', ['radio', 'ground_station', ''])
def test_a_vehicle_with_another_supervisor_does_not_start(supervisor):
    with pytest.raises(ValueError, match='not built'):
        Rig(ft.Numbers(supervisor=supervisor))


@pytest.mark.parametrize(
    ('numbers', 'message'),
    [
        ({'tolerance': 1.1}, 'tolerance is 1.1: it must not be above max_tolerance, which is 1'),
        ({'max_tolerance': 0.3}, 'tolerance is 0.4: it must not be above max_tolerance, which is 0.3'),
        ({'hover_limit': 15.0}, 'hover_warning is 20: it must not be above hover_limit, which is 15'),
    ],
)
def test_a_vehicle_with_two_numbers_that_do_not_fit_together_does_not_start(numbers, message):
    with pytest.raises(ValueError, match=message):
        Rig(ft.Numbers(**numbers))


# ---- frames and heading ----
def test_frames():
    r = Rig().to(Phase.HOVERING)  # the drone faces 0.5 rad, in every one of these
    r.goto(10.0, 2.0, 6.0)
    r.run(0.1)
    assert near(r.aimed_at(), (10.0, 2.0, 6.0))
    r.goto(10.0, 0.0, 6.0, frame='takeoff')
    r.run(0.1)
    assert near(r.aimed_at(), (10.0 * math.cos(0.5), 10.0 * math.sin(0.5), 6.0))
    r.run(10.0)
    r.goto(0.0, 0.0, 6.0, heading_mode=ft.Heading.ANGLE, heading=math.pi / 2)
    r.run(20.0, until=lambda: r.code() == Code.OK)
    x, y, z = r.here
    r.goto(3.0, 1.0, -0.5, frame='body_level', stamp=r.now - 0.4)
    r.run(0.1)
    assert near(r.aimed_at(), (x - 1.0, y + 3.0, z - 0.5), 0.05)  # it faces north now


@pytest.mark.parametrize(
    'frame, age', [('', None), ('map', 0.0), ('body_level', None), ('body_level', 0.5), ('body_level', -0.1)]
)
def test_frames_that_are_refused(frame, age):
    r = Rig().to(Phase.HOVERING)
    r.goto(1.0, 0.0, 5.0, frame=frame, stamp=None if age is None else r.now - age)
    assert r.code() == Code.UNKNOWN_FRAME
    point = ft.Point(frame, 1.0, 0.0, 5.0, None if age is None else r.now - age)
    r.goto(5.0, 0.0, 5.0, heading_mode=ft.Heading.FACE_POINT, face_point=point)
    assert r.code() == Code.UNKNOWN_FRAME


def test_mission_and_takeoff_stay_the_same_after_a_second_takeoff():
    r = Rig().to(Phase.HOVERING)
    r.goto(8.0, 0.0, 5.0, heading_mode=ft.Heading.ANGLE, heading=2.0)
    r.run(20.0, until=lambda: r.code() == Code.OK)
    r.land()
    r.run(30.0, until=lambda: r.phase == Phase.WAITING)
    r.takeoff(3.0)
    r.run(20.0, until=lambda: r.code() == Code.OK)
    assert near(r.aimed_at(), (8.0, 0.0, 3.0), 0.5)
    r.goto(2.0, 0.0, 5.0, frame='takeoff')
    r.run(0.1)
    assert near(r.aimed_at(), (2.0 * math.cos(0.5), 2.0 * math.sin(0.5), 5.0))


def heading_after(r, seconds=0.1):
    r.run(seconds)
    return r.sent(ft.GotoSetpoint)[-1].heading


def test_keep_holds_the_last_commanded_heading():
    r = Rig().to(Phase.HOVERING)
    assert heading_after(r) == pytest.approx(0.5)
    r.goto(20.0, 0.0, 5.0, heading_mode=ft.Heading.ANGLE, heading=2.0)
    r.run(0.5)
    r.goto(20.0, 5.0, 5.0)  # sent before the turn is over
    assert heading_after(r) == pytest.approx(2.0)
    r.cancel()
    assert heading_after(r) == pytest.approx(2.0)


def test_an_angle_is_in_the_frame_of_the_goal_and_must_be_reached():
    r = Rig().to(Phase.HOVERING)
    r.goto(1.0, 0.0, 5.0, frame='takeoff', heading_mode=ft.Heading.ANGLE, heading=1.0, max_yaw_rate=0.1)
    assert heading_after(r) == pytest.approx(1.5)
    r.run(6.0)
    assert r.code() is None  # there, but still turning: 1 rad takes 10 s
    r.run(8.0)
    assert r.code() == Code.OK and abs(r.px4.heading - 1.5) < math.radians(6)
    r.goto(1.0, 0.0, 0.0, frame='body_level', stamp=r.now, heading_mode=ft.Heading.ANGLE, heading=-1.0)
    assert heading_after(r) == pytest.approx(r.px4.heading - 1.0, abs=0.1)


def test_face_a_point_follows_it_and_keeps_the_heading_above_it():
    r = Rig().to(Phase.HOVERING)
    r.goto(10.0, 0.0, 5.0, heading_mode=ft.Heading.FACE_POINT, face_point=ft.Point('mission', 5.0, 2.0, 0.0))
    assert heading_after(r) == pytest.approx(math.atan2(2.0, 5.0), abs=0.05)
    r.run(4.0)
    x, y, _ = r.here
    assert heading_after(r, DT) == pytest.approx(math.atan2(2.0 - y, 5.0 - x), abs=0.15)
    r.run(10.0)
    r.goto(0.0, 0.0, 5.0, heading_mode=ft.Heading.FACE_POINT, face_point=ft.Point('mission', 5.0, 0.0, 0.0))
    headings = set()
    for _ in range(200):
        r.tick()
        if abs(r.here[0] - 5.0) < 0.4:
            headings.add(r.sent(ft.GotoSetpoint)[-1].heading)
    assert len(headings) == 1  # flying over it does not spin the drone


def test_face_the_path():
    r = Rig().to(Phase.HOVERING)
    r.goto(5.0, 5.0, 5.0, heading_mode=ft.Heading.FACE_PATH)
    assert heading_after(r) == pytest.approx(math.pi / 4, abs=0.02)
    r.run(15.0)
    r.goto(5.0, 4.7, 8.0, heading_mode=ft.Heading.FACE_PATH)
    assert heading_after(r) == pytest.approx(math.pi / 4, abs=0.02)  # too short sideways


def test_a_takeoff_does_not_turn_on_the_ground():
    r = Rig().to(Phase.WAITING)
    r.takeoff()
    for _ in range(100):
        if r.px4.landed:
            assert all(goal.heading is None for goal in r.sent(ft.GotoSetpoint))
        r.tick()
    assert not r.px4.landed
    assert r.sent(ft.GotoSetpoint)[-1].heading == 0.5


def test_arriving_means_slow_as_well():
    r = Rig().to(Phase.HOVERING)
    r.goto(0.0, 0.0, 5.0)
    for _ in range(60):  # it shakes, but never leaves the place
        r.px4.velocity[0] = 1.0 if r.here[0] < 0.0 else -1.0
        r.tick()
    assert r.code() is None
    r.run(3.0)
    assert r.code() == Code.OK


# ---- limits ----
@pytest.mark.parametrize(
    'target, fields, word',
    [
        ((50.1, 0.0, 5.0), {}, 'max_radius'),
        ((0.0, 0.0, 20.1), {}, 'max_height'),
        ((0.0, 0.0, 0.2), {}, 'min_height'),
        ((9.0, 0.0, 5.0), {'max_horizontal_speed': 5.1}, 'sideways'),
        ((0.0, 0.0, 9.0), {'max_vertical_speed': 2.1}, 'vertical'),
        ((0.0, 0.0, 2.0), {'max_vertical_speed': 1.6}, 'vertical'),
        ((9.0, 0.0, 5.0), {'max_yaw_rate': 1.1}, 'turning'),
        ((9.0, 0.0, 5.0), {'tolerance': 1.1}, 'a tolerance of 1.1 m is above the limit of 1 m'),
    ],
)
def test_the_vehicles_limits(target, fields, word):
    r = Rig().to(Phase.HOVERING)
    r.goto(*target, **fields)
    assert r.code() == Code.OUTSIDE_LIMITS and word in r.answers()[0].message


def test_a_goal_may_ask_for_the_loosest_tolerance_of_the_vehicle():
    r = Rig(ft.Numbers(max_tolerance=2.0)).to(Phase.HOVERING)
    r.goto(9.0, 0.0, 5.0, tolerance=2.0)
    r.run(20.0)
    assert r.code() == Code.OK
    r.goto(0.0, 0.0, 5.0, tolerance=2.1)
    assert r.code() == Code.OUTSIDE_LIMITS


def test_the_missions_limits_are_stricter_and_never_quietly_lowered():
    r = Rig().to(Phase.IDLE)
    for wrong in ({'max_horizontal_speed': 5.5}, {'max_radius': 60.0}, {'set_heights': True, 'max_height': 25.0}):
        assert r.begin(f'{wrong}', **wrong).code == Code.OUTSIDE_LIMITS
    assert r.begin('a', max_climb_speed=math.nan).code == Code.INVALID_REQUEST
    assert r.begin('b', set_heights=True, min_height=5.0, max_height=4.0).code == Code.INVALID_REQUEST
    begun = r.begin(max_horizontal_speed=1.5, max_radius=10.0, set_heights=True, min_height=2.0, max_height=6.0)
    assert begun.accepted and (begun.limits.max_horizontal_speed, begun.limits.max_climb_speed) == (1.5, 2.0)
    r.takeoff(7.0)
    assert r.code() == Code.OUTSIDE_LIMITS
    r.takeoff(1.5)
    assert r.code() == Code.OUTSIDE_LIMITS
    r.takeoff(4.0)
    r.run(20.0, until=lambda: r.code() == Code.OK)
    r.goto(10.0, 0.0, 5.0)
    r.run(0.1)
    assert r.sent(ft.GotoSetpoint)[-1].max_horizontal_speed == 1.5  # the default is 2, the mission allows less
    for target in ((10.5, 0.0, 5.0), (0.0, 0.0, 6.5), (0.0, 0.0, 1.5)):
        r.goto(*target)
        assert r.code() == Code.OUTSIDE_LIMITS
    r.goto(5.0, 0.0, 5.0, max_horizontal_speed=2.0)
    assert r.code() == Code.OUTSIDE_LIMITS


def test_default_speeds_and_the_limits_themselves():
    r = Rig().to(Phase.HOVERING)
    r.goto(10.0, 0.0, 10.0)  # 5 s for both
    r.run(0.1)
    goal = r.sent(ft.GotoSetpoint)[-1]
    speeds = (goal.max_horizontal_speed, goal.max_vertical_speed, goal.max_yaw_rate)
    assert speeds == pytest.approx((2.0, 1.0, math.radians(45)), rel=0.01)
    r.goto(50.0, 0.0, 20.0, max_horizontal_speed=5.0, max_vertical_speed=2.0)
    assert r.code() is None


def test_flying_low_allows_short_steps_and_refuses_long_ones():
    r = Rig().to(Phase.HOVERING)  # hovering at (0, 0, 5)
    # Ends below low_height (1 m): > 1 m sideways is refused with "come closer first", and does not touch the motion.
    r.goto(1.1, 0.0, 0.5)
    assert r.code() == Code.OUTSIDE_LIMITS and 'come closer first' in r.answers()[0].message
    # Straight down to 0.4 m succeeds.
    r.goto(0.0, 0.0, 0.4, tolerance=0.1)
    r.run(20.0, until=lambda: r.code() == Code.OK)
    assert r.here[2] == pytest.approx(0.4, abs=0.1)
    # Begins below 1 m: > 1 m sideways is refused with "climb first", whether ending low or high.
    for target in ((1.2, 0.0, 0.4), (5.0, 0.0, 3.0)):
        r.goto(*target)
        assert r.code() == Code.OUTSIDE_LIMITS and 'climb first' in r.answers()[0].message
    # Short step sideways while low (0.8 m) succeeds.
    r.goto(0.8, 0.0, 0.4, tolerance=0.1)
    r.run(10.0, until=lambda: r.code() == Code.OK)
    assert r.here[0] == pytest.approx(0.8, abs=0.1)
    # Climbing straight up from below 1 m succeeds, and Hold / Land still work low.
    r.hold(0.5)
    r.run(5.0, until=lambda: r.code() == Code.OK)
    r.goto(0.8, 0.0, 2.0)
    r.run(10.0, until=lambda: r.code() == Code.OK)
    # Now above 1 m again, long sideways travel is allowed.
    r.goto(10.0, 0.0, 2.0)
    assert r.code() is None


def test_flying_low_exact_limits_and_takeoff_minimum():
    r = Rig().to(Phase.WAITING)
    # Takeoff still needs min_takeoff_height (1 m), even though min_height is 0.3 m.
    r.takeoff(0.5)
    assert r.code() == Code.INVALID_REQUEST
    r.takeoff(1.0)
    r.run(20.0, until=lambda: r.code() == Code.OK)
    # Exactly at low_height (1.0 m): not below it, so flying > 1 m sideways at 1.0 m is allowed.
    r.px4.place = [0.0, 0.0, 1.0]
    r.px4.velocity = [0.0, 0.0, 0.0]
    r.give(r.position())
    r.goto(5.0, 0.0, 1.0)
    assert r.code() is None
    r.hold(until_replaced=True)  # end the distant leg before asking to descend
    # Descending to exactly min_height (0.3 m) at exactly low_sideways (1.0 m, diagonal 0.6/0.8) is allowed.
    r.px4.place = [0.0, 0.0, 2.0]
    r.px4.velocity = [0.0, 0.0, 0.0]
    r.give(r.position())
    r.goto(0.6, 0.8, 0.3)
    assert r.code() is None
    # A hair past low_sideways is refused, and below min_height (0.3 m) is refused as min_height.
    r.goto(0.0, 0.0, 0.29)
    assert r.code() == Code.OUTSIDE_LIMITS and 'min_height' in r.answers()[0].message
    r.goto(1.01, 0.0, 0.3)
    assert r.code() == Code.OUTSIDE_LIMITS and 'come closer first' in r.answers()[0].message


def test_flying_low_when_replacing_a_goal_in_flight():
    r = Rig().to(Phase.HOVERING)
    r.goto(0.0, 0.0, 0.4, tolerance=0.1)
    # While still descending past 0.7 m, the drone is below 1 m: a 2 m sideways replacement is refused ("climb first").
    r.run(15.0, until=lambda: r.here[2] < 0.8)
    first = r.last
    r.goto(2.0, 0.0, 3.0)
    assert r.code() == Code.OUTSIDE_LIMITS and 'climb first' in r.answers()[0].message
    assert r.code(first) is None  # original descent continues untouched
    # A replacement within 1 m sideways from here replaces it.
    r.goto(0.8, 0.0, 0.6, tolerance=0.1)
    assert r.code(first) == Code.REPLACED and r.code() is None
    r.run(10.0, until=lambda: r.here[0] > 0.6)
    # Once close enough, wait until the drone is also slow enough to accept another low step.
    second = r.last
    r.goto(1.5, 0.0, 0.6, tolerance=0.1)
    assert r.code() == Code.OUTSIDE_LIMITS and r.code(second) is None
    r.run(3.0, until=lambda: math.hypot(*r.px4.velocity[:2]) <= 0.5)
    r.goto(1.5, 0.0, 0.6, tolerance=0.1)
    assert r.code(second) == Code.REPLACED and r.code() is None


def test_low_goal_checks_horizontal_speed_only():
    r = Rig().to(Phase.HOVERING)
    r.px4.place[2] = 0.72
    r.give(r.position(velocity=(0.3, 0.4, -0.9)))
    old = r.goto(0.0, 0.0, 0.5)
    assert r.code() is None
    r.give(r.position(velocity=(-0.4, 0.4, 0.0)))
    r.goto(0.0, 0.0, 0.6)
    assert r.code() == Code.OUTSIDE_LIMITS and r.code(old) is None
    text = r.answers()[0].message
    assert '0.72 m' in text and '0.57 m/s' in text and 'low_speed' in text and 'Hold' in text
    r.goto(0.0, 0.0, 1.0)
    assert r.code() is None and r.code(old) == Code.REPLACED


def test_low_goal_checks_running_target_before_speed_builds():
    r = Rig().to(Phase.HOVERING)
    old = r.goto(0.8, 0.61, 5.0)
    r.goto(0.0, 0.0, -4.5, frame='body_level', stamp=r.now)
    assert r.code() == Code.OUTSIDE_LIMITS and r.code(old) is None
    text = r.answers()[0].message
    assert 'running' in text and 'come closer' in text and '1.00 m' in text
    r.goto(0.6, 0.8, 1.0)
    assert r.code() is None and r.code(old) == Code.REPLACED
    r.goto(0.0, 0.0, 0.3)
    assert r.code() is None  # old target exactly 1 m away, height difference does not count


def test_low_goal_waits_for_braking():
    for cause in ('hold', 'cancel', 'timeout'):
        r = Rig().to(Phase.HOVERING)
        r.goto(6.0, 0.0, 5.0, timeout=0.1)
        r.give(r.position(velocity=(0.0, 0.0, -0.6)))
        if cause == 'hold':
            r.hold(until_replaced=True)
        elif cause == 'cancel':
            r.cancel()
        else:
            r.px4.time += 0.11
            r.give(r.position(velocity=(0.0, 0.0, -0.6)))
            assert r.code() == Code.TIMEOUT
        old = r.last
        r.goto(0.0, 0.0, 0.4)
        assert r.code() == Code.OUTSIDE_LIMITS
        assert 'braking' in r.answers()[0].message and 'wait' in r.answers()[0].message
        if cause == 'hold':
            assert r.code(old) is None
            r.give(r.position(velocity=(0.0, 0.0, 0.0)))
            r.goto(0.0, 0.0, 0.4)
        else:
            r.goto(0.0, 0.0, 1.0)
        assert r.code() is None


def test_vehicle_low_speed_applies_at_its_own_height():
    r = Rig(ft.Numbers(low_height=2.0, low_speed=0.25)).to(Phase.HOVERING)
    r.give(r.position(velocity=(0.26, 0.0, 0.0)))
    r.goto(0.0, 0.0, 1.5)
    assert r.code() == Code.OUTSIDE_LIMITS and '0.25 m/s' in r.answers()[0].message


def test_flying_low_with_body_level_targets():
    r = Rig().to(Phase.HOVERING)
    r.goto(0.0, 0.0, 2.0, heading_mode=ft.Heading.ANGLE, heading=math.pi / 2, tolerance=0.1)
    r.run(20.0, until=lambda: r.code() == Code.OK)
    # Target ends at 0.5 m: > 1 m forward in body_level is refused ("come closer first").
    r.goto(1.5, 0.0, -1.5, frame='body_level', stamp=r.now)
    assert r.code() == Code.OUTSIDE_LIMITS and 'come closer first' in r.answers()[0].message
    # Exact 1.0 m diagonal in body_level down to 0.5 m is accepted.
    r.goto(0.6, 0.8, -1.5, frame='body_level', stamp=r.now, tolerance=0.1)
    assert r.code() is None
    r.run(20.0, until=lambda: r.code() == Code.OK)
    assert r.here[2] == pytest.approx(0.5, abs=0.1)
    # Starting at 0.5 m: 1.5 m sideways in body_level climbing to 2.0 m is refused ("climb first").
    r.goto(1.5, 0.0, 1.5, frame='body_level', stamp=r.now)
    assert r.code() == Code.OUTSIDE_LIMITS and 'climb first' in r.answers()[0].message
    # Straight climb in body_level is accepted.
    r.goto(0.0, 0.0, 1.5, frame='body_level', stamp=r.now)
    assert r.code() is None


def test_mission_can_raise_min_height_never_lower_it_or_change_low_flight():
    r = Rig().to(Phase.IDLE)
    assert r.begin('too_low', set_heights=True, min_height=0.2, max_height=10.0).code == Code.OUTSIDE_LIMITS
    begun = r.begin('raised', set_heights=True, min_height=0.8, max_height=10.0)
    assert begun.accepted and begun.limits.min_height == 0.8
    r.takeoff(2.0)
    r.run(20.0, until=lambda: r.code() == Code.OK)
    r.goto(0.0, 0.0, 0.6)
    assert r.code() == Code.OUTSIDE_LIMITS and 'min_height' in r.answers()[0].message
    r.goto(2.0, 0.0, 0.9)
    assert r.code() == Code.OUTSIDE_LIMITS and 'come closer first' in r.answers()[0].message
    r.goto(0.5, 0.0, 0.9)
    assert r.code() is None


def test_vehicle_with_min_height_above_low_height_and_low_min_takeoff_height():
    # min_height (2.0) > low_height (1.0), and min_takeoff_height (1.0) < min_height (2.0).
    r = Rig(ft.Numbers(min_height=2.0, low_height=1.0, low_sideways=1.0, min_takeoff_height=1.0)).to(Phase.WAITING)
    r.takeoff(0.8)
    assert r.code() == Code.INVALID_REQUEST
    r.takeoff(1.5)
    assert r.code() == Code.OUTSIDE_LIMITS and 'min_height' in r.answers()[0].message
    r.takeoff(3.0)
    r.run(20.0, until=lambda: r.code() == Code.OK)
    r.goto(10.0, 0.0, 2.0)
    assert r.code() is None
    # If pushed below low_height (0.8 m), the low-flight limit still requires climbing first.
    r.px4.place = [0.0, 0.0, 0.8]
    r.px4.velocity = [0.0, 0.0, 0.0]
    r.run(0.1)
    r.goto(5.0, 0.0, 3.0)
    assert r.code() == Code.OUTSIDE_LIMITS and 'climb first' in r.answers()[0].message
    r.goto(0.0, 0.0, 3.0)
    assert r.code() is None


def test_arrival_tolerance_and_small_height_jump_near_min_height():
    r = Rig().to(Phase.HOVERING)
    # Default tolerance (0.4 m) accepts a goal at min_height (0.3 m) and arrives within 0.4 m.
    r.goto(0.0, 0.0, 0.3)
    r.run(20.0, until=lambda: r.code() is not None)
    assert r.code() == Code.OK and r.here[2] == pytest.approx(0.3, abs=0.4)
    # With a tighter tolerance, a small height jump shifts origin and goal together, so the goal stays flown.
    r.goto(0.0, 0.0, 2.0)
    r.run(15.0, until=lambda: r.code() == Code.OK)
    r.goto(0.0, 0.0, 0.3, tolerance=0.1)
    r.run(15.0, until=lambda: r.here[2] < 1.0)
    r.px4.jump(height=-0.25)
    r.run(20.0, until=lambda: r.code() is not None)
    assert r.code() == Code.OK and r.here[2] == pytest.approx(0.3, abs=0.1)
    # If pushed below min_height (0.2 m), climbing straight up is allowed while going far sideways is refused.
    r.px4.place[2] = 0.2
    r.give(r.position())
    r.goto(3.0, 0.0, 2.0)
    assert r.code() == Code.OUTSIDE_LIMITS and 'climb first' in r.answers()[0].message
    r.goto(0.0, 0.0, 2.0)
    assert r.code() is None


def test_vehicle_custom_low_flight_limits():
    r = Rig(ft.Numbers(low_height=2.0, low_sideways=0.5)).to(Phase.HOVERING)
    r.goto(0.6, 0.0, 1.5)
    assert r.code() == Code.OUTSIDE_LIMITS and 'come closer first' in r.answers()[0].message
    r.goto(0.5, 0.0, 1.5, tolerance=0.1)
    r.run(20.0, until=lambda: r.code() == Code.OK)
    r.goto(1.1, 0.0, 3.0)
    assert r.code() == Code.OUTSIDE_LIMITS and 'climb first' in r.answers()[0].message
    r.goto(1.0, 0.0, 3.0)
    assert r.code() is None
    # When low_height is below min_height, the sideways rule never applies to goals within the allowed space.
    low_off = Rig(ft.Numbers(min_height=0.3, low_height=0.2, low_sideways=1.0)).to(Phase.HOVERING)
    low_off.goto(5.0, 0.0, 0.3, tolerance=0.1)
    low_off.run(25.0, until=lambda: low_off.code() == Code.OK)
    low_off.goto(10.0, 0.0, 0.3)
    assert low_off.code() is None
    low_off.goto(10.0, 0.0, 0.25)
    assert low_off.code() == Code.OUTSIDE_LIMITS and 'min_height' in low_off.answers()[0].message


def fly_slope(x, z, height=6.0, before=None, **fields):
    """From above the start to x, and z higher. Returns the rig, the goals sent, and how far it was from the line."""
    r = Rig()
    r.run(6.0)
    assert r.begin().accepted
    r.takeoff(height)
    r.run(30.0, until=lambda: r.code() == Code.OK)
    r.run(1.0)
    if before:
        before(r)
    start, since, away = r.here, r.mark(), []
    r.goto(x, 0.0, start[2] + z, **fields)
    way, length = (x - start[0], 0.0, z), math.hypot(x - start[0], z) or 1.0

    def look():
        gap = [a - b for a, b in zip(r.here, start, strict=True)]
        along = max(0.0, min(length, sum(a * b for a, b in zip(gap, way, strict=True)) / length))
        away.append(math.dist(gap, [along * part / length for part in way]))
        return r.code() is not None

    began = r.now
    r.run(90.0, until=look)
    assert r.code() == Code.OK
    goals = [goal for goal in r.sent(ft.GotoSetpoint, since=since) if goal.max_horizontal_speed is not None]
    return r, goals, max(away), r.now - began


@pytest.mark.parametrize(
    'x, z, fields, fastest',
    [
        (12.0, 5.0, {}, (2.0, 0.83)),
        (12.0, -4.0, {}, (2.0, 0.67)),
        (40.0, 5.0, {}, (2.0, 0.25)),
        (4.0, 8.0, {}, (0.5, 1.0)),
        (12.0, 5.0, {'max_horizontal_speed': 3.0, 'max_vertical_speed': 0.5}, (1.2, 0.5)),
        (12.0, 5.0, {'max_horizontal_speed': 5.0, 'max_vertical_speed': 2.0}, (4.8, 2.0)),
    ],
    ids=['up', 'down', 'long and flat', 'steep', 'slow climb asked for', 'fast'],
)
def test_on_a_sloped_leg_both_movements_end_together(x, z, fields, fastest):
    _, goals, away, _ = fly_slope(x, z, **fields)
    first = goals[0]
    assert (first.max_horizontal_speed, first.max_vertical_speed) == pytest.approx(fastest, abs=0.02)
    limits = fields.get('max_horizontal_speed', 2.0), fields.get('max_vertical_speed', 1.0)
    assert all(0 < goal.max_horizontal_speed <= limits[0] for goal in goals)
    assert all(0 < goal.max_vertical_speed <= limits[1] for goal in goals)
    # At high speeds the simulated drone here speeds up at another rate in each direction. PX4 does not.
    assert away < (0.35 if fastest[0] < 3.0 else 0.8)


@pytest.mark.parametrize('x, z', [(20.0, 0.0), (20.0, 0.005), (0.0, 6.0), (0.05, 6.0), (0.0, 0.0)])
def test_a_leg_that_is_almost_level_or_almost_vertical_never_gets_a_speed_of_zero(x, z):
    _, goals, away, _ = fly_slope(x, z)
    assert all(goal.max_horizontal_speed >= 0.02 and goal.max_vertical_speed >= 0.02 for goal in goals)
    assert away < 0.2


def test_a_drone_that_sinks_away_from_a_level_leg_gets_the_speed_to_come_back():
    """It falls when the goal comes, so soon there is height left to go that nobody knew of at first."""

    def falls(r):
        r.goto(0.0, 0.0, 1.5, max_vertical_speed=1.5)
        r.run(20.0, until=lambda: r.px4.velocity[2] < -1.4)

    for x in (12.0, 2.0):
        r, _, _, took = fly_slope(x, 0.0, height=10.0, before=falls)
        assert took < x / 2.0 + 5.0 and r.here[2] > 1.0


@pytest.mark.parametrize('kind', ['goto', 'takeoff'])
@pytest.mark.parametrize('own', [1.5, 0.5])
def test_a_climb_that_went_too_far_comes_back_with_the_limit_for_descending(kind, own):
    r = Rig().to(Phase.WAITING)
    r.ask(ft.EndMission('m1', True, ''))
    r.run(1.0)
    assert r.begin('m2', max_descent_speed=own).accepted
    r.takeoff(**({'max_climb_speed': 2.0} if kind == 'takeoff' else {}))
    if kind == 'goto':
        r.run(30.0, until=lambda: r.code() == Code.OK)
        r.goto(0.0, 0.0, 9.0, max_vertical_speed=2.0)
    r.run(30.0, until=lambda: r.here[2] > 3.0 and r.sent(ft.GotoSetpoint)[-1].max_vertical_speed == 2.0)
    r.px4.place[2] = 12.0  # a gust
    r.run(0.1)
    assert r.sent(ft.GotoSetpoint)[-1].max_vertical_speed == own


def test_a_descent_that_went_too_far_comes_back_with_the_limit_for_climbing():
    r = Rig().to(Phase.WAITING)
    r.ask(ft.EndMission('m1', True, ''))
    r.run(1.0)
    assert r.begin('m2', max_climb_speed=0.5).accepted
    r.takeoff()
    r.run(40.0, until=lambda: r.code() == Code.OK)
    r.goto(0.0, 0.0, 3.0, max_vertical_speed=1.5)
    r.run(0.1)
    assert r.sent(ft.GotoSetpoint)[-1].max_vertical_speed == 1.5
    r.px4.place[2] = 2.0
    r.run(0.1)
    assert r.sent(ft.GotoSetpoint)[-1].max_vertical_speed == 0.5


def test_the_speeds_fit_again_after_a_small_jump_and_when_the_goal_is_replaced():
    r = Rig().to(Phase.HOVERING)
    r.goto(30.0, 0.0, 5.0)
    r.run(5.0)
    x, _, z = r.here
    r.goto(x + 10.0, 0.0, z + 8.0)
    r.run(0.05)
    goal = r.sent(ft.GotoSetpoint)[-1]
    assert (goal.max_horizontal_speed, goal.max_vertical_speed) == pytest.approx((1.25, 1.0), abs=0.03)
    r.px4.place[0] -= 4.0  # wind
    r.px4.jump(height=0.2)
    r.run(0.5)
    goal, here = r.sent(ft.GotoSetpoint)[-1], r.core._here()
    left = max((x + 10.0 - here[0]) / 2.0, z + 8.0 - here[2])
    assert goal.max_horizontal_speed == pytest.approx((x + 10.0 - here[0]) / left, abs=0.05)
    assert goal.max_vertical_speed == pytest.approx((z + 8.0 - here[2]) / left, abs=0.05)


@pytest.mark.parametrize('off', [-0.39, -0.0004, 0.0, 0.0004, 0.39])
def test_noise_does_not_decide_about_a_level_goal(off):
    """It may climb with 2 m/s and descend with 1.5."""
    r = Rig().to(Phase.HOVERING)
    here = r.core._here()[2]
    r.goto(10.0, 0.0, here + off, max_vertical_speed=1.8)
    assert r.code() == Code.OUTSIDE_LIMITS
    r.goto(10.0, 0.0, here + off, max_vertical_speed=1.5)
    assert r.code() is None


def test_beyond_the_tolerance_the_direction_decides():
    r = Rig().to(Phase.HOVERING)
    here = r.core._here()[2]
    r.goto(10.0, 0.0, here + 0.15, max_vertical_speed=1.8, tolerance=0.1)
    assert r.code() is None
    r.goto(10.0, 0.0, here - 0.15, max_vertical_speed=1.8, tolerance=0.1)
    assert r.code() == Code.OUTSIDE_LIMITS


def test_the_time_for_facing_a_point_has_room_for_half_a_turn():
    r = Rig().to(Phase.HOVERING)
    past = {'heading_mode': ft.Heading.FACE_POINT, 'face_point': ft.Point('mission', 2.0, 0.0, 5.0)}
    r.goto(4.0, 0.0, 5.0, max_yaw_rate=math.radians(3), **past)
    r.run(150.0, until=lambda: r.code() is not None)
    assert r.code() == Code.OK


@pytest.mark.parametrize('asked, given', [(0.0, 1.0), (0.4, 0.4)])
def test_a_takeoff_climbs_at_the_speed_of_its_goal(asked, given):
    r = Rig().to(Phase.WAITING)
    r.takeoff(max_climb_speed=asked)
    r.run(5.0)
    assert r.here[2] > 0.1 and r.sent(ft.GotoSetpoint)[-1].max_vertical_speed == given


@pytest.mark.parametrize('then', ['hold', 'cancel', 'land'])
def test_the_missions_turning_limit_holds_without_a_goto(then):
    """Braking and holding have no limit on speed, but they do not turn faster than the mission may."""
    r = Rig().to(Phase.IDLE)
    r.begin(max_yaw_rate=0.1)
    r.takeoff()
    r.run(20.0, until=lambda: r.code() == Code.OK)
    r.goto(15.0, 0.0, 5.0, heading_mode=ft.Heading.ANGLE, heading=2.5)
    r.run(2.0)
    {'hold': lambda: r.hold(until_replaced=True), 'cancel': r.cancel, 'land': r.land}[then]()
    r.run(0.1)
    last = r.sent(ft.GotoSetpoint)[-1]
    assert (last.heading, last.max_horizontal_speed, last.max_vertical_speed) == (2.5, None, None)
    assert last.max_yaw_rate == 0.1


def test_begin_mission():
    r = Rig().to(Phase.IDLE)
    assert r.begin('').code == Code.INVALID_REQUEST
    r.px4.valid = False
    r.run(0.1)
    assert r.begin('m1').code == Code.NOT_READY
    r.px4.valid = True
    r.run(0.1)
    assert r.begin('m1').code == Code.WRONG_MISSION  # a refused start has used up its name as well
    assert r.begin('m2').accepted
    assert r.ask(ft.BeginMission('m3')).code == Code.WRONG_PHASE
    assert r.ask(ft.EndMission('m2')).accepted and r.phase == Phase.IDLE
    assert [r.begin(old).code for old in ('m1', 'm2', 'm3')] == [Code.WRONG_MISSION] * 3


# ---- time ----
@pytest.mark.parametrize(
    'fields, seconds',
    [
        ({}, 2 * (20.0 / 2 + 3.0 / 1) + 1 + 10),
        ({'max_horizontal_speed': 4.0, 'settle_time': 3.0}, 2 * (20.0 / 4 + 3.0) + 3 + 10),
        ({'heading_mode': 1, 'heading': 0.5 + math.pi / 2}, 2 * (10.0 + 3.0 + 2.0) + 1 + 10),
        ({'timeout': 6.0}, 6.0),
    ],
)
def test_the_time_a_goal_gets(fields, seconds):
    r = Rig().to(Phase.HOVERING)
    r.up.cut = {ft.GotoSetpoint}  # it never gets there
    r.goto(20.0, 0.0, 8.0, **fields)
    r.run(seconds - 0.5)
    assert r.code() is None
    r.run(1.0)
    assert (r.code(), r.phase) == (Code.TIMEOUT, Phase.HOVERING)


def test_the_time_for_a_takeoff_starts_when_px4_reports_armed():
    r = Rig().to(Phase.TAKING_OFF, on_ground=True, armed=False)
    r.run(3.0)
    r.px4.answers_commands = True
    r.run(0.2)
    r.up.cut, r.up.waiting, r.px4.goto = {ft.GotoSetpoint}, [], None
    r.px4.smooth_velocity = [0.0, 0.0, 0.0]
    r.px4.armed_at = math.inf  # nor does PX4 disarm it
    r.run(2 * 15.0 + 1 + 10 - 0.5)
    assert r.code() is None
    r.run(1.0)
    assert r.code() == Code.TIMEOUT


def test_hovering_warns_and_then_lands():
    r = Rig().to(Phase.HOVERING)
    r.run(18.5)
    assert not r.reports('warning')
    r.run(1.0)
    assert r.reports('warning') == [Code.HOVERED_TOO_LONG] and r.phase == Phase.HOVERING
    r.run(8.0)
    r.goto(500.0, 0.0, 5.0)  # a refused goal does not start it again
    r.run(2.0)
    assert r.reports() == [Code.HOVERED_TOO_LONG] and r.phase == Phase.LANDING


def test_the_waiting_limits_can_be_turned_off():
    r = Rig(ft.Numbers(mission_dead_after=None, hover_limit=None)).to(Phase.HOVERING)
    r.alive = False
    r.run(200.0)
    assert r.phase == Phase.HOVERING and not r.reports()


@pytest.mark.parametrize('phase', [Phase.WAITING, Phase.HOLDING, Phase.HOVERING])
def test_old_signs_of_life_do_not_keep_a_dead_program_alive(phase):
    """They were on their way when it died, and arrive one by one."""
    r = Rig().to(phase)
    r.alive = False
    backlog = [r.progress(n) for n in range(1, 4)]
    for late in backlog:
        r.run(1.8)
        r.give(late)
    assert r.reports() == [Code.MISSION_PROGRAM_DEAD]


@pytest.mark.parametrize('stamp', [lambda now: 0.0, lambda now: now + 60.0], ids=['none', 'from the future'])
def test_a_sign_of_life_needs_a_time_but_its_cancelling_does_not(stamp):
    r = Rig().to(Phase.MOVING)
    going = r.last
    r.alive = False
    for n in range(1, 8):
        r.run(0.8)
        if r.phase == Phase.MOVING:
            r.give(replace(r.progress(n), stamp=stamp(r.now), cancelled_through=going.sequence if n == 2 else 0))
    assert r.code(going) == Code.CANCELLED and r.reports() == [Code.MISSION_PROGRAM_DEAD]


def test_a_sign_of_life_never_moves_the_time_back_or_ahead():
    r = Rig().to(Phase.HOVERING)
    r.alive = False
    r.give(replace(r.progress(1), stamp=r.now + 0.2))
    r.give(replace(r.progress(2), stamp=r.now - 4.0))
    r.run(4.9)
    assert not r.reports()
    r.run(0.15)
    assert r.reports() == [Code.MISSION_PROGRAM_DEAD]


def test_a_frozen_tree_does_not_look_alive():
    r = Rig().to(Phase.HOLDING)
    r.alive = False
    for _ in range(12):
        r.run(0.5)
        r.give(r.progress(), replace(r.progress(10**6), mission_id='other'))
    assert r.code() == Code.MISSION_PROGRAM_DEAD


# ---- braking and Hold ----
def test_the_stopping_point():
    r = Rig().to(Phase.HOVERING)
    r.goto(20.0, 0.0, 15.0, max_horizontal_speed=3.0, max_vertical_speed=1.5)
    r.run(5.0)
    (x, y, z), (vx, _, vz) = r.here, r.px4.velocity
    assert vx > 2.5 and vz > 1.0
    r.cancel()
    r.run(0.05)
    goal = r.sent(ft.GotoSetpoint)[-1]
    speed = math.hypot(vx, r.px4.velocity[1])
    assert near(r.aimed_at(), (x + vx * (speed / 6 + 0.6), y, z), 0.05)
    assert (goal.max_horizontal_speed, goal.max_vertical_speed) == (None, None)
    first = r.aimed_at()
    r.run(0.3)
    assert r.aimed_at() == first  # worked out once


def test_braking_ends_when_slow_and_holds_there():
    r = Rig().to(Phase.MOVING)
    r.cancel()
    r.run(10.0, until=lambda: math.hypot(*r.px4.velocity) < 0.3)
    r.run(0.1)
    assert near(r.aimed_at(), r.here, 0.1)
    held = r.aimed_at()
    r.run(5.0)
    assert r.aimed_at() == held


def blow(r, seconds, speed=1.0):
    """Wind that the drone cannot stop."""
    for _ in range(round(seconds / DT)):
        r.px4.velocity[0] = speed
        r.tick()


def test_wind_can_delay_a_landing_but_not_prevent_it():
    r = Rig().to(Phase.LANDING)
    blow(r, 9.8)
    assert not r.sent(ft.AskToLand)
    blow(r, 0.4)
    assert len(r.sent(ft.AskToLand)) == 1


def test_a_stopping_point_may_lie_outside_the_allowed_space():
    r = Rig().to(Phase.HOVERING)
    r.goto(50.0, 0.0, 5.0, max_horizontal_speed=5.0)
    r.run(30.0, until=lambda: r.here[0] > 45.0)
    r.px4.velocity[0] = 5.0
    r.run(DT)
    r.cancel()
    r.run(0.1)
    assert r.aimed_at()[0] > 50.0


def test_hold_for_a_time_counts_from_when_the_drone_is_slow():
    r = Rig().to(Phase.MOVING)
    old = r.last
    r.hold(3.0)
    assert r.code(old) == Code.REPLACED
    blow(r, 2.0)
    slow_at = r.now
    r.run(10.0, until=lambda: r.code() is not None)
    assert r.code() == Code.OK and 3.0 <= r.now - slow_at < 5.0
    values = [
        item.values['remaining'] for _, item in r.outputs if isinstance(item, ft.Feedback) and item.goal is r.last
    ]
    assert values[0] == 3.0 and 0 <= values[-1] < 0.2


def test_a_gust_starts_the_time_of_a_hold_afresh():
    r = Rig().to(Phase.HOVERING)
    r.hold(3.0)
    r.run(2.8)
    blow(r, 0.4)  # it is fast when the time would have been over
    assert r.code() is None
    calm = r.now
    r.run(10.0, until=lambda: r.code() is not None)
    assert r.code() == Code.OK and r.now - calm >= 3.0


def test_only_measured_time_counts_for_a_hold():
    r = Rig().to(Phase.HOVERING)
    r.hold(0.4)
    r.down.cut = {ft.Position}
    r.run(0.45)  # not long enough to call the data lost
    assert r.code() is None
    r.down.cut = set()
    r.run(1.0, until=lambda: r.code() is not None)
    assert r.code() == Code.OK


def test_a_hold_that_is_done_at_its_limit_has_succeeded():
    r = Rig().to(Phase.HOVERING)
    r.hold(2.0)
    r.run(1.9)
    r.core.state.give_up_at = r.now + 0.1
    r.px4.time += 0.2
    r.give(r.position())
    assert r.code() == Code.OK


def test_a_hold_of_a_slow_drone_gets_no_time_for_braking():
    r = Rig().to(Phase.HOVERING)
    r.goto(10.0, 0.0, 5.0)
    r.hold(3.0)
    assert r.core.state.give_up_at - r.now == pytest.approx(16.0)


def test_a_drone_that_gets_fast_at_the_last_moment_has_not_held():
    r = Rig().to(Phase.HOVERING)
    r.hold(3.0)
    r.run(2.9)
    r.px4.time += 0.2
    r.px4.velocity[0] = 1.0
    r.give(r.position())  # the first word of it comes when the time is over
    assert r.code() is None


@pytest.mark.parametrize('braking', [True, False])
def test_a_hold_in_wind_that_never_stops_fails_and_the_drone_hovers(braking):
    r = Rig().to(Phase.MOVING if braking else Phase.HOVERING)
    r.hold(3.0)
    limit = 16.0 + (10.0 if braking else 0.0)  # twice the duration and 10 s, after the braking
    blow(r, limit - 0.3)
    assert r.code() is None
    blow(r, 0.5)
    assert (r.code(), r.phase) == (Code.TIMEOUT, Phase.HOVERING)
    assert not r.sent(ft.AskToLand) and r.sent(ft.Heartbeat)


def test_a_hold_takes_over_the_braking_with_its_point_and_limit():
    r = Rig().to(Phase.MOVING)
    r.cancel()
    blow(r, 6.0)
    point = r.aimed_at()
    r.hold(2.0)
    blow(r, 1.0)
    assert r.aimed_at() == point
    r.hold(2.0)
    blow(r, 2.9)
    assert r.aimed_at() == point  # still braking, 9.9 s after the cancel
    blow(r, 0.3)
    assert r.aimed_at() != point
    calm = r.now
    r.run(10.0, until=lambda: r.code() is not None)
    assert r.code() == Code.OK and r.now - calm >= 2.0


def test_repeating_hold_does_not_creep():
    r = Rig().to(Phase.HOVERING)
    point = r.aimed_at()
    for _ in range(20):
        r.hold(until_replaced=True)
        r.px4.place[0] += 0.05  # gusts
        r.run(0.2)
        assert r.aimed_at() == point


def test_hold_without_a_limit_outlasts_the_hovering_limit():
    r = Rig().to(Phase.HOLDING)
    r.run(300.0)
    assert r.phase == Phase.HOLDING and not r.reports() and not r.reports('warning')
    r.goto(5.0, 0.0, 5.0)
    assert r.phase == Phase.MOVING


@pytest.mark.parametrize(
    'duration, forever', [(0.0, False), (3.0, True), (-1.0, False), (-1.0, True), (math.nan, True)]
)
def test_hold_needs_exactly_one_of_the_two(duration, forever):
    r = Rig().to(Phase.HOVERING)
    r.hold(duration, forever)
    assert (r.code(), r.phase) == (Code.INVALID_REQUEST, Phase.HOVERING)


def test_hold_without_a_limit_needs_the_limit_for_a_dead_program():
    r = Rig(ft.Numbers(mission_dead_after=None)).to(Phase.HOVERING)
    r.hold(until_replaced=True)
    assert r.code() == Code.INVALID_REQUEST
    r.hold(2.0)
    assert r.code() is None


# ---- landing ----
def test_a_landing_is_asked_once_and_then_the_adapter_only_watches():
    r = Rig().to(Phase.LANDING)
    r.up.cut = {ft.AskToLand}  # the request is lost: PX4's own failsafe lands
    r.run(5.0, until=lambda: r.sent(ft.AskToLand))
    since = r.mark()
    r.run(30.0, until=lambda: r.phase != Phase.LANDING)
    assert (r.phase, r.code()) == (Phase.WAITING, Code.OK) and not r.sent(since=since)


@pytest.mark.parametrize('age, asks', [(0.9, True), (1.1, False)])
def test_a_landing_is_only_asked_with_a_fresh_status(age, asks):
    r = Rig().to(Phase.MOVING)
    r.give(r.status())
    r.down.cut = {ft.Status}
    r.run(age - 0.5)
    r.land()
    blow(r, 0.5 - DT)
    r.px4.velocity = [0.0, 0.0, 0.0]
    r.run(DT)
    assert bool(r.sent(ft.AskToLand)) == asks
    since = r.mark()
    r.run(0.5)
    assert not r.sent(since=since)
    r.down.cut = set()
    r.run(30.0, until=lambda: r.phase != Phase.LANDING)
    assert r.code() == Code.OK


def test_losing_the_position_while_px4_lands_is_not_a_takeover():
    r = Rig().to(Phase.LANDING)
    r.run(5.0, until=lambda: r.sent(ft.AskToLand))
    r.run(0.5)
    r.px4.valid = False
    r.hear(r.position(valid=False), r.status(nav=12, failsafe=True))
    assert (r.phase, r.code()) == (Phase.HANDED_OVER, Code.POSITION_LOST)


# ---- silence ----
@pytest.mark.parametrize('phase', [Phase.TAKING_OFF, Phase.MOVING, Phase.HOLDING, Phase.HOVERING, Phase.LANDING])
def test_silence_lasts_until_a_new_mission(phase):
    check_silence(phase)


def check_silence(phase):
    r = Rig().to(phase)
    r.px4.pilot_takes()
    r.px4.pilot_since = math.inf
    r.give(r.status())
    r.run(0.1)
    since = r.mark()
    r.run(2.0)
    r.px4.pilot_returns_offboard()  # PX4 going back to Offboard counts for nothing
    r.px4.heartbeat_at = math.inf
    r.give(r.status())
    r.goto(1.0, 0.0, 5.0)
    assert r.code() == Code.NOT_IN_CONTROL
    r.ask(ft.LandNow())
    r.ask(ft.EndMission('m1'))
    r.px4.jump((2.0, 0.0))
    r.run(3.0)
    assert not r.sent(since=since) and r.phase == Phase.HANDED_OVER
    r.px4.pilot_takes()
    r.run(30.0, until=lambda: r.phase == Phase.IDLE)
    r.run(5.0)
    assert not r.sent(since=since)
    assert r.begin('m2').accepted


# ---- clocks and old messages ----
def test_old_and_repeated_messages_do_not_look_fresh():
    r = Rig().to(Phase.WAITING)
    old = r.px4.status()
    r.down.cut = {ft.Status}
    for _ in range(30):
        r.run(0.1)
        r.hear(old, replace(old, stamp=old.stamp - 1.0), replace(old, stamp=r.now + 5.0))
    assert 'status' in r.core.vehicle_state().not_ready_reason


def test_an_older_message_does_not_replace_a_newer_one():
    r = Rig().to(Phase.MOVING)
    before = r.status()
    r.px4.pilot_takes()
    r.give(r.status())
    r.give(before)
    assert r.core.vehicle_state().control == ft.Control.PILOT
    before = r.status()
    r.px4.disarm(STICK)
    r.give(r.status())
    r.give(before)
    assert not r.core.vehicle_state().armed


@pytest.mark.parametrize('phase', [Phase.MOVING, Phase.LANDING, Phase.PREPARING])
def test_a_clock_that_runs_backwards(phase):
    r = Rig().to(phase)
    goal = r.last
    r.px4.time -= 50.0
    r.give(ft.Tick())
    if phase == Phase.PREPARING:
        assert (r.phase, r.code(goal)) == (Phase.WAITING, Code.PREPARATION_FAILED)
    else:
        assert (r.phase, r.code(goal)) == (Phase.HANDED_OVER, Code.PX4_DATA_LOST)
        since = r.mark()
        r.px4 = type(r.px4)()  # the simulator started again: landed and disarmed, on the new clock
        r.run(2.0)
        assert r.phase == Phase.IDLE and not r.sent(since=since)
    r.run(10.0)
    assert not r.reports()  # and the mission program is not taken for dead


@pytest.mark.parametrize('first', ['status', 'position', 'landed'])
def test_a_clock_that_runs_backwards_is_noticed_beside_fresh_data(first):
    r = Rig().to(Phase.MOVING)
    r.px4.set_clock_back(1.0)
    fresh = {'status': r.status(), 'position': r.position(), 'landed': r.landed(False)}[first]
    r.give(fresh, ft.Tick())
    state = r.core.vehicle_state()
    assert (r.phase, r.code()) == (Phase.HANDED_OVER, Code.PX4_DATA_LOST)
    assert not state.px4_connected and is_silent(r)


def test_a_battery_report_from_before_the_clock_ran_backwards_is_forgotten():
    r = Rig().to(Phase.WAITING)
    r.give(r.battery(ft.BatteryLevel.OK))
    r.px4.set_clock_back(10.0)
    r.px4.battery = ft.BatteryLevel.CRITICAL
    r.run(0.2)
    assert r.core.vehicle_state().battery == ft.BatteryLevel.CRITICAL
    r.takeoff()
    assert r.code() == Code.NOT_READY


def test_a_program_that_died_stays_dead_when_the_clock_runs_backwards():
    r = Rig().to(Phase.WAITING)
    r.alive = False
    for _ in range(3):
        r.run(1.8)
        r.px4.set_clock_back(1.0)
    assert r.reports() == [Code.MISSION_PROGRAM_DEAD]


@pytest.mark.parametrize('back', [0.02, 3.0, 30.0])
def test_only_a_disarm_sent_later_closes_an_arm_command_after_the_clock_ran_backwards(back):
    r = asked()
    r.run(2.0)
    refusal, disarmed = r.ack('ARM', 1), r.ack('DISARM')
    r.px4.set_clock_back(back)
    r.give(ft.Tick())
    r.run(1.0)
    for old in (refusal, disarmed, r.ack('ARM', 1), r.ack('DISARM')):
        r.give(old)
        r.run(0.2)
        assert r.ask(ft.BeginMission(f'{old}')).code == Code.NOT_READY
    r.run(5.0, until=lambda: r.sent(ft.Disarm))
    r.up.waiting = [item for item in r.up.waiting if isinstance(item[2], ft.Disarm)]
    r.px4.answers_commands = True
    r.run(2.0)
    assert r.ask(ft.BeginMission('m2')).accepted


def test_an_armed_status_after_the_clock_ran_backwards_leaves_the_arm_command_open():
    r = asked()
    r.px4.set_clock_back(3.0)
    r.run(0.1)
    r.px4.arm(COMMAND)
    r.give(r.status())
    assert r.phase == Phase.HANDED_OVER
    r.px4.disarm(COMMAND)
    r.run(1.5)
    assert r.phase == Phase.IDLE and 'arm command' in r.core.vehicle_state().not_ready_reason


def test_the_disarms_go_on_after_the_clock_ran_backwards():
    r = unanswered(Rig())
    r.run(2.0)
    r.px4.set_clock_back(30.0)
    since = r.mark()
    r.run(5.0, until=lambda: r.phase == Phase.IDLE and r.sent(ft.Disarm, since=since))
    r.run(3.0)
    assert len(r.sent(ft.Disarm, since=since)) == 3


def test_two_messages_of_px4_in_one_step_are_refused():
    r = Rig().to(Phase.MOVING)
    before = repr(r.core.vehicle_state())
    pilot, back = r.status(nav=POSITION_MODE), r.status()
    with pytest.raises(ValueError, match='step of its own'):
        r.core.step(ft.Clock(r.now, r.real), pilot, ft.EndMission('m1'), back)
    assert repr(r.core.vehicle_state()) == before and r.phase == Phase.MOVING


@pytest.mark.parametrize('field', ['now', 'real'])
@pytest.mark.parametrize('value', [math.nan, math.inf, -math.inf])
def test_a_clock_that_is_not_a_finite_number_is_refused(field, value):
    r = Rig().to(Phase.MOVING)
    before = repr(r.core.vehicle_state())
    with pytest.raises(ValueError, match='finite'):
        r.core.step(replace(ft.Clock(r.now, r.real), **{field: value}), ft.Tick())
    assert repr(r.core.vehicle_state()) == before


def test_a_waiting_mission_survives_a_clock_that_starts_again():
    r = Rig().to(Phase.WAITING)
    r.px4.time -= 50.0
    r.px4._sent.clear()
    r.run(7.0)
    assert r.phase == Phase.WAITING
    r.takeoff()
    r.run(20.0, until=lambda: r.code() is not None)
    assert r.code() == Code.OK


def test_a_slow_simulator_changes_nothing_until_it_stands_still():
    r = Rig().to(Phase.MOVING)
    r.paused = True
    r.run(9.5)
    r.paused = False
    r.run(0.2)
    assert r.phase == Phase.MOVING
    r.paused = True
    r.run(10.1)
    assert r.code() == Code.PX4_DATA_LOST


# ---- position jumps ----
def jump_now(r, *args, **fields):
    """A jump, and the outputs of the step that reports it."""
    r.px4.jump(*args, **fields)
    return r.give(r.position())


def setpoints(outputs):
    return [type(item) for item in outputs if isinstance(item, ft.GotoSetpoint | ft.RestartSetpoint)]


def test_the_jump_procedure_message_by_message():
    r = Rig().to(Phase.MOVING)
    target = r.aimed_at()
    seen = []
    for n in range(4):
        out = jump_now(r, (0.5, 0.2), height=0.1, heading=0.2) if n == 0 else r.give(r.position())
        seen.append(setpoints(out))
        if n < 3:
            sent, now = out[-1], r.core.position
            assert (sent.position, sent.velocity, sent.heading) == (now.position, now.velocity, now.heading)
            between = r.give(ft.Tick())
            assert setpoints(between) == [] and ft.Heartbeat() in between
    assert seen == [[ft.RestartSetpoint]] * 3 + [[ft.GotoSetpoint]]
    assert near(r.aimed_at(), target)
    assert setpoints(r.give(r.position())) == [] and setpoints(r.give(ft.Tick())) == [ft.GotoSetpoint]


def test_the_fourth_message_brings_the_target_that_is_valid_then():
    r = Rig().to(Phase.MOVING)
    jump_now(r, (0.5, 0.0))
    r.goto(5.0, 5.0, 7.0)
    for _ in range(3):
        r.give(r.position())
    assert near(r.aimed_at(), (5.0, 5.0, 7.0))


def test_a_second_jump_starts_the_procedure_again():
    r = Rig().to(Phase.MOVING)
    target = r.aimed_at()
    jump_now(r, (0.5, 0.0))
    r.give(r.position())
    out = [setpoints(jump_now(r, (-0.3, 0.4)))] + [setpoints(r.give(r.position())) for _ in range(3)]
    assert out == [[ft.RestartSetpoint]] * 3 + [[ft.GotoSetpoint]] and near(r.aimed_at(), target)


@pytest.mark.parametrize('jump', [{'sideways': (0.8, 0.0)}, {'height': 0.3}, {'sideways': (0.5, 0.5), 'heading': 0.2}])
@pytest.mark.parametrize('phase', [Phase.HOVERING, Phase.HOLDING])
def test_the_drone_does_not_follow_a_jump(phase, jump):
    r = Rig().to(phase)
    r.run(8.0)
    before, faced = r.here, r.px4.heading
    r.px4.jump(**jump)
    r.run(5.0)
    # The simulated PX4 turns 3 degrees towards the old goal before the jump is seen.
    assert near(r.here, before, 0.05) and abs(r.px4.heading - faced) < 0.06


@pytest.mark.parametrize('cut', [None, ft.RestartSetpoint])
def test_the_simulated_px4_is_pulled_along_without_the_procedure(cut):
    """The test above means something only if the simulated PX4 shows the problem."""
    r = Rig().to(Phase.HOVERING)
    r.up.cut = {cut}
    before = r.here
    furthest = 0.0
    r.px4.jump((0.8, 0.0))
    for _ in range(60):
        r.tick()
        furthest = max(furthest, math.dist(before, r.here))
    assert (furthest > 0.2) == (cut is not None)


def test_a_jump_while_braking_keeps_the_place_and_the_limit():
    r = Rig().to(Phase.MOVING)
    r.cancel()
    blow(r, 4.0)
    point = r.aimed_at()
    r.px4.jump((2.0, 1.0))
    blow(r, 5.8)
    assert near(r.aimed_at(), point) and r.phase == Phase.HOVERING
    blow(r, 0.4)
    assert not near(r.aimed_at(), point)


def test_a_jump_while_braking_to_land():
    r = Rig().to(Phase.LANDING)
    blow(r, 4.0)
    point = r.aimed_at()
    out = jump_now(r, (2.0, 1.0))
    assert setpoints(out) == [ft.RestartSetpoint]
    blow(r, 1.0)
    assert near(r.aimed_at(), point) and r.phase == Phase.LANDING and not r.sent(ft.AskToLand)
    blow(r, 5.2)
    assert len(r.sent(ft.AskToLand)) == 1
    since = r.mark()
    jump_now(r, (0.2, 0.0))  # PX4 lands it now: only the numbers move
    r.run(2.0)
    assert not r.sent(since=since)


@pytest.mark.parametrize('size, code', [(0.6, Code.OK), (2.0, Code.POSITION_JUMP)])
def test_a_jump_while_climbing(size, code):
    r = Rig().to(Phase.TAKING_OFF)
    r.px4.jump((0.0, size), height=0.2)
    r.run(30.0, until=lambda: r.code() is not None)
    assert r.code() == code
    r.run(5.0)
    assert math.hypot(*r.here[:2]) < 0.25  # it had begun to move sideways, and brakes from that
    assert code != Code.OK or abs(r.here[2] - 15.0) < 0.1


def test_a_heading_jump_while_turning():
    r = Rig().to(Phase.HOVERING)
    r.goto(0.0, 0.0, 5.0, heading_mode=ft.Heading.ANGLE, heading=2.5)
    r.run(1.0)
    r.px4.jump(heading=0.3)
    r.run(10.0, until=lambda: r.code() is not None)
    assert r.code() == Code.OK
    assert heading_after(r) == pytest.approx(2.5)  # an angle aims again with the better heading
    faced = r.px4.heading
    r.px4.jump(heading=-0.4)
    assert heading_after(r, 1.0) == pytest.approx(2.1, abs=0.06)  # keep holds where it really faces
    assert r.px4.heading == pytest.approx(faced, abs=0.06)


def test_keep_means_the_heading_that_the_drone_really_has_after_a_correction():
    r = Rig().to(Phase.HOVERING)
    r.goto(10.0, 0.0, 5.0, heading_mode=ft.Heading.ANGLE, heading=2.5)
    r.run(0.2)
    r.hold(10.0)  # long before the turn is over
    faced = r.px4.heading
    r.px4.jump(heading=0.3)
    r.run(3.0)
    assert r.px4.heading == pytest.approx(faced, abs=0.06)


def test_a_missed_heading_jump_keeps_the_heading_the_drone_has():
    r = Rig().to(Phase.HOVERING)
    faced = r.px4.heading
    r.px4.jump(heading=0.2, times=3)
    r.run(3.0)
    assert r.phase == Phase.HOVERING and r.px4.heading == pytest.approx(faced, abs=0.06)


@pytest.mark.parametrize('phase', [Phase.WAITING, Phase.PREPARING, Phase.TAKING_OFF])
def test_a_jump_on_the_ground_moves_only_the_numbers(phase):
    r = Rig().to(phase, on_ground=True, armed=phase != Phase.TAKING_OFF)
    r.px4.jump((0.7, 0.0), height=-0.2)
    r.run(1.0)
    assert r.phase in (phase, Phase.TAKING_OFF) and not r.sent(ft.RestartSetpoint)
    r.px4.answers_commands = True
    if phase == Phase.WAITING:
        r.takeoff()
    r.run(30.0, until=lambda: r.code() is not None)
    assert r.code() == Code.OK and math.hypot(*r.here[:2]) < 0.05
    r.goto(4.0, 0.0, 5.0)
    r.run(0.1)
    assert near(r.aimed_at(), (4.0, 0.0, 5.0))  # the origin of the mission moved along


def test_a_drone_that_touches_the_ground_again_in_a_takeoff_gets_no_restart():
    r = Rig().to(Phase.TAKING_OFF)
    r.give(r.landed(True))
    assert setpoints(jump_now(r, (0.5, 0.0))) == [] and r.phase == Phase.TAKING_OFF


@pytest.mark.parametrize('size', [0.5, 2.0])
def test_a_jump_together_with_a_cancel(size):
    r = Rig().to(Phase.MOVING)
    x = r.here[0]
    r.px4.jump((size, 0.0))
    out = r.give(ft.Cancel('m1', r.last.sequence), r.position())
    assert r.code() == (Code.CANCELLED if size < 1 else Code.POSITION_JUMP) and r.phase == Phase.HOVERING
    assert setpoints(out) == [ft.RestartSetpoint]
    for _ in range(3):
        r.give(r.position())
    assert x < r.aimed_at()[0] < x + 3.0  # the stopping point, not the cancelled goal


def test_a_jump_together_with_a_takeover_sends_nothing():
    r = Rig().to(Phase.MOVING)
    r.px4.jump((0.5, 0.0))
    r.px4.pilot_takes()
    assert not [item for item in r.hear(r.status(), r.position()) if isinstance(item, ft.TO_PX4)]
    # And one that comes in the middle of the procedure stops the rest of it.
    r = Rig().to(Phase.MOVING)
    jump_now(r, (0.5, 0.0))
    r.px4.pilot_takes()
    r.give(r.status())
    since = r.mark()
    r.run(2.0)
    assert not r.sent(since=since)


def test_positions_that_stop_in_the_middle_of_the_procedure():
    r = Rig().to(Phase.MOVING)
    jump_now(r, (0.5, 0.0))
    r.down.cut = {ft.Position}
    since = r.mark()
    r.run(0.4)
    assert not r.sent(ft.GotoSetpoint, ft.RestartSetpoint, since=since) and r.sent(ft.Heartbeat, since=since)
    r.run(0.3)
    assert r.code() == Code.PX4_DATA_LOST


def test_a_missed_jump_counts_also_when_the_counter_starts_again():
    r = Rig().to(Phase.IDLE)
    r.px4.resets[0] = 255
    r.px4.jump((0.1, 0.0), times=3)
    r.run(0.1)
    r.begin()
    r.px4.resets[0] = 255
    r.give(r.position())
    assert r.phase == Phase.IDLE  # 2 to 255 is not one step
    r = Rig().to(Phase.IDLE)
    r.px4.resets[1] = 255
    r.run(0.1)
    r.begin()
    r.px4.jump(height=0.1)
    r.run(0.1)
    assert r.px4.resets[1] == 0 and r.phase == Phase.WAITING


def test_a_missed_jump_brakes_at_a_new_point():
    r = Rig().to(Phase.LANDING)
    x = r.here[0]
    r.px4.jump((4.0, 0.0), times=2)
    r.run(0.4)
    assert x < r.aimed_at()[0] < x + 3.0
    r.run(30.0, until=lambda: r.phase == Phase.IDLE)
    assert r.core.vehicle_state().last_mission_code == Code.MAP_LOST


@pytest.mark.parametrize('phase', [Phase.WAITING, Phase.PREPARING, Phase.TAKING_OFF])
@pytest.mark.parametrize('mode_since', [0.9, 1.0, 1.1])  # 1.0 was the first one
def test_a_restart_of_px4_ends_the_mission(phase, mode_since):
    """Its map starts somewhere else, so the mission's points mean nothing any more."""
    r = asked() if phase == Phase.TAKING_OFF else Rig().to(phase)
    epoch = r.core.vehicle_state().estimate_epoch
    r.px4.restart(mode_since)
    r.give(r.status())
    assert r.core.vehicle_state().estimate_epoch > epoch
    r.run(6.0, until=lambda: r.phase == Phase.IDLE)
    asking = phase == Phase.TAKING_OFF  # that arm command stays open. Nothing is known about the drone, so silence
    assert r.core.vehicle_state().last_mission_code == (Code.PX4_DATA_LOST if asking else Code.MAP_LOST)
    assert r.code() == {Phase.PREPARING: Code.PREPARATION_FAILED, Phase.TAKING_OFF: Code.PX4_DATA_LOST}.get(phase)
    assert r.ask(ft.BeginMission('m2')).accepted != asking


def test_nothing_the_old_px4_said_counts_for_the_new_one():
    """Each report was fresh when PX4 started again, so only its age would not tell."""
    r = Rig().to(Phase.IDLE)
    r.hear(r.position(), r.landed(True), r.battery(ft.BatteryLevel.LOW))
    r.hear(r.status(boot=1))
    state = r.core.vehicle_state()
    assert not state.position_valid and state.ground == Ground.UNKNOWN and state.battery == ft.BatteryLevel.UNKNOWN
    refused = r.ask(ft.BeginMission('m1'))
    assert not refused.accepted and 'no new position' in refused.message
    r.hear(r.position())
    refused = r.ask(ft.BeginMission('m2'))
    assert not refused.accepted and 'no new landed report' in refused.message
    r.hear(r.landed(True))
    assert r.ask(ft.BeginMission('m3')).accepted


@pytest.mark.parametrize('older', [0.0, 0.1])
def test_the_status_that_shows_a_restart_counts_whatever_its_stamp(older):
    r = Rig().to(Phase.HOVERING)
    last = r.status()
    r.hear(last, replace(last, stamp=last.stamp - older, armed=False, arm_reason=0, boot=1))
    assert r.core.status.boot == 1 and r.core.position is None and r.phase == Phase.HANDED_OVER


def test_a_disarm_that_the_old_px4_accepted_does_not_settle_the_arm_command():
    r = asked()
    r.up.waiting.clear()
    r.run(20.0, until=lambda: r.sent(ft.Disarm))
    r.give(r.ack('DISARM'))
    r.hear(r.status(boot=1), r.landed(True), r.status(boot=1), r.landed(True))
    assert isinstance(r.core.flight, flight_core.Asked)


def test_a_restart_of_px4_shows_though_the_last_status_before_it_was_lost():
    """The core never heard that PX4 went to Offboard, so nothing else in the status looks older than before."""
    r = Rig().to(Phase.PREPARING)
    r.down.cut = {ft.Status}
    r.run(2.0, until=lambda: r.px4.nav == OFFBOARD)
    r.px4.restart(r.core.status.mode_since + 2.0)
    r.down.cut = set()
    r.give(r.status())
    since = r.mark()
    r.run(2.0)
    assert r.phase == Phase.IDLE and not r.sent(since=since)
    assert r.core.vehicle_state().last_mission_code == Code.MAP_LOST


# ---- what others see ----
def test_vehicle_state_says_who_flies_and_what_is_known():
    r = Rig()
    assert r.core.vehicle_state().control == ft.Control.UNKNOWN
    r.to(Phase.MOVING)
    state = r.core.vehicle_state()
    assert (state.phase, state.control, state.ground) == (Phase.MOVING, ft.Control.ADAPTER, Ground.UNKNOWN)
    assert state.armed and state.position_valid and state.heading_valid and state.px4_connected
    r.px4.jump((0.2, 0.0), heading=0.1)
    r.run(0.1)
    after = r.core.vehicle_state()
    assert after.estimate_epoch == state.estimate_epoch + 1 and after.last_jump == pytest.approx(r.now, abs=0.11)
    r.px4.pilot_takes()
    r.run(0.1)
    assert r.core.vehicle_state().control == ft.Control.PILOT
    r.down.cut = {ft.Status, ft.Position}
    r.run(3.0)
    lost = r.core.vehicle_state()
    assert (lost.control, lost.position_valid, lost.px4_connected) == (ft.Control.UNKNOWN, False, False)


def test_control_agrees_with_the_result_after_a_takeover_in_offboard():
    r = asked()
    r.px4.arm(RADIO)
    r.give(r.status())
    assert (r.code(), r.core.vehicle_state().control) == (Code.PILOT_TOOK_OVER, ft.Control.PILOT)


@pytest.mark.parametrize('before', [None, Code.PX4_FAILSAFE])
def test_a_pilot_who_arms_in_offboard_is_in_control(before):
    r = Rig()  # silent, because it has just started
    if before:
        r.to(Phase.HOVERING)
        r.give(r.status(failsafe=True))
        assert (r.phase, r.core.state.code) == (Phase.HANDED_OVER, before)
    r.give(r.status(armed=True, nav=OFFBOARD, selected_mode=OFFBOARD, arm_reason=RADIO))
    assert r.core.vehicle_state().control == ft.Control.PILOT


def test_a_pilot_who_gives_offboard_back_is_still_in_control():
    """Our arm command, our mode: PX4 shows nothing of the pilot any more, but we remember."""
    r = Rig().to(Phase.HOVERING)
    r.give(r.status(nav=POSITION_MODE, selected_mode=POSITION_MODE))
    r.give(r.status(nav=OFFBOARD, selected_mode=OFFBOARD))
    assert r.phase == Phase.HANDED_OVER and r.core.vehicle_state().control == ft.Control.PILOT


def test_what_px4_shows_now_says_more_than_who_took_over():
    r = Rig().to(Phase.HANDED_OVER)
    assert r.core.vehicle_state().control == ft.Control.PILOT
    r.px4.battery = ft.BatteryLevel.CRITICAL
    r.give(r.status(nav=LAND, selected_mode=POSITION_MODE, failsafe=True))
    assert r.core.vehicle_state().control == ft.Control.PX4


@pytest.mark.parametrize('fault', [Code.POSITION_LOST, Code.PX4_DATA_LOST, Code.PX4_FAILSAFE])
def test_ending_code_during_our_own_landing(fault):
    r = Rig().to(Phase.LANDING)
    r.run(5.0, until=lambda: r.px4.nav == LAND)
    r.run(0.2)
    if fault == Code.POSITION_LOST:
        r.give(r.position(valid=False))
    elif fault == Code.PX4_DATA_LOST:
        r.down.cut = {ft.Position}
        r.run(0.6)
    else:
        r.give(r.battery(ft.BatteryLevel.CRITICAL))
    state = r.core.vehicle_state()
    assert state.mission_ending and r.code() == fault
    assert state.mission_ending_code == fault


def test_ending_code_survives_a_later_change_of_control():
    r = Rig().to(Phase.HOVERING)
    r.give(r.status(nav=LAND, failsafe=True))
    r.give(r.status(nav=POSITION_MODE, selected_mode=POSITION_MODE))
    state = r.core.vehicle_state()
    assert state.control == ft.Control.PILOT
    assert state.mission_ending_code == Code.PX4_FAILSAFE
    r.hear(r.landed(True), r.status(armed=False, disarm_reason=LANDING))
    r.give(ft.Tick())
    state = r.core.vehicle_state()
    assert state.last_mission_code == Code.PX4_FAILSAFE and state.mission_ending_code == Code.OK


def test_px4_is_in_control_while_it_lands_for_us():
    r = Rig().to(Phase.LANDING)
    assert r.core.vehicle_state().control == ft.Control.ADAPTER
    r.run(5.0, until=lambda: r.px4.nav == LAND)
    r.run(0.2)
    assert (r.phase, r.core.vehicle_state().control) == (Phase.LANDING, ft.Control.PX4)


@pytest.mark.parametrize('phase', [Phase.PREPARING, Phase.TAKING_OFF, Phase.MOVING, Phase.HOVERING])
def test_a_clock_that_stops_alone_does_not_hide_that_px4_flies_on(phase):
    r = Rig().to(phase)
    goal = r.last
    r.held = r.now
    r.run(0.9)
    assert r.phase == (Phase.WAITING if phase == Phase.PREPARING else Phase.HANDED_OVER)
    assert phase == Phase.HOVERING or r.code(goal) == Code.PREPARATION_FAILED or r.code(goal) == Code.PX4_DATA_LOST
    since = r.mark()
    r.run(5.0)
    assert not r.sent(since=since)
    r.held = None
    r.run(30.0, until=lambda: r.phase in (Phase.IDLE, Phase.WAITING))


def test_a_clock_that_stops_alone_on_the_ground_is_no_time_for_a_mission():
    r = Rig().to(Phase.IDLE)
    r.held = r.now
    r.run(0.9)
    assert r.begin().code == Code.NOT_READY


def test_a_clock_that_stops_again_and_again_does_not_hide_it_either():
    r = Rig().to(Phase.MOVING)
    r.held = r.now
    for _ in range(3):
        r.run(0.45)
        r.held += 0.05
    assert (r.phase, r.code()) == (Phase.HANDED_OVER, Code.PX4_DATA_LOST)


@pytest.mark.parametrize('still', [0.35, 0.6, 0.9])
@pytest.mark.parametrize('phase', [Phase.IDLE, Phase.WAITING, Phase.TAKING_OFF])
def test_after_a_clock_that_stopped_alone_only_new_reports_count(phase, still):
    r = Rig().to(phase, on_ground=True, armed=False)
    r.held = r.now
    r.run(0.3)
    r.px4.answers_commands = True
    if phase != Phase.TAKING_OFF:
        r.px4.arm(STICK)
        r.px4.pilot_takes()
        r.give(r.px4.status())
    r.run(still - 0.3)
    assert r.px4.armed
    if phase == Phase.IDLE:
        assert not r.begin().accepted
    r.held = None
    since = r.mark()
    r.give(r.position())  # comes before the status that shows it
    r.give(ft.Tick())
    assert r.core.vehicle_state().ground == ft.Ground.UNKNOWN
    if phase == Phase.TAKING_OFF:  # after a short stop it goes on, as with a report that is a little old
        assert still < 0.8 or (r.phase == Phase.HANDED_OVER and not r.sent(since=since))
    else:
        assert r.phase == phase and not r.sent(since=since)
    if phase == Phase.IDLE:
        assert not r.begin('m2').accepted
    elif phase == Phase.WAITING:
        r.land()
        assert r.code() != Code.OK


def test_no_disarm_while_a_newer_report_could_not_be_read():
    r = unanswered(Rig())
    r.run(2.0)
    r.give(replace(r.status(), stamp=r.now + 0.3))
    since = r.mark()
    r.down.cut = {ft.Status}
    r.run(1.5)
    assert not r.sent(ft.Disarm, since=since)
    r.down.cut = set()
    r.run(2.0)
    assert r.sent(ft.Disarm, since=since)


def test_a_pilot_who_came_while_the_clock_stood_still_is_not_landed():
    r = Rig().to(Phase.MOVING)
    r.land()
    assert r.phase == Phase.LANDING
    r.held = r.now
    r.run(0.3)
    r.px4.pilot_takes()
    r.give(r.px4.status())
    since = r.mark()
    r.held, r.down.cut = None, {ft.Status}
    r.give(replace(r.position(), velocity=(0.0, 0.0, 0.0)))  # it has braked
    r.run(0.2)
    assert not r.sent(ft.AskToLand, since=since)


@pytest.mark.parametrize(('slow', 'pause'), [(4, 0.0), (12, 0.0), (1, 0.6)])
def test_one_message_from_the_future_changes_nothing(slow, pause):
    r = Rig().to(Phase.MOVING)
    r.slow = slow
    r.give(replace(r.px4.position(), stamp=r.now + 5.0))
    r.down.cut = {ft.Position}
    r.run(0.2 * slow)
    r.paused = True
    r.run(pause)
    assert r.phase == Phase.MOVING


def test_a_clock_that_is_sometimes_late_changes_nothing():
    r = Rig().to(Phase.MOVING)
    for _ in range(4):
        r.give(replace(r.px4.position(), stamp=r.now + 0.3))
        r.run(0.3)
    assert r.phase == Phase.MOVING


def test_a_drone_on_the_ground_needs_no_position_after_a_message_from_the_future():
    r = Rig().to(Phase.IDLE)
    r.give(replace(r.px4.position(), stamp=r.now + 5.0))
    r.down.cut = {ft.Position}
    r.run(5.0)
    assert r.core.vehicle_state().ground == ft.Ground.SAFE


def test_nothing_is_valid_while_the_clock_stands_still():
    r = Rig().to(Phase.MOVING)
    r.paused = True
    r.run(10.2)
    state = r.core.vehicle_state()
    assert (state.position_valid, state.heading_valid, state.control) == (False, False, ft.Control.UNKNOWN)


def test_a_goal_is_answered_once_and_told_how_it_goes():
    r = Rig().to(Phase.HOVERING)
    r.goto(6.0, 0.0, 5.0)
    r.run(20.0, until=lambda: r.code() is not None)
    left = [
        item.values['distance_remaining']
        for _, item in r.outputs
        if isinstance(item, ft.Feedback) and item.goal is r.last
    ]
    assert left[0] > 5.5 and left[-1] < 0.4 and r.code() == Code.OK
    assert near(r.answers()[0].final_pose[:3], (6.0, 0.0, 5.0), 0.4)
    r.run(5.0)
    assert len(r.answers()) == 1 and near(r.here, (6.0, 0.0, 5.0), 0.05)


def test_no_disarm_can_be_forced():
    assert not fields(ft.Disarm)
