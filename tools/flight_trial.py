"""Fly the running flight node for ``record_flight.py``, which records it.

The report judges its own trials, see ROUTES there. The others are judged here:

- tour: a leg of 12 m at 2 m/s that keeps the heading, a turn, a hold, a second leg that is cancelled at 3 m/s, a third
  one from there back to the start, and a landing;
- replace: in the middle of a leg that climbs, another goal: on the same way, but down;
- takeover: somebody else selects PX4's Hold mode in the air, and later its Land mode;
- killed: the node is killed in the air. Start the demo again afterwards.
"""

import itertools
import json
import math
import os
import signal
import time
import uuid
from pathlib import Path

from flight_interfaces.action import GoTo, Hold, Land, Takeoff
from flight_interfaces.msg import FlightCode, MissionProgress, VehicleState
from flight_interfaces.srv import BeginMission, EndMission
from rclpy.action import ActionClient

from camera_tools.qos import FLIGHT, FLIGHT_HISTORY, TO_PX4
from failsafe import adapter_pid
from flight_report import (
    ARRIVAL,
    BRAKING_LIMIT,
    CANCEL_SPEED,
    CANCEL_VERTICAL,
    CANCELLED,
    HOLD_M,
    LEVEL_LEG_M,
    REQUESTED_HEADING,
    SETTLE,
    STOP_DISTANCE,
    TEST_LEG_PEAK,
    check_flight_end,
    check_streams,
    from_line,
    hold_error,
    speed_now,
    trial_route,
    window,
)
from px4_flight_adapter.topics import VEHICLE_COMMAND_TOPIC, VehicleCommand

AUTO, LOITER, LAND = 4.0, 3.0, 6.0  # PX4's custom modes
# At the limit the drone flies up to 0.1 m/s slower than that now and then. This keeps it above 3 m/s.
CANCEL_LIMIT = CANCEL_SPEED + 0.2
STREAM_DELAY_S = 0.2


class Trial:
    def __init__(self, node, data, now, wait):
        self.node, self.data, self.now, self.wait = node, data, now, wait
        self.states = data.setdefault('states', [])
        self.state = None
        self.mission_id, self.sequence, self.ticks = f'trial-{uuid.uuid4()}', 0, 0
        self.begin = node.create_client(BeginMission, 'flight/begin_mission')
        self.end = node.create_client(EndMission, 'flight/end_mission')
        self.goals = {
            kind: ActionClient(node, kind, f'flight/{name}')
            for kind, name in ((Takeoff, 'takeoff'), (GoTo, 'go_to'), (Hold, 'hold'), (Land, 'land'))
        }
        self.progress = node.create_publisher(MissionProgress, 'flight/mission_progress', FLIGHT)
        self.command = node.create_publisher(VehicleCommand, VEHICLE_COMMAND_TOPIC, TO_PX4)
        node.create_subscription(VehicleState, 'flight/state', self._on_state, FLIGHT_HISTORY)
        node.create_timer(0.1, self._sign_of_life)  # simulated time, as in a tree that ticks

    def _on_state(self, msg):
        old, self.state = self.state, msg
        if old is None or (old.phase, old.control, old.detail) != (msg.phase, msg.control, msg.detail):
            row = {'t': self.now(), 'phase': msg.phase, 'control': msg.control, 'detail': msg.detail}
            self.states.append(row)
            print(f'{row["t"]:8.2f} phase {msg.phase} control {msg.control}: {msg.detail or msg.not_ready_reason}')

    def _sign_of_life(self):
        self.ticks += 1
        msg = MissionProgress(mission_id=self.mission_id, completed_ticks=self.ticks)
        msg.header.stamp = self.node.get_clock().now().to_msg()
        self.progress.publish(msg)

    def answer(self, future):
        self.wait(future.done, 120)
        return future.result()

    def send(self, kind, **fields):
        self.sequence += 1
        goal = kind.Goal(mission_id=self.mission_id, sequence=self.sequence, **fields)
        handle = self.answer(self.goals[kind].send_goal_async(goal))
        return handle, handle.get_result_async()

    def complete(self, sent, code=FlightCode.OK):
        result = self.answer(sent[1]).result
        if result.code != code:
            raise RuntimeError(f'expected code {code}, got {result.code}: {result.message}')
        return result

    def go_to(self, x, y, z, **fields):
        goal = GoTo.Goal()
        goal.target.header.frame_id = 'mission'
        goal.target.point.x, goal.target.point.y, goal.target.point.z = map(float, (x, y, z))
        return self.send(GoTo, target=goal.target, **fields)

    def cancel_at_speed(self, sent):
        """Once it flies at a steady 3 m/s. Returns the flight time of the cancel, on PX4's clock.

        While it still speeds up, a cancel is another trial: PX4 needs some tenths of a second to stop doing that.
        """

        def steady():
            before, last = (self.data['estimate'][n]['speed'] for n in (-10, -1))  # 0.2 s
            # Not at the peak of the overshoot: from there, a rise in speed would look smaller than it is.
            return (
                speed_now(self.data['estimate']) >= CANCEL_SPEED and last < CANCEL_LIMIT and abs(last - before) < 0.03
            )

        self.wait(steady, 20)
        at = max(self.now(), self.data['estimate'][-1]['t'])
        if not self.answer(sent[0].cancel_goal_async()).goals_canceling:
            raise RuntimeError('cancel rejected')
        self.complete(sent, FlightCode.CANCELLED)
        return at

    def truth(self):
        return self.data['truth'][-1]

    def down(self):
        self.wait(lambda: not self.data['status'][-1]['armed'] and self.data['landed'][-1]['value'], 90)


def fly(node, data, now, wait, ready):
    trial = Trial(node, data, now, wait)
    ready_to_begin = VehicleState.GROUND_CAN_BE_PREPARED
    wait(
        lambda: (
            ready()
            and trial.state is not None
            and trial.state.ground == ready_to_begin
            and trial.state.phase == VehicleState.PHASE_IDLE
            and trial.begin.service_is_ready()
            and all(client.server_is_ready() for client in trial.goals.values())
        ),
        90,
    )
    reply = trial.answer(trial.begin.call_async(BeginMission.Request(mission_id=trial.mission_id)))
    if not reply.accepted:
        raise RuntimeError(reply.message)
    CASES.get(data['case'], fly_reported)(trial)
    trial.down()
    if data['case'] not in ('takeover', 'killed'):
        trial.answer(trial.end.call_async(EndMission.Request(mission_id=trial.mission_id, completed=True)))
        wait(lambda: trial.state.last_mission_id == trial.mission_id, 10)
        if trial.state.last_mission_code != FlightCode.OK:
            raise RuntimeError(f'the mission ended with code {trial.state.last_mission_code}')
    # The recorder needs a little more than the landing.
    until = now() + 1.0
    wait(lambda: now() > until, 5)
    if data['case'] in ('takeover', 'killed'):
        late = sent_after(trial, data['silent_from'])
        if late:
            raise RuntimeError(f'not silent: {late[:3]}')
        print('silent for the rest of the flight')


def fly_reported(trial):
    data, now = trial.data, trial.now
    case = data['case']
    height, target = trial_route(case, long=True)
    data.update(height=height, target=target, heading_deg=0.0, takeoff=now())
    trial.complete(trial.send(Takeoff, height=height))
    data['goto'] = now()
    speed = {'max_horizontal_speed': CANCEL_LIMIT} if case in CANCELLED else {}
    # 5 m of height over each 12 m, at that speed.
    if case in ('climb', 'descend'):
        speed['max_vertical_speed'] = CANCEL_VERTICAL
    sent = trial.go_to(*target, heading_mode=GoTo.Goal.HEADING_ANGLE, heading=0.0, **speed)
    if case not in CANCELLED:
        trial.complete(sent)
    else:
        data['cancel'] = trial.cancel_at_speed(sent)
        trial.wait(lambda: now() >= data['cancel'] + BRAKING_LIMIT, 15)
    data['land'] = now()
    trial.complete(trial.send(Land))


def tour(trial):
    data, now = trial.data, trial.now
    data['takeoff'] = now()
    trial.complete(trial.send(Takeoff, height=3.0))
    data['goto'] = now()
    before = data['heading_deg'] = data['estimate'][-1]['heading']
    trial.complete(trial.go_to(12.0, 0.0, 3.0, max_horizontal_speed=2.0))
    data['turn'] = now()
    turned = math.radians(before + 90.0)
    trial.complete(trial.go_to(12.0, 0.0, 3.0, heading_mode=GoTo.Goal.HEADING_ANGLE, heading=turned))
    data['hold'] = now()
    trial.complete(trial.send(Hold, duration=5.0))
    data['second'] = now()
    sent = trial.go_to(-3.0, 0.0, 3.0, max_horizontal_speed=CANCEL_LIMIT)
    data['cancel'] = trial.cancel_at_speed(sent)
    trial.wait(lambda: now() >= data['cancel'] + BRAKING_LIMIT, 15)
    data['third'] = now()
    trial.complete(trial.go_to(0.0, 0.0, 3.0))
    data['land'] = now()
    trial.complete(trial.send(Land))


def judge_tour(data):
    try:
        judge_tour_recording(data)
    except KeyError as exc:
        raise ValueError(f'missing {exc.args[0]} in tour recording') from exc
    except (TypeError, IndexError, StopIteration, OverflowError, AttributeError, ZeroDivisionError) as exc:
        raise ValueError(f'incomplete tour recording: {exc}') from exc


def judge_tour_recording(data):
    json.dumps(data, allow_nan=False)  # max() can pass over a value that is not a number. This cannot
    stages = ('takeoff', 'goto', 'turn', 'hold', 'second', 'cancel', 'third', 'land', 'end')
    if any(data[a] >= data[b] for a, b in itertools.pairwise(stages)):
        raise ValueError('invalid tour order')
    if data['second'] - data['hold'] < 5.0 - 1e-9:
        raise ValueError('Hold lasted less than 5 s')
    check_streams(data, data['takeoff'], data['end'], data['goto'])
    truth, estimate = data['truth'], data['estimate']
    before, turned = data['heading_deg'], data['heading_deg'] + 90.0
    start = next(row['p'] for row in reversed(truth) if row['t'] <= data['takeoff'])
    leg = window(truth, data['goto'], data['turn'])
    cancelled = min(truth, key=lambda row: abs(row['t'] - data['cancel']))['p']

    def off(heading, first, last):
        return max(abs(math.remainder(row['heading'] - heading, 360)) for row in window(estimate, first, last))

    def goal(x):
        return start[0] + x, start[1], start[2] + 3.0

    def missed(x, end):
        """The furthest from the goal in the last second before the node said that the drone has arrived."""
        return max(math.dist(row['p'], goal(x)) for row in window(truth, end - SETTLE, end))

    # The drone faces along the first leg, but across the others.
    numbers = {
        'leg_peak_m_s': (max(math.hypot(*row['v'][:2]) for row in leg), TEST_LEG_PEAK),
        'leg_line_m': (max(from_line(row['p'], leg[0]['p'], goal(12.0)) for row in leg), LEVEL_LEG_M),
        'leg_arrival_m': (missed(12.0, data['turn']), ARRIVAL),
        'leg_heading_deg': (off(before, data['goto'], data['turn']), REQUESTED_HEADING),
        'turn_arrival_m': (missed(12.0, data['hold']), ARRIVAL),
        'turned_heading_deg': (off(turned, data['hold'], data['land']), REQUESTED_HEADING),
        'hold_drift_m': (hold_error(window(truth, data['hold'], data['second'])), HOLD_M),
        'stop_m': (
            max(math.dist(cancelled[:2], row['p'][:2]) for row in window(truth, data['cancel'], data['third'])),
            STOP_DISTANCE,
        ),
        'last_arrival_m': (missed(0.0, data['land']), ARRIVAL),
    }
    print(' '.join(f'{name}={value:.3f}' for name, (value, _) in numbers.items()))
    outside = [name for name, (value, limit) in numbers.items() if not value <= limit]
    if speed_now(window(estimate, data['second'], data['cancel'])) < CANCEL_SPEED:
        outside.append('cancel at speed')

    def check(name, value, limit):
        if not value <= limit:
            outside.append(name)

    check_flight_end(data, data['land'], start[2], check, outside)
    if outside:
        raise RuntimeError(f'outside the limits: {", ".join(outside)}')


def replace(trial):
    data, now = trial.data, trial.now
    data['takeoff'] = now()
    trial.complete(trial.send(Takeoff, height=3.0))
    data['goto'] = now()
    first = trial.go_to(12.0, 0.0, 8.0)
    start = trial.truth()['p']
    trial.wait(lambda: trial.truth()['p'][0] - start[0] >= 6.0, 20)
    data['replaced'], turned = now(), trial.truth()['p']
    second = trial.go_to(18.0, 0.0, 3.0)
    trial.complete(first, FlightCode.REPLACED)
    trial.complete(second)
    data['land'] = now()
    end = trial.truth()['p']
    data['away'] = max(
        from_line(row['p'], turned, end) for row in window(data['truth'], data['replaced'], data['land'])
    )
    print(f'after {math.dist(turned, end):.1f} m, at most {data["away"]:.2f} m from the line between the two places')
    trial.complete(trial.send(Land))


def on_the_way(trial):
    trial.data['takeoff'] = trial.now()
    trial.complete(trial.send(Takeoff, height=3.0))
    trial.data['goto'] = trial.now()
    sent = trial.go_to(12.0, 0.0, 3.0, max_horizontal_speed=2.0)
    trial.wait(lambda: trial.data['estimate'][-1]['speed'] >= 1.5, 20)
    return sent


def select(trial, mode):
    """As a ground station does it: another sender, and nothing to do with the node."""
    from record_flight import command_fields

    msg = VehicleCommand(
        timestamp=round(trial.now() * 1e6),
        command=VehicleCommand.VEHICLE_CMD_DO_SET_MODE,
        param1=1.0,
        param2=AUTO,
        param3=mode,
        target_system=1,
        target_component=1,
        source_system=255,
        source_component=190,
        from_external=True,
    )
    trial.data.setdefault('trial_commands', []).append({'t': msg.timestamp / 1e6, **command_fields(msg)})
    trial.command.publish(msg)


def sent_after(trial, start):
    """Exempt each mode request we actually sent once, including a request heard before the result."""
    own = list(trial.data.get('trial_commands', []))
    late = []
    # The adapter's messages carry no time of sending. The stream may still deliver what was sent just before.
    # A command is rare and must never come, so there the first one counts.
    for index, row in enumerate(trial.data['commands']):
        if 'seen' not in row:
            raise ValueError('missing command receipt time (seen)')
        if row['kind'] == 'command' and own and all(row.get(k) == v for k, v in own[0].items()):
            own.pop(0)
            continue
        if row['kind'] != 'command':
            if max(row['t'], row['seen']) > start + STREAM_DELAY_S:
                late.append(row)
        elif max(row['t'], row['seen']) > start or index >= trial.data.get('silent_index', math.inf):
            late.append(row)
    return late


def takeover(trial):
    sent = on_the_way(trial)
    select(trial, LOITER)
    trial.complete(sent, FlightCode.PILOT_TOOK_OVER)
    silent = trial.now()
    trial.data.update(silent_from=silent, silent_index=len(trial.data['commands']))
    trial.wait(lambda: trial.now() > silent + 10.0, 15)
    if not trial.data['status'][-1]['armed'] or sent_after(trial, silent):
        raise RuntimeError(f'not silent, or not flying: {sent_after(trial, silent)[:3]}')
    if trial.state.phase != VehicleState.PHASE_HANDED_OVER:
        raise RuntimeError(f'phase {trial.state.phase}')
    select(trial, LAND)


def killed(trial):
    on_the_way(trial)
    node = adapter_pid()
    # The launch program ends everything here when the node dies, this recorder too. So it must not notice.
    launch = next(line.split()[1] for line in Path(f'/proc/{node}/status').read_text().splitlines() if 'PPid' in line)
    os.kill(int(launch), signal.SIGSTOP)
    os.kill(node, signal.SIGKILL)
    at, place = trial.now(), trial.truth()['p']
    trial.data.update(silent_from=at, silent_index=len(trial.data['commands']))
    real = time.monotonic()
    trial.wait(lambda: trial.data['status'][-1]['landing'], 10)
    seen = trial.data['status'][-1]
    print(f'PX4 lands {seen["seen"] - at:.2f} s after the kill (real: {time.monotonic() - real:.2f} s)')
    trial.down()
    late = sent_after(trial, at)
    print(f'landed {math.dist(place[:2], trial.truth()["p"][:2]):.2f} m from there, {len(late)} commands after it')
    if late:
        raise RuntimeError('somebody still sends')


CASES = {'tour': tour, 'replace': replace, 'takeover': takeover, 'killed': killed}
