"""Drive one report trial through the current execution and action interfaces."""

import uuid

from flight_interfaces.action import GoTo, Land, Takeoff
from flight_interfaces.msg import FlightState
from flight_interfaces.srv import BeginExecution, FinishExecution
from geometry_msgs.msg import Point
from rclpy.action import ActionClient

from flight_report import ARRIVAL, BRAKING_LIMIT, CANCEL_SPEED, DEFAULT_SPEED, SETTLE
from run_mission import released_by


def fly(node, data, now, wait, ready):
    owner = f'report-{uuid.uuid4()}'
    state = []

    def observe(msg):
        state.append((msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9, msg))

    node.create_subscription(FlightState, '/flight/state', observe, 10)
    begin = node.create_client(BeginExecution, '/flight/begin_execution')
    finish = node.create_client(FinishExecution, '/flight/finish_execution')
    takeoff, goto, land = [
        ActionClient(node, cls, '/flight/' + name)
        for cls, name in ((Takeoff, 'takeoff'), (GoTo, 'go_to'), (Land, 'land'))
    ]
    wait(
        lambda: ready()
        and len(state) > 1
        and state[-2][0] < state[-1][0]
        and state[-1][1].ready
        and 0 <= now() - state[-1][0] < 1
        and begin.service_is_ready()
        and finish.service_is_ready()
        and all(client.server_is_ready() for client in (takeoff, goto, land)),
        90,
    )

    def answer(future):
        wait(future.done, 120)
        return future.result()

    def send(client, goal, event):
        data[event] = now()
        handle = answer(client.send_goal_async(goal))
        if not handle.accepted:
            raise RuntimeError(f'{event} rejected')
        return handle

    def complete(handle):
        result = answer(handle.get_result_async()).result
        if not result.success:
            raise RuntimeError(result.message)

    case = data['case']
    height = 10.0 if case == 'descend' else 3.0
    target = [12.0, 0.0, {'climb': 10.0, 'descend': 3.0}.get(case, height)]
    data.update(
        height=height, target=target, heading_deg=0.0, speed_m_s=DEFAULT_SPEED if case == 'leg' else CANCEL_SPEED
    )
    args = {'execution_id': owner, 'timeout_s': 300.0}
    if not answer(begin.call_async(BeginExecution.Request(execution_id=owner))).accepted:
        raise RuntimeError('reservation rejected')
    success = False
    try:
        complete(send(takeoff, Takeoff.Goal(**args, altitude_m=height), 'takeoff'))
        point = Point(x=target[0], y=target[1], z=target[2])
        handle = send(goto, GoTo.Goal(**args, position_enu_m=point, tolerance_m=ARRIVAL, hold_s=SETTLE), 'goto')
        if case == 'leg':
            complete(handle)
            complete(send(land, Land.Goal(**args), 'land'))
        else:
            wait(lambda: data['estimate'][-1]['speed'] >= CANCEL_SPEED, 20)
            data['cancel'] = now()
            if not answer(handle.cancel_goal_async()).goals_canceling:
                raise RuntimeError('cancel rejected')
            wait(lambda: now() >= data['cancel'] + BRAKING_LIMIT or not data['status'][-1]['armed'], 15)
            if data['status'][-1]['armed'] and not data['status'][-1]['landing']:
                complete(send(land, Land.Goal(**args), 'land'))
        wait(lambda: not data['status'][-1]['armed'] and data['landed'][-1]['value'], 90)
        success = True
    finally:
        reply = answer(
            finish.call_async(FinishExecution.Request(execution_id=owner, success=success, reason='flight report'))
        )
        if reply.accepted and reply.status == FinishExecution.Response.STATUS_RECOVERING:
            wait(lambda: released_by(state[-1][1], owner), 15)
        elif not reply.safe or not reply.accepted:
            raise RuntimeError(reply.message)
