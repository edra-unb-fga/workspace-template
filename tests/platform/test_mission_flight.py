"""The mission program and the flight node, each as a program of its own, flying the stand-in for PX4."""

import importlib.util
import json
import math
import os
import re
import signal
import subprocess
import sys
import time

import pytest
from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from btcpp_ros2_interfaces.action import ExecuteTree
from flight_interfaces.msg import MissionProgress, VehicleState
from flight_interfaces.srv import LandNow
from flight_stand_in import StandIn, ft
from px4_msgs.msg import VehicleLocalPosition
from rclpy.action import ActionClient

import edra_pytest
import scenario as scenarios
from yamlio import load_unique

MISSIONS = {
    'hover': ('reference_missions', 90),
    'waypoint': ('reference_missions', 90),
    'route': ('reference_missions', None),
    'multi_flight': ('reference_missions', None),
    'inspection': ('downstream_example', None),
}
BEGIN = '<BeginMission/>'
TAKEOFF = '<Takeoff height="2"/>'
HOVER = '<Hold until_replaced="true"/>'
LAND = '<Land/>'


def go_to(x, y, z, frame='mission', more=''):
    return f'<GoTo frame="{frame}" x="{x}" y="{y}" z="{z}" {more}/>'


def launch_parameters(mission):
    """What demo.launch.py makes of a mission, on the simulator's clock."""
    path = get_package_share_directory('reference_missions') + '/launch/demo.launch.py'
    spec = importlib.util.spec_from_file_location('demo_launch', path)
    launch = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(launch)
    return launch._write_executor_params_file(launch._executor_parameters(mission))


def mission_runner(mission):
    program = get_package_prefix('mission_executor') + '/lib/mission_executor/mission_runner'
    return [program, '--ros-args', '--params-file', launch_parameters(mission)]


class Program:
    """mission_runner, as the demo starts it."""

    def __init__(self, world, mission, env=None):
        self.world, self.tree = world, mission['tree']
        self.process = subprocess.Popen(mission_runner(mission), env=env)
        self.client = ActionClient(world.node, ExecuteTree, '/mission/execute')

    def start_mission(self):
        world = self.world
        world.run(60.0, until=lambda: self.client.server_is_ready() and world.state.ground == ready)
        handle = world.answer(self.client.send_goal_async(ExecuteTree.Goal(target_tree=self.tree)), 30.0)
        assert handle.accepted
        self.handle = handle
        self.result = handle.get_result_async()

    def ends(self, status, seconds=120.0):
        answer = self.world.answer(self.result, seconds)
        assert answer.status == status, answer
        # rclpy hands over an action's result before a message that arrived earlier. So take that in as well.
        self.world.step()
        self.world.step()
        return answer.result.return_message

    def stop(self, how=signal.SIGINT):
        if self.process.poll() is None:
            self.process.send_signal(how)
        try:
            self.process.wait(timeout=10)
        except subprocess.TimeoutExpired:
            self.process.kill()
            self.process.wait()


# demo.launch.py with another scenario file
DEMO = """
import importlib.util
from pathlib import Path

spec = importlib.util.spec_from_file_location('demo_launch', {launch!r})
demo = importlib.util.module_from_spec(spec)
spec.loader.exec_module(demo)
demo.Path = lambda _: Path({scenario!r})
{change}
generate_launch_description = demo.generate_launch_description
"""
CAMERA = {'expected_frame': 'camera_optical_frame', 'extrinsics': {'translation': [0.0, 0.0, -0.1]}}


class Demo(Program):
    """demo.launch.py with all its programs, as the core container runs it."""

    def __init__(self, world, mission, vehicle, folder, *arguments, change=''):
        self.world, self.tree = world, mission['tree']
        scenario, launch = folder / 'scenario.json', folder / 'test.launch.py'
        vehicle = scenarios.load_vehicle('x500') | {'cameras': {'camera': CAMERA}} | vehicle
        if world.quiet_after_start is not None:
            vehicle['flight'] = vehicle['flight'] | {'quiet_after_start_s': world.quiet_after_start}
        scenario.write_text(json.dumps({'mission': mission, 'vehicle': vehicle, 'perception': {'kind': 'none'}}))
        real = get_package_share_directory('reference_missions') + '/launch/demo.launch.py'
        launch.write_text(DEMO.format(launch=real, scenario=str(scenario), change=change))
        self.process = subprocess.Popen(['ros2', 'launch', str(launch), *arguments])
        self.client = ActionClient(world.node, ExecuteTree, '/mission/execute')
        # The launch may also stop everything before a first message arrives.
        world.run(60.0, until=lambda: world.seen.states or self.ended())

    def kill(self, name, how=signal.SIGKILL):
        subprocess.run(['pkill', f'-{how:d}', '-P', str(self.process.pid), '-f', f'/{name} '], check=True)

    def ended(self):
        return self.process.poll() is not None


ready = VehicleState.GROUND_CAN_BE_PREPARED


@pytest.fixture
def world():
    stand_in = StandIn(domain=172, quiet_after_start=0.5)
    try:
        yield stand_in
    finally:
        stand_in.close()


@pytest.fixture
def program(world, monkeypatch, tmp_path):
    """Starts both programs. The mission is a dictionary as in a scenario, or the inside of a tree."""
    monkeypatch.setenv('ROS_DOMAIN_ID', '172')
    programs = []

    def start(mission, launched=None, change='', **vehicle):
        if isinstance(mission, str):
            # A package of its own, with nothing but this tree.
            (tmp_path / 'share/ament_index/resource_index/packages').mkdir(parents=True)
            (tmp_path / 'share/ament_index/resource_index/packages/test_trees').touch()
            (tmp_path / 'share/test_trees/trees').mkdir(parents=True)
            (tmp_path / 'share/test_trees/trees/test.xml').write_text(
                f'<root BTCPP_format="4"><BehaviorTree ID="Test">{mission}</BehaviorTree></root>'
            )
            monkeypatch.setenv('AMENT_PREFIX_PATH', str(tmp_path), prepend=':')
            limits = {'mission_timeout_s': 300.0, 'recovery_timeout_s': 15.0}
            mission = {'package': 'test_trees', 'tree': 'Test', 'parameters': limits}
        if launched is not None:  # the arguments of the launch file, which starts the flight node as well
            programs.append(Demo(world, mission, vehicle, tmp_path, *launched, change=change))
            return programs[-1]
        world.start()
        programs.append(Program(world, mission))
        return programs[-1]

    yield start
    for item in programs:
        item.stop()


def test_tree_ticks_in_flight_time(world, program):
    world.speed = 5.0
    running = program(f'<Sequence>{BEGIN}{TAKEOFF}{HOVER}</Sequence>')
    ticks = []
    world.node.create_subscription(MissionProgress, 'flight/mission_progress', ticks.append, 100)
    running.start_mission()
    world.run(60.0, until=world.phase('HOLDING'))
    ticks.clear()
    world.run(3.0)
    assert 50 <= len(ticks) <= 65
    assert world.call(LandNow, reason='end of test').accepted
    running.ends(GoalStatus.STATUS_ABORTED)


@pytest.mark.parametrize('name', MISSIONS)
def test_shipped_missions_fly(world, program, name):
    package, heading = MISSIONS[name]
    with open(f'{get_package_share_directory(package)}/config/{name}.yaml', encoding='utf-8') as file:
        mission = {'package': package, **load_unique(file)}
    mission['parameters']['hold_s'] = 1.0
    running = program(mission)
    begins_facing = world.px4.heading
    running.start_mission()
    headings = []
    world.on_step = lambda: world.phase('HOLDING')() and headings.append(math.degrees(world.px4.heading))
    message = running.ends(GoalStatus.STATUS_SUCCEEDED)
    mission_id, _, detail = message.partition(' ')
    assert detail == 'landed and disarmed confirmed'
    assert (world.state.last_mission_id, world.state.last_mission_code) == (mission_id, 0)
    assert world.px4.landed and not world.px4.armed
    # Two of them look at something in the north. The others keep the heading they had on the ground.
    expected = math.degrees(begins_facing) if heading is None else heading
    assert headings and all(abs(math.remainder(value - expected, 360)) < 6 for value in headings)


def test_a_tree_reacts_to_a_refusal_and_flies_relative_to_itself(world, program):
    leg = go_to(0.5, 0, 0, 'body_level', 'code="{code}"')
    running = program(
        f'<Sequence>{BEGIN}{TAKEOFF}'
        f'<Fallback>{go_to(60, 0, 2, more="""code="{code}" """)}<ScriptCondition code="code == 105"/></Fallback>'
        f'{leg * 6}{LAND}</Sequence>'
    )
    start = tuple(world.px4.place)
    running.start_mission()
    running.ends(GoalStatus.STATUS_SUCCEEDED)
    assert math.dist(world.px4.place[:2], start[:2]) == pytest.approx(3.0, abs=0.5)


def test_a_goal_that_the_tree_gives_up_makes_room_for_the_next(world, program):
    # The time limit cancels the first goal in full flight. The second one is accepted while the drone still brakes.
    running = program(
        f'<Sequence>{BEGIN}{TAKEOFF}<ForceSuccess><TimeLimit seconds="3">{go_to(20, 0, 2)}</TimeLimit></ForceSuccess>'
        f'{go_to(0, 3, 2)}{LAND}</Sequence>'
    )
    start, farthest = tuple(world.px4.place), []
    world.on_step = lambda: farthest.append(world.px4.place[0] - start[0])
    running.start_mission()
    running.ends(GoalStatus.STATUS_SUCCEEDED)
    assert 1.0 < max(farthest) < 15.0
    assert math.dist(world.px4.place[:2], (start[0], start[1] + 3.0)) < 0.5


def test_cancelling_the_mission_lands(world, program):
    running = program(f'<Sequence>{BEGIN}{TAKEOFF}{HOVER}</Sequence>')
    running.start_mission()
    world.run(60.0, until=world.phase('HOLDING'))
    running.handle.cancel_goal_async()
    message = running.ends(GoalStatus.STATUS_CANCELED)
    assert message.endswith('landed and disarmed confirmed')
    assert world.state.last_mission_code == ft.Code.MISSION_ENDED


@pytest.mark.parametrize('how', [signal.SIGINT, signal.SIGTERM])
def test_a_program_that_is_asked_to_stop_ends_its_mission_first(world, program, how):
    running = program(f'<Sequence>{BEGIN}{TAKEOFF}{HOVER}</Sequence>')
    running.start_mission()
    world.run(60.0, until=world.phase('HOLDING'))
    running.process.send_signal(how)
    # At once, and not only after the 5 s without a sign of life.
    world.run(4.0, until=world.phase('LANDING'))
    assert 'the mission program was stopped' in world.state.detail
    world.run(60.0, until=world.phase('IDLE'))
    assert world.state.last_mission_code == ft.Code.MISSION_ENDED
    assert running.process.wait(timeout=10) == 0


def test_the_vehicle_file_decides_what_the_demo_may_fly(world, program, monkeypatch, tmp_path):
    monkeypatch.setenv('ROS_LOG_DIR', str(tmp_path / 'log'))
    x500 = scenarios.load_vehicle('x500')

    def refused(goal):
        return f'<Fallback>{goal}<ScriptCondition code="code == 105"/></Fallback>'  # OUTSIDE_LIMITS

    # The normal x500 accepts all three.
    too_far, too_fast, too_loose = (
        go_to(*goal, more=f'code="{{code}}" timeout="1" {more}')
        for goal, more in (
            ((12, 0, 2), ''),
            ((4, 0, 2), 'max_horizontal_speed="1.5"'),
            ((4, 0, 2), 'tolerance="0.6"'),
        )
    )
    demo = program(
        f'<Sequence>{BEGIN}{TAKEOFF}{refused(too_far)}{refused(too_fast)}{refused(too_loose)}'
        f'{go_to(4, 0, 2)}{LAND}</Sequence>',
        launched=[],
        limits=x500['limits'] | {'sideways_speed_m_s': 1.0},
        allowed_space=x500['allowed_space'] | {'radius_m': 10.0},
        flight=x500['flight'] | {'max_tolerance_m': 0.5, 'adapter_silence_s': 4.5},
    )
    start, speeds = tuple(world.px4.place), []
    world.on_step = lambda: speeds.append(math.hypot(*world.px4.velocity[:2]))
    demo.start_mission()
    demo.ends(GoalStatus.STATUS_SUCCEEDED)
    assert math.dist(world.px4.place[:2], (start[0] + 4.0, start[1])) < 0.6
    assert 0.8 < max(speeds) < 1.2
    said = ''.join(path.read_text() for path in (tmp_path / 'log').rglob('*.log'))
    assert 'max_radius 10, ' in said and '[mission_executor]: runs with: adapter_silence_s 4.5' in said
    assert 'the flight node has all 45 numbers of the vehicle x500' in said


# The flight node is started without one of its numbers, so it uses its own default.
LOSES_A_NUMBER = """
real_node = demo.Node
def node(**kwargs):
    if kwargs['executable'] == 'flight_node':
        del kwargs['parameters'][0]['max_radius']
    return real_node(**kwargs)
demo.Node = node
"""


def test_no_mission_can_start_when_a_number_did_not_arrive(world, program, monkeypatch, tmp_path):
    monkeypatch.setenv('ROS_LOG_DIR', str(tmp_path / 'log'))
    space = scenarios.load_vehicle('x500')['allowed_space'] | {'radius_m': 10.0}
    demo = program(f'<Sequence>{BEGIN}{LAND}</Sequence>', launched=[], change=LOSES_A_NUMBER, allowed_space=space)
    offered = []
    world.on_step = lambda: demo.client.server_is_ready() and offered.append(True)
    world.run(30.0, until=demo.ended)
    assert demo.process.returncode == 1 and not offered
    said = ''.join(path.read_text() for path in (tmp_path / 'log').rglob('*.log'))
    assert 'does not have the numbers of the vehicle x500: max_radius 50.0, not 10.0' in said


def test_the_mission_program_refuses_a_parameter_it_does_not_know():
    command = [get_package_prefix('mission_executor') + '/lib/mission_executor/mission_runner', '--check', '--ros-args']
    result = subprocess.run([*command, '-p', 'adapter_silense_s:=4.0'], capture_output=True, text=True, timeout=30)
    assert result.returncode == 1 and 'unknown parameter: adapter_silense_s' in result.stderr


LEG = f'<Sequence>{BEGIN}{TAKEOFF}{go_to(20, 0, 2)}{HOVER}</Sequence>'


@pytest.mark.parametrize('name', ['mission_runner', 'camera_frames'])
def test_the_flight_node_lands_when_another_program_of_the_demo_dies(world, program, name):
    demo = program(LEG, launched=[])
    demo.start_mission()
    start, failsafes = world.px4.place[0], []
    world.on_step = lambda: failsafes.append(world.px4.failsafe)
    world.run(60.0, until=lambda: world.px4.place[0] - start > 5.0)
    demo.kill(name)
    world.run(90.0, until=demo.ended)
    assert not world.px4.armed and not any(failsafes)
    assert world.phase('IDLE')() and world.state.last_mission_code == ft.Code.LAND_NOW
    assert demo.process.returncode == 1


# The first two requests get lost, and each one is told to the test.
LOSES_REQUESTS = """
from rclpy.task import Future
real_init = demo._Ending.__init__
def init(self, context):
    real_init(self, context)
    real_call, calls = self.land_now.call_async, []
    def call_async(request):
        calls.append(request)
        print('request', len(calls), file=open({log!r}, 'a'))
        return real_call(request) if len(calls) > 2 else Future()
    self.land_now.call_async = call_async
demo._Ending.__init__ = init
"""


def test_the_demo_asks_for_the_landing_until_it_begins(world, program, tmp_path):
    log = tmp_path / 'requests'
    demo = program(LEG, launched=['landing_timeout_s:=30'], change=LOSES_REQUESTS.format(log=str(log)))
    demo.start_mission()
    world.run(60.0, until=world.phase('HOLDING'))
    demo.kill('camera_frames')
    world.run(90.0, until=demo.ended)
    assert not world.px4.armed and world.state.last_mission_code == ft.Code.LAND_NOW
    assert len(log.read_text().splitlines()) == 3  # and no more once the mission is ending


def test_the_demo_does_not_ask_a_pilot_to_land(world, program, tmp_path):
    log = tmp_path / 'requests'
    demo = program(LEG, launched=[], change=LOSES_REQUESTS.format(log=str(log)))
    demo.start_mission()
    world.run(60.0, until=world.phase('HOLDING'))
    demo.kill('camera_frames')
    world.run(60.0, until=log.exists)
    world.px4.pilot_takes()
    world.px4.pilot_since = math.inf
    world.run(60.0, until=demo.ended)
    assert len(log.read_text().splitlines()) == 1
    assert world.phase('HANDED_OVER')() and world.px4.armed


def test_the_demo_ends_a_mission_that_is_about_to_arm(world, program):
    demo = program(LEG, launched=[])
    demo.start_mission()
    world.run(60.0, until=world.phase('PREPARING'))
    demo.kill('camera_frames')
    world.run(60.0, until=demo.ended)
    assert world.phase('IDLE')() and world.state.last_mission_code == ft.Code.LAND_NOW
    assert not world.px4.armed


@pytest.mark.parametrize('late', [True, False])
def test_the_demo_does_not_take_silence_for_the_ground(world, program, late):
    """Until the first state arrives, nobody knows whether the drone flies. If none comes, it does not wait for ever."""
    change = f"""
import time
real_hear, killed = demo._Ending._hear, []
real_after = demo._Ending.after_landing
def after_landing(self, *args):
    killed.append(time.monotonic())
    return real_after(self, *args)
def hear(self, state):
    if {late} and killed and time.monotonic() - killed[0] > 1.0:
        real_hear(self, state)
demo._Ending._hear, demo._Ending.after_landing = hear, after_landing
"""
    demo = program(LEG, launched=[], change=change)
    demo.start_mission()
    world.run(60.0, until=world.phase('HOLDING'))
    demo.kill('camera_frames')
    killed = time.monotonic()
    world.run(90.0, until=world.phase('LANDING'))
    world.run(90.0, until=demo.ended)
    assert time.monotonic() - killed < 30.0 and demo.process.returncode == 1
    assert not late or not world.px4.armed


def test_the_demo_does_not_wait_for_a_landing_without_end(world, program):
    world.quiet_after_start = None  # Launch with the shipped vehicle's startup settings.
    demo = program(LEG, launched=['landing_timeout_s:=2'])
    demo.start_mission()
    world.run(60.0, until=world.phase('MOVING'))
    demo.kill('flight_node', signal.SIGSTOP)
    demo.kill('mission_runner')
    killed = time.monotonic()
    world.run(90.0, until=lambda: time.monotonic() - killed > 1.5)
    assert not demo.ended()
    world.run(90.0, until=demo.ended)
    assert demo.process.returncode == 1


@pytest.mark.parametrize('name', ['mission_runner', 'camera_frames', 'flight_node'])
def test_the_demo_ends_at_once_on_the_ground(world, program, name):
    demo = program(LEG, launched=[])
    world.run(60.0, until=lambda: demo.client.server_is_ready() and world.state.ground == ready)
    demo.kill(name)
    killed = time.monotonic()
    world.run(60.0, until=demo.ended)
    assert time.monotonic() - killed < 5.0 and demo.process.returncode == 1


@pytest.mark.parametrize('name', [None, 'flight_node'])
def test_the_demo_ends_at_once_in_flight(world, program, name):
    """When somebody stops it, also while it waits for a landing, and when the flight node itself dies."""
    demo = program(LEG, launched=[])
    demo.start_mission()
    world.run(60.0, until=world.phase('MOVING'))
    if name:
        demo.kill(name)
    else:
        demo.kill('camera_frames')
        world.run(60.0, until=world.phase('LANDING'))
        demo.process.send_signal(signal.SIGINT)
    killed = time.monotonic()
    world.run(60.0, until=demo.ended)
    assert time.monotonic() - killed < 8.0 and world.px4.armed
    assert demo.process.returncode == (1 if name else 0)


def test_a_program_can_be_stopped_while_it_starts():
    with open(f'{get_package_share_directory("reference_missions")}/config/hover.yaml', encoding='utf-8') as file:
        mission = {'package': 'reference_missions', **load_unique(file)}
    for delay in range(10, 250, 15):
        process = subprocess.Popen(mission_runner(mission), stderr=subprocess.DEVNULL)
        try:
            time.sleep(delay / 1000)
            process.send_signal(signal.SIGINT)
            # At first the signal still has its normal effect.
            assert process.wait(timeout=5) in (0, -signal.SIGINT)
        finally:
            process.kill()


def test_a_frozen_program_loses_the_mission_and_says_so_afterwards(world, program):
    running = program(f'<Sequence>{BEGIN}{TAKEOFF}{HOVER}</Sequence>')
    running.start_mission()
    world.run(60.0, until=world.phase('HOLDING'))
    running.process.send_signal(signal.SIGSTOP)
    frozen = time.monotonic()
    try:
        # Longer than adapter_silence_s: it must not think that the adapter was silent.
        world.run(90.0, until=lambda: world.state.phase == world.state.PHASE_IDLE and time.monotonic() - frozen > 4.0)
    finally:
        running.process.send_signal(signal.SIGCONT)
    assert world.state.last_mission_code == ft.Code.MISSION_PROGRAM_DEAD
    assert '(code 308)' in running.ends(GoalStatus.STATUS_ABORTED)


def test_land_now_ends_a_mission_that_does_not_look(world, program):
    # Nothing in this tree waits for the adapter.
    running = program(
        f'<Sequence>{BEGIN}<Fallback><Sequence>{TAKEOFF}<Wait seconds="600"/></Sequence></Fallback></Sequence>'
    )
    running.start_mission()
    world.run(60.0, until=world.phase('HOVERING'))
    assert world.call(LandNow, reason='a visitor on the field').accepted
    message = running.ends(GoalStatus.STATUS_ABORTED)
    assert 'a visitor on the field' in message and '(code 306)' in message
    assert message.endswith('landed and disarmed confirmed')


# A program that starts can hold the flight node off the processor. At this world's usual speed, PX4 lands when it has
# heard nothing for a third of a real second. So a flight goes on as fast as real life when another program starts.
REAL_TIME = 1.0


def demo_land(world):
    """What tools/demo land runs in the core container: its exit code and its answer.

    ROS and the network library may print warnings around the answer.
    """
    script = edra_pytest.repo_root() / 'tools/land_now.py'
    fast, world.speed = world.speed, REAL_TIME
    process = subprocess.Popen([sys.executable, script], stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    try:
        world.run(60.0, until=lambda: process.poll() is not None)
        output = process.stdout.read()
        answers = [line for line in output.splitlines() if line.startswith(('land now ', 'No answer'))]
        assert len(answers) == 1, output
        return process.returncode, answers[0]
    finally:
        process.kill()
        world.speed = fast


def test_demo_land_works_while_the_mission_program_is_frozen(world, program):
    running = program(f'<Sequence>{BEGIN}{TAKEOFF}{HOVER}</Sequence>')
    running.start_mission()
    world.run(60.0, until=world.phase('HOLDING'))
    world.speed = 1.0  # the script has 5 s before the adapter lands because of the silence
    running.process.send_signal(signal.SIGSTOP)
    try:
        code, said = demo_land(world)
        assert code == 0 and said.startswith('land now accepted (code 0): '), said
        world.run(60.0, until=world.phase('IDLE'))
    finally:
        running.process.send_signal(signal.SIGCONT)
    assert world.state.last_mission_code == ft.Code.LAND_NOW
    running.ends(GoalStatus.STATUS_ABORTED)


def test_demo_land_says_that_no_mission_is_running(world, monkeypatch):
    monkeypatch.setenv('ROS_DOMAIN_ID', '172')
    world.start()
    world.run(60.0, until=world.phase('IDLE'))
    world.run(1.0)
    code, said = demo_land(world)
    assert (code, said) == (0, 'land now accepted (code 0): no mission is running, so there is nothing to land')


def test_demo_land_says_that_a_pilot_flies_or_that_nobody_answers(world, program):
    running = program(f'<Sequence>{BEGIN}{TAKEOFF}{HOVER}</Sequence>')
    running.start_mission()
    world.run(60.0, until=world.phase('HOLDING'))
    world.px4.pilot_takes()
    world.px4.pilot_since = math.inf  # and flies on, however long the script takes to start
    world.run(60.0, until=world.phase('HANDED_OVER'))
    code, said = demo_land(world)
    assert code == 1 and said.startswith('land now refused (code 107): '), said
    world.flight_node.stop(signal.SIGKILL)
    world.flight_node = None
    code, said = demo_land(world)
    assert code == 1 and 'the flight adapter is not running' in said, said


@pytest.mark.parametrize('comes_back', [False, True])
def test_a_flight_node_that_dies_ends_the_mission(world, program, comes_back):
    running = program(f'<Sequence>{BEGIN}{TAKEOFF}{HOVER}</Sequence>')
    running.start_mission()
    world.run(60.0, until=world.phase('HOLDING'))
    world.flight_node.stop(signal.SIGKILL)
    world.flight_node = None
    if comes_back:
        world.run(3.0)
        world.start()
    # Without the node, the program waits for recovery_timeout_s, on the computer's clock.
    message = running.ends(GoalStatus.STATUS_ABORTED)
    assert 'the flight adapter' in message
    assert message.endswith('landed and disarmed confirmed') is comes_back
    assert world.px4.landed and not world.px4.armed
    if comes_back:
        running.start_mission()  # the next one can fly
    else:
        # PX4 landed on its own. The runner has no way of knowing that.
        assert 'the flight adapter has gone silent' in message
        assert message.endswith('landing and disarming not confirmed; inspect /flight/state')


def test_a_pilot_takes_over_while_the_adapter_lands_for_a_dead_program(world, program):
    # No launch process to call LandNow. The adapter has to notice the loss of progress itself.
    running = program(f'<Sequence>{BEGIN}{TAKEOFF}{HOVER}</Sequence>')
    running.start_mission()
    world.run(60.0, until=world.phase('HOLDING'))
    mission = world.state.mission_id
    running.stop(signal.SIGKILL)
    world.run(7.0, until=world.phase('LANDING'))
    assert world.state.mission_ending and 'no progress' in world.state.detail
    world.run(1.0, until=lambda: world.px4.nav == ft.Nav.LAND and not world.px4.failsafe)
    assert world.px4.armed and not world.px4.landed

    # The pilot interrupts an already requested landing. Takeover wins over the earlier reason.
    world.px4.pilot_takes()
    world.run(2.0, until=world.phase('HANDED_OVER'))
    handed_over = world.px4.time
    world.run(20.0, until=world.phase('IDLE'))
    assert not world.sent(since=handed_over)
    assert (world.state.last_mission_id, world.state.last_mission_code) == (mission, ft.Code.PILOT_TOOK_OVER)
    assert world.px4.landed and not world.px4.armed


def test_a_short_gap_in_positions_does_not_move_the_route(world, program):
    # The final landing alone cannot distinguish this flight from one that skipped the turn.
    points = [(0, 0, 2), (2.5, 1.75, 2.5), (0, 0, 2)]
    legs = ''.join(go_to(*point, more='max_horizontal_speed="2.5"') for point in points[1:])
    running = program(f'<Sequence>{BEGIN}{TAKEOFF}{legs}{LAND}</Sequence>')
    remaining = points.copy()

    def visit():
        if remaining and math.dist(world.px4.place, remaining[0]) <= 0.4 and math.hypot(*world.px4.velocity) < 0.3:
            remaining.pop(0)

    world.on_step = visit
    running.start_mission()
    world.run(60.0, until=world.phase('MOVING'))
    world.silent.add(VehicleLocalPosition)
    world.px4.jump(sideways=(0.5, -0.5))
    world.run(0.15)  # below the 0.5 s loss limit
    world.silent.clear()
    running.ends(GoalStatus.STATUS_SUCCEEDED, seconds=40.0)
    assert not remaining, f'did not reach {remaining[0]} in order'
    assert world.px4.landed and not world.px4.armed


def _start_run_mission(scenario_path, *args):
    """Run tools/run_mission.py against a test scenario file, capturing stdout and stderr."""
    code = f"""
import sys
from pathlib import Path
sys.path.insert(0, {str(edra_pytest.repo_root() / 'tools')!r})
import run_mission
real_path = Path
run_mission.Path = lambda p: real_path({str(scenario_path)!r}) if p == '/run/reference/scenario.json' else real_path(p)
sys.argv = ['run_mission.py', *{list(args)!r}]
try:
    raise SystemExit(run_mission.main())
except (RuntimeError, TimeoutError) as error:
    print(str(error), file=sys.stderr)
    raise SystemExit(1)
"""
    return subprocess.Popen([sys.executable, '-c', code], stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)


def _write_scenario(tmp_path, mission):
    path = tmp_path / 'cli-scenario.json'
    path.write_text(json.dumps({'mission': mission, 'max_rtf': 1.0}))
    return path


def test_tree_typo_and_broken_ports_are_refused_before_arming(tmp_path, monkeypatch):
    (tmp_path / 'share/ament_index/resource_index/packages').mkdir(parents=True)
    (tmp_path / 'share/ament_index/resource_index/packages/bad_pkg').touch()
    trees = tmp_path / 'share/bad_pkg/trees'
    trees.mkdir(parents=True)
    monkeypatch.setenv('AMENT_PREFIX_PATH', str(tmp_path), prepend=':')
    mission = {'package': 'bad_pkg', 'tree': 'Bad', 'parameters': {'mission_timeout_s': 60.0}}
    cases = [
        ('<Takeof height="2"/>', 'node Takeof is in no package'),
        ('<Takeoff hieght="2"/>', 'hieght'),
        ('<Hold/>', 'Hold needs either a positive duration or until_replaced'),
        ('<Hold duration="5" until_replaced="true"/>', 'Hold cannot use both duration and until_replaced'),
        ('<GoTo x="1" y="0" z="2" frame="enu"/>', "unknown frame 'enu'"),
        ('<GoTo x="1" y="0" z="2" frame="mission" heading_mode="north"/>', "unknown heading_mode 'north'"),
        ('<GoTo x="1" y="0" z="2" frame="mission" heading="1.0"/>', 'does not use heading'),
        ('<BeginMission min_height="1"/>', 'both min_height and max_height'),
    ]
    for body, expected in cases:
        (trees / 'bad.xml').write_text(f'<root BTCPP_format="4"><BehaviorTree ID="Bad">{body}</BehaviorTree></root>\n')
        cmd = mission_runner(mission)
        result = subprocess.run([cmd[0], '--check', *cmd[1:]], capture_output=True, text=True, check=False)
        assert result.returncode == 1, body
        assert expected in result.stderr, (body, result.stderr)


@pytest.mark.parametrize(
    ('body', 'expected_in_err', 'never_armed'),
    [
        (
            f'<Sequence>{BEGIN}{TAKEOFF}<GoTo action_name="flight/typo" frame="mission" x="1" y="0" z="2"/>{LAND}</Sequence>',
            ('missing server before takeoff', 'flight/typo', 'the mission had not begun'),
            True,
        ),
        (
            f'<Sequence>{BEGIN}{TAKEOFF}{go_to(60, 0, 2)}{LAND}</Sequence>',
            ('max_radius is 50 m', '(code 105)'),
            False,
        ),
        (
            f'<Sequence>{BEGIN}{TAKEOFF}<TargetVisible topic_name="/detections"/>{LAND}</Sequence>',
            ('the tree failed; last condition not met:', 'TargetVisible', 'no detections arrived on /detections'),
            False,
        ),
        (
            f'<Sequence>{BEGIN}{TAKEOFF}<TimeLimit seconds="1">{HOVER}</TimeLimit>{LAND}</Sequence>',
            ('TimeLimit timed out after 1 s',),
            False,
        ),
    ],
)
def test_cli_prints_real_cause_for_mission_failures(world, program, tmp_path, body, expected_in_err, never_armed):
    program(body)
    mission = {
        'package': 'test_trees',
        'tree': 'Test',
        'parameters': {'mission_timeout_s': 30.0, 'recovery_timeout_s': 15.0},
    }
    scen = _write_scenario(tmp_path, mission)
    armed_ever = []
    world.on_step = lambda: world.px4.armed and armed_ever.append(True)
    world.run(60.0, until=lambda: world.state and world.state.ground == ready)
    world.speed = REAL_TIME
    cli = _start_run_mission(scen)
    try:
        world.run(60.0, until=lambda: cli.poll() is not None)
        out, err = cli.communicate(timeout=5)
    finally:
        if cli.poll() is None:
            cli.kill()
            cli.wait()
    assert cli.returncode == 1
    assert out == ''
    assert re.match(r'^Mission failed \(run-[0-9a-f-]{36}\): ', err), err
    for snippet in expected_in_err:
        assert snippet in err, err
    if never_armed:
        assert not armed_ever
        assert 'restart' not in err.lower()


def test_cli_prints_pilot_takeover_and_cancel_in_plain_words(world, program, tmp_path):
    program(f'<Sequence>{BEGIN}{TAKEOFF}{HOVER}</Sequence>')
    mission = {
        'package': 'test_trees',
        'tree': 'Test',
        'parameters': {'mission_timeout_s': 60.0, 'recovery_timeout_s': 15.0},
    }
    scen = _write_scenario(tmp_path, mission)
    world.run(60.0, until=lambda: world.state and world.state.ground == ready)

    world.speed = REAL_TIME
    # 1. Pilot takeover
    cli = _start_run_mission(scen)
    try:
        world.run(60.0, until=world.phase('HOLDING'))
        world.px4.pilot_takes()
        world.run(60.0, until=lambda: cli.poll() is not None)
        out, err = cli.communicate(timeout=5)
    finally:
        if cli.poll() is None:
            cli.kill()
            cli.wait()
    assert cli.returncode == 1
    assert 'a pilot took over' in err and '(code 300)' in err, (out, err)

    # 2. Cancel via CLI --cancel
    world.run(60.0, until=lambda: world.state.ground == ready)
    cli = _start_run_mission(scen)
    try:
        world.run(60.0, until=world.phase('HOLDING'))
        canceller = _start_run_mission(scen, '--cancel')
        world.run(30.0, until=lambda: canceller.poll() is not None)
        c_out, c_err = canceller.communicate(timeout=5)
        assert canceller.returncode == 0, (c_out, c_err)
        assert 'mission cancel accepted' in c_out and '(code 0)' in c_out
        world.run(60.0, until=lambda: cli.poll() is not None)
        out, err = cli.communicate(timeout=5)
    finally:
        if cli.poll() is None:
            cli.kill()
            cli.wait()
    assert cli.returncode == 1
    assert 'mission cancelled' in out and 'landed and disarmed confirmed' in out, (out, err)


def test_cli_ends_quickly_with_reason_when_mission_runner_is_killed_in_flight(world, program, tmp_path):
    demo = program(f'<Sequence>{BEGIN}{TAKEOFF}{HOVER}</Sequence>', launched=[])
    world.run(60.0, until=lambda: world.state and world.state.ground == ready)
    world.speed = REAL_TIME
    cli = _start_run_mission(tmp_path / 'scenario.json')
    try:
        world.run(60.0, until=world.phase('HOLDING'))
        killed_at = time.monotonic()
        demo.kill('mission_runner')
        world.run(30.0, until=lambda: cli.poll() is not None)
        elapsed = time.monotonic() - killed_at
        out, err = cli.communicate(timeout=5)
    finally:
        if cli.poll() is None:
            cli.kill()
            cli.wait()
    assert cli.returncode == 1
    assert elapsed < 10.0, f'CLI took too long after kill: {elapsed:.1f}s'
    assert 'mission_runner has exited' in err, (out, err)
    assert 'unresolved mission execution' not in err
    world.run(90.0, until=demo.ended)
    assert demo.process.returncode == 1


def test_loader_port_checks_match_flight_core(tmp_path, monkeypatch):
    """Keep static port validation in mission_loader.cpp in step with FlightCore's request checks."""
    from px4_flight_adapter import flight_core as fc, flight_types as ft

    def core_accepts(kind, **kwargs):
        core = fc.FlightCore()
        core.flight = fc.Ours(0.0, 0, 0)
        core.now = 10.0
        core.real = 10.0
        core.real_when_moved = 10.0
        core.battery = ft.Battery(10.0, ft.BatteryLevel.OK, 0.8)
        core.position = ft.Position(
            10.0, (0.0, 0.0, 2.0), (0.0, 0.0, 0.0), 0.0, True, True, False, 0, (0.0, 0.0), 0, 0.0, 0
        )
        core.status = ft.Status(10.0, True, fc.Nav.OFFBOARD, fc.Nav.OFFBOARD, False, False, True, 0, 0, 0, 0, 0)
        core.landed = ft.Landed(10.0, False)
        limits = ft.Limits(
            core.numbers.max_horizontal_speed,
            core.numbers.max_climb_speed,
            core.numbers.max_descent_speed,
            core.numbers.max_yaw_rate,
            core.numbers.max_radius,
            True,
            core.numbers.min_height,
            core.numbers.max_height,
        )
        core.mission = fc.Mission('m1', limits, (0.0, 0.0, 0.0), 0.0, 10.0)
        try:
            if kind == 'begin':
                core.mission = None
                core.flight = fc.Nobody()
                core.state = fc.Idle()
                core.status = ft.Status(10.0, False, fc.Nav.LAND, fc.Nav.LAND, False, False, True, 0, 0, 0, 0, 0)
                core.landed = ft.Landed(10.0, True)
                core._begin(ft.BeginMission('m2', ft.Limits(**kwargs)))
            elif kind == 'takeoff':
                core.state = fc.Waiting()
                core.status = ft.Status(10.0, False, fc.Nav.LAND, fc.Nav.LAND, False, False, True, 0, 0, 0, 0, 0)
                core.landed = ft.Landed(10.0, True)
                core.position = ft.Position(
                    10.0, (0.0, 0.0, 0.0), (0.0, 0.0, 0.0), 0.0, True, True, False, 0, (0.0, 0.0), 0, 0.0, 0
                )
                core._plan_takeoff(ft.Takeoff('m1', 1, **kwargs))
            elif kind == 'goto':
                core.state = fc.Hovering(fc.Stop((0.0, 0.0, 2.0), 0.0), 10.0)
                core._plan_goto(ft.GoTo('m1', 1, **kwargs))
            elif kind == 'hold':
                core.state = fc.Hovering(fc.Stop((0.0, 0.0, 2.0), 0.0), 10.0)
                core._plan_hold(ft.Hold('m1', 1, **kwargs))
            return True
        except fc.Refused as refused:
            return refused.code not in (fc.Code.INVALID_REQUEST, fc.Code.UNKNOWN_FRAME)

    pkg = tmp_path / 'share/parity_trees'
    trees = pkg / 'trees'
    trees.mkdir(parents=True)
    (tmp_path / 'share/ament_index/resource_index/packages').mkdir(parents=True)
    (tmp_path / 'share/ament_index/resource_index/packages/parity_trees').write_text('')
    monkeypatch.setenv('AMENT_PREFIX_PATH', f'{tmp_path}:{os.environ.get("AMENT_PREFIX_PATH", "")}')
    mission = {'package': 'parity_trees', 'tree': 'Parity', 'parameters': {'mission_timeout_s': 60.0}}

    def loader_accepts(xml_body):
        (trees / 'p.xml').write_text(
            f'<root BTCPP_format="4"><BehaviorTree ID="Parity">{xml_body}</BehaviorTree></root>\n'
        )
        cmd = mission_runner(mission)
        return (
            subprocess.run([cmd[0], '--check', *cmd[1:]], capture_output=True, text=True, check=False).returncode == 0
        )

    pt = ft.Point('mission', 1.0, 0.0, 2.0)
    cases = [
        ('hold-valid-dur', '<Hold duration="3"/>', ('hold', {'duration': 3.0, 'until_replaced': False})),
        ('hold-valid-until', '<Hold until_replaced="true"/>', ('hold', {'duration': 0.0, 'until_replaced': True})),
        ('hold-neither', '<Hold/>', ('hold', {'duration': 0.0, 'until_replaced': False})),
        (
            'hold-both',
            '<Hold duration="3" until_replaced="true"/>',
            ('hold', {'duration': 3.0, 'until_replaced': True}),
        ),
        ('hold-neg', '<Hold duration="-1"/>', ('hold', {'duration': -1.0, 'until_replaced': False})),
        (
            'takeoff-valid',
            '<Takeoff height="2"/>',
            ('takeoff', {'height': 2.0, 'max_climb_speed': 0.0, 'timeout': 0.0}),
        ),
        (
            'takeoff-neg-h',
            '<Takeoff height="-2"/>',
            ('takeoff', {'height': -2.0, 'max_climb_speed': 0.0, 'timeout': 0.0}),
        ),
        (
            'takeoff-zero-h',
            '<Takeoff height="0"/>',
            ('takeoff', {'height': 0.0, 'max_climb_speed': 0.0, 'timeout': 0.0}),
        ),
        (
            'takeoff-neg-spd',
            '<Takeoff height="2" max_climb_speed="-1"/>',
            ('takeoff', {'height': 2.0, 'max_climb_speed': -1.0, 'timeout': 0.0}),
        ),
        (
            'takeoff-neg-to',
            '<Takeoff height="2" timeout="-1"/>',
            ('takeoff', {'height': 2.0, 'max_climb_speed': 0.0, 'timeout': -1.0}),
        ),
        ('goto-valid', '<GoTo x="1" y="0" z="2" frame="mission"/>', ('goto', {'target': pt})),
        (
            'goto-bad-frame',
            '<GoTo x="1" y="0" z="2" frame="enu"/>',
            ('goto', {'target': ft.Point('enu', 1.0, 0.0, 2.0)}),
        ),
        (
            'goto-bad-mode',
            '<GoTo x="1" y="0" z="2" frame="mission" heading_mode="north"/>',
            ('goto', {'target': pt, 'heading_mode': 99}),
        ),
        (
            'goto-neg-hspd',
            '<GoTo x="1" y="0" z="2" frame="mission" max_horizontal_speed="-1"/>',
            ('goto', {'target': pt, 'max_horizontal_speed': -1.0}),
        ),
        (
            'goto-neg-vspd',
            '<GoTo x="1" y="0" z="2" frame="mission" max_vertical_speed="-1"/>',
            ('goto', {'target': pt, 'max_vertical_speed': -1.0}),
        ),
        (
            'goto-neg-yaw',
            '<GoTo x="1" y="0" z="2" frame="mission" max_yaw_rate="-1"/>',
            ('goto', {'target': pt, 'max_yaw_rate': -1.0}),
        ),
        (
            'goto-neg-tol',
            '<GoTo x="1" y="0" z="2" frame="mission" tolerance="-0.1"/>',
            ('goto', {'target': pt, 'tolerance': -0.1}),
        ),
        (
            'goto-neg-settle',
            '<GoTo x="1" y="0" z="2" frame="mission" settle_time="-0.1"/>',
            ('goto', {'target': pt, 'settle_time': -0.1}),
        ),
        (
            'goto-neg-to',
            '<GoTo x="1" y="0" z="2" frame="mission" timeout="-1"/>',
            ('goto', {'target': pt, 'timeout': -1.0}),
        ),
        (
            'begin-valid',
            '<BeginMission min_height="1" max_height="5"/>',
            ('begin', {'set_heights': True, 'min_height': 1.0, 'max_height': 5.0}),
        ),
        (
            'begin-swapped',
            '<BeginMission min_height="5" max_height="1"/>',
            ('begin', {'set_heights': True, 'min_height': 5.0, 'max_height': 1.0}),
        ),
        ('begin-neg-rad', '<BeginMission max_radius="-5"/>', ('begin', {'max_radius': -5.0})),
        ('begin-neg-spd', '<BeginMission max_horizontal_speed="-1"/>', ('begin', {'max_horizontal_speed': -1.0})),
    ]
    for label, xml_body, (kind, kwargs) in cases:
        assert loader_accepts(xml_body) == core_accepts(kind, **kwargs), f'mismatch on {label}'
