"""The mission program and the flight node, each as a program of its own, flying PX4."""

import importlib.util
import json
import math
import re
import signal
import subprocess
import sys
import time

import pytest
from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from btcpp_ros2_interfaces.action import ExecuteTree
from flight_client import stop
from flight_interfaces.msg import MissionProgress, MissionState, VehicleState
from flight_interfaces.srv import LandNow
from px4_msgs.msg import VehicleStatus
from rclpy.action import ActionClient

import edra_pytest
import scenario as scenarios
from node_tools.qos import MISSION_STATE_QOS
from px4_flight_adapter import flight_types as ft
from run_mission import IDLE_MISSION_STATES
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
HOLD = f'<Sequence>{BEGIN}{TAKEOFF}{HOVER}</Sequence>'
LAND = '<Land/>'


def go_to(x, y, z, frame='mission', more=''):
    return f'<GoTo frame="{frame}" x="{x}" y="{y}" z="{z}" {more}/>'


def launch_parameters(mission, vehicle):
    """What demo.launch.py makes of a mission, on the simulator's clock."""
    path = get_package_share_directory('reference_missions') + '/launch/demo.launch.py'
    spec = importlib.util.spec_from_file_location('demo_launch', path)
    launch = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(launch)
    params = launch._executor_parameters(mission) | launch.mission_parameters(vehicle)
    return launch._write_executor_params_file(params)


def mission_runner(mission, vehicle=None):
    vehicle = vehicle or scenarios.load_vehicle('x500')
    program = get_package_prefix('mission_executor') + '/lib/mission_executor/mission_runner'
    return [program, '--ros-args', '--params-file', launch_parameters(mission, vehicle)]


class Program:
    """mission_runner, as the demo starts it."""

    def __init__(self, world, mission, command=None):
        self.world, self.tree = world, mission['tree']
        self.process = subprocess.Popen(command or mission_runner(mission))
        self.client = ActionClient(world.node, ExecuteTree, '/mission/execute')
        self.reports = []
        world.node.create_subscription(MissionState, '/mission/state', self.reports.append, MISSION_STATE_QOS)

    def start_mission(self, phase=None):
        world = self.world

        def ready_to_ask():
            return (
                self.reports
                and self.reports[-1].state in IDLE_MISSION_STATES
                and self.client.server_is_ready()
                and world.state.ground == ready
            )

        world.run(60, until=ready_to_ask)
        handle = world.answer(self.client.send_goal_async(ExecuteTree.Goal(target_tree=self.tree)), 30.0)
        assert handle.accepted
        self.result = handle.get_result_async()
        if phase:
            world.run(60, until=world.phase(phase))

    def ends(self, status, seconds=120.0):
        answer = self.world.answer(self.result, seconds)
        assert answer.status == status, answer
        # rclpy hands over an action's result before a message that arrived earlier. So take that in as well.
        self.world.run(0.3)
        return answer.result.return_message

    def stop(self, how=signal.SIGINT):
        stop(self.process, how)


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
        scenario, launch = folder / 'scenario.json', folder / 'test.launch.py'
        vehicle = scenarios.load_vehicle('x500') | {'cameras': {'camera': CAMERA}} | vehicle
        if world.quiet_after_start is not None:
            vehicle['flight'] = vehicle['flight'] | {'quiet_after_start_s': world.quiet_after_start}
        scenario.write_text(json.dumps({'mission': mission, 'vehicle': vehicle, 'perception': {'kind': 'none'}}))
        real = get_package_share_directory('reference_missions') + '/launch/demo.launch.py'
        launch.write_text(DEMO.format(launch=real, scenario=str(scenario), change=change))
        super().__init__(world, mission, ['ros2', 'launch', str(launch), *arguments])
        # The launch may also stop everything before a first message arrives.
        world.run(60.0, until=lambda: world.states or self.ended())

    def kill(self, name, how=signal.SIGKILL):
        subprocess.run(['pkill', f'-{how:d}', '-P', str(self.process.pid), '-f', f'/{name} '], check=True)

    def ended(self):
        return self.process.poll() is not None


ready = VehicleState.GROUND_CAN_BE_PREPARED


@pytest.fixture
def tree(tmp_path, monkeypatch):
    packages = tmp_path / 'share/ament_index/resource_index/packages'
    packages.mkdir(parents=True)
    (packages / 'test_trees').touch()
    trees = tmp_path / 'share/test_trees/trees'
    trees.mkdir(parents=True)
    monkeypatch.setenv('AMENT_PREFIX_PATH', str(tmp_path), prepend=':')

    def write(body, timeout=300.0):
        (trees / 'test.xml').write_text(f'<root BTCPP_format="4"><BehaviorTree ID="Test">{body}</BehaviorTree></root>')
        limits = {'mission_timeout_s': timeout, 'recovery_timeout_s': 15.0}
        return {'package': 'test_trees', 'tree': 'Test', 'parameters': limits}

    return write


@pytest.fixture
def check_tree(tree):
    def check(body, vehicle=None):
        program, *args = mission_runner(tree(body), vehicle)
        return subprocess.run([program, '--check', *args], capture_output=True, text=True, timeout=30)

    return check


@pytest.fixture
def program(world, tree, tmp_path):
    """Start both programs with a mission dictionary or the inside of a tree."""
    programs = []

    def start(mission, launched=None, change='', timeout=300.0, node=(), **vehicle):
        if isinstance(mission, str):
            mission = tree(mission, timeout)
        if launched is not None:  # the arguments of the launch file, which starts the flight node as well
            programs.append(Demo(world, mission, vehicle, tmp_path, *launched, change=change))
            return programs[-1]
        (tmp_path / 'scenario.json').write_text(json.dumps({'mission': mission, 'max_rtf': 3.0}))
        world.start(*node)
        programs.append(Program(world, mission))
        return programs[-1]

    yield start
    for item in programs:
        item.stop()


@pytest.mark.flight
def test_tree_ticks_in_flight_time(world, program):
    running = program(HOLD)
    ticks = []
    world.node.create_subscription(MissionProgress, 'flight/mission_progress', ticks.append, 100)
    running.start_mission('HOLDING')
    ticks.clear()
    world.run(3.0)
    assert 45 <= len(ticks) <= 70
    assert world.call(LandNow, reason='end of test').accepted
    running.ends(GoalStatus.STATUS_ABORTED)


@pytest.mark.parametrize('name', MISSIONS)
@pytest.mark.flight
def test_shipped_missions_fly(world, program, name):
    package, heading = MISSIONS[name]
    with open(f'{get_package_share_directory(package)}/config/{name}.yaml', encoding='utf-8') as file:
        mission = {'package': package, **load_unique(file)}
    mission['parameters']['hold_s'] = 1.0
    running = program(mission)
    begins_facing = world.heading
    running.start_mission()
    headings = []
    world.on_step = lambda: world.phase('HOLDING')() and headings.append(math.degrees(world.heading))
    message = running.ends(GoalStatus.STATUS_SUCCEEDED)
    mission_id, _, detail = message.partition(' ')
    assert detail == 'landed and disarmed confirmed'
    assert (world.state.last_mission_id, world.state.last_mission_code) == (mission_id, 0)
    assert world.landed and not world.armed
    # Two of them look at something in the north. The others keep the heading they had on the ground.
    expected = math.degrees(begins_facing) if heading is None else heading
    assert headings and all(abs(math.remainder(value - expected, 360)) < 6 for value in headings)


@pytest.mark.flight
def test_a_tree_reacts_to_a_refusal_and_flies_relative_to_itself(world, program):
    leg = go_to(0.5, 0, 0, 'body_level', 'code="{code}"')
    running = program(
        f'<Sequence>{BEGIN}{TAKEOFF}'
        f'<Fallback>{go_to(60, 0, 2, more="""code="{code}" """)}<ScriptCondition code="code == 105"/></Fallback>'
        f'{leg * 6}{LAND}</Sequence>'
    )
    start = tuple(world.place)
    running.start_mission()
    running.ends(GoalStatus.STATUS_SUCCEEDED)
    assert math.dist(world.place[:2], start[:2]) == pytest.approx(3.0, abs=0.5)


@pytest.mark.flight
def test_a_low_drone_climbs_before_it_travels_but_never_from_the_ground(world, program):
    on_the_ground = go_to(0, 0, 2, more='code="{code}"')
    running = program(
        f'<Sequence>{BEGIN}<Takeoff height="1"/>{go_to(0, 0, 0.6)}{go_to(4, 0, 2)}{LAND}'
        f'<Fallback>{on_the_ground}<ScriptCondition code="code == 103"/></Fallback></Sequence>'  # WRONG_PHASE
    )
    start, way = tuple(world.place), []
    world.on_step = lambda: way.append((world.place[0] - start[0], world.place[2] - start[2]))
    running.start_mission()
    running.ends(GoalStatus.STATUS_SUCCEEDED)
    assert min(up for east, up in way if 0.3 < east < 3) > 1.0
    assert abs(way[-1][0] - 4) < 0.5
    assert world.landed and not world.armed


@pytest.mark.flight
def test_a_goal_that_the_tree_gives_up_makes_room_for_the_next(world, program):
    # The time limit cancels the first goal in full flight. The second one is accepted while the drone still brakes.
    running = program(
        f'<Sequence>{BEGIN}{TAKEOFF}<ForceSuccess><TimeLimit seconds="3">{go_to(20, 0, 2)}</TimeLimit></ForceSuccess>'
        f'{go_to(0, 3, 2)}{LAND}</Sequence>'
    )
    start, farthest = tuple(world.place), []
    world.on_step = lambda: farthest.append(world.place[0] - start[0])
    running.start_mission()
    running.ends(GoalStatus.STATUS_SUCCEEDED)
    assert 1.0 < max(farthest) < 15.0
    assert math.dist(world.place[:2], (start[0], start[1] + 3.0)) < 0.5


@pytest.mark.parametrize('how', [signal.SIGINT, signal.SIGTERM])
@pytest.mark.flight
def test_a_program_that_is_asked_to_stop_ends_its_mission_first(world, program, how):
    running = program(HOLD)
    running.start_mission('HOLDING')
    running.process.send_signal(how)
    # At once, and not only after the 5 s without a sign of life.
    world.run(4.0, until=world.phase('LANDING'))
    assert 'the mission program was stopped' in world.state.detail
    world.run(60.0, until=world.phase('IDLE'))
    assert world.state.last_mission_code == ft.Code.MISSION_ENDED
    assert running.process.wait(timeout=10) == 0


@pytest.mark.flight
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
    start, speeds = tuple(world.place), []
    world.on_step = lambda: speeds.append(math.hypot(*world.velocity[:2]))
    demo.start_mission()
    demo.ends(GoalStatus.STATUS_SUCCEEDED)
    assert math.dist(world.place[:2], (start[0] + 4.0, start[1])) < 0.6
    assert 0.7 < max(speeds) < 1.3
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
@pytest.mark.flight
def test_the_flight_node_lands_when_another_program_of_the_demo_dies(world, program, name):
    demo = program(LEG, launched=[])
    demo.start_mission()
    start, failsafes = world.place[0], []
    world.on_step = lambda: failsafes.append(world.failsafe)
    world.run(60.0, until=lambda: world.place[0] - start > 5.0)
    demo.kill(name)
    world.run(90.0, until=demo.ended)
    assert not world.armed and not any(failsafes)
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


@pytest.mark.flight
def test_the_demo_asks_for_the_landing_until_it_begins(world, program, tmp_path):
    log = tmp_path / 'requests'
    demo = program(LEG, launched=['landing_timeout_s:=30'], change=LOSES_REQUESTS.format(log=str(log)))
    demo.start_mission('HOLDING')
    demo.kill('camera_frames')
    world.run(90.0, until=demo.ended)
    assert not world.armed and world.state.last_mission_code == ft.Code.LAND_NOW
    assert len(log.read_text().splitlines()) == 3


@pytest.mark.flight
def test_the_demo_does_not_ask_a_pilot_to_land(world, program, tmp_path):
    log = tmp_path / 'requests'
    demo = program(LEG, launched=[], change=LOSES_REQUESTS.format(log=str(log)))
    demo.start_mission('HOLDING')
    demo.kill('camera_frames')
    world.run(60.0, until=log.exists)
    world.pilot_takes()
    world.run(60.0, until=demo.ended)
    assert len(log.read_text().splitlines()) == 1
    assert world.phase('HANDED_OVER')() and world.armed


@pytest.mark.flight
def test_the_demo_ends_a_mission_that_is_about_to_arm(world, program):
    demo = program(LEG, launched=[])
    demo.start_mission('PREPARING')
    demo.kill('camera_frames')
    world.run(60.0, until=demo.ended)
    assert world.phase('IDLE')() and world.state.last_mission_code == ft.Code.LAND_NOW
    assert not world.armed


@pytest.mark.parametrize('late', [True, False])
@pytest.mark.flight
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
    demo.start_mission('HOLDING')
    demo.kill('camera_frames')
    killed = time.monotonic()
    world.run(90.0, until=world.phase('LANDING'))
    world.run(90.0, until=demo.ended)
    assert time.monotonic() - killed < 30.0 and demo.process.returncode == 1
    assert not late or not world.armed


@pytest.mark.flight
def test_the_demo_does_not_wait_for_a_landing_without_end(world, program):
    world.quiet_after_start = None  # Launch with the shipped vehicle's startup settings.
    demo = program(LEG, launched=['landing_timeout_s:=2'])
    demo.start_mission('MOVING')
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
@pytest.mark.flight
def test_the_demo_ends_at_once_in_flight(world, program, name):
    """When somebody stops it, also while it waits for a landing, and when the flight node itself dies."""
    # So high that the landing takes longer than the end of the programs may.
    demo = program(f'<Sequence>{BEGIN}<Takeoff height="12"/>{go_to(20, 0, 12)}{HOVER}</Sequence>', launched=[])
    demo.start_mission('MOVING')
    if name:
        demo.kill(name)
    else:
        demo.kill('camera_frames')
        world.run(60.0, until=world.phase('LANDING'))
        demo.process.send_signal(signal.SIGINT)
    killed = time.monotonic()
    world.run(60.0, until=demo.ended)
    assert time.monotonic() - killed < 8.0 and world.armed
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


@pytest.mark.flight
def test_a_frozen_program_loses_the_mission_and_says_so_afterwards(world, program):
    running = program(HOLD)
    running.start_mission('HOLDING')
    running.process.send_signal(signal.SIGSTOP)
    frozen = time.monotonic()
    try:
        # Longer than adapter_silence_s: it must not think that the adapter was silent.
        world.run(90.0, until=lambda: world.state.phase == world.state.PHASE_IDLE and time.monotonic() - frozen > 4.0)
    finally:
        running.process.send_signal(signal.SIGCONT)
    assert world.state.last_mission_code == ft.Code.MISSION_PROGRAM_DEAD
    assert '(code 308)' in running.ends(GoalStatus.STATUS_ABORTED)


@pytest.mark.flight
def test_land_now_ends_a_mission_that_does_not_look(world, program):
    # Nothing in this tree waits for the adapter.
    running = program(
        f'<Sequence>{BEGIN}<Fallback><Sequence>{TAKEOFF}<Wait seconds="600"/></Sequence></Fallback></Sequence>'
    )
    running.start_mission('HOVERING')
    assert world.call(LandNow, reason='a visitor on the field').accepted
    message = running.ends(GoalStatus.STATUS_ABORTED)
    assert 'a visitor on the field' in message and '(code 306)' in message
    assert message.endswith('landed and disarmed confirmed')


@pytest.mark.flight
def test_a_pilot_who_chooses_a_mode_on_the_ground_ends_the_mission(world, program):
    world.pilot_takes()  # before the mission, so it ends nothing: a switch that already stands there
    running = program(f'<Sequence>{BEGIN}{(TAKEOFF + LAND) * 2}<Wait seconds="600"/></Sequence>')
    running.start_mission('HOVERING')
    world.run(120, until=lambda: world.state.last_sequence == 4 and world.phase('WAITING')())
    world.run(3.0)
    assert world.phase('WAITING')() and world.nav == VehicleStatus.NAVIGATION_STATE_OFFBOARD
    world.pilot_takes()
    message = running.ends(GoalStatus.STATUS_ABORTED)
    assert '(code 300)' in message and world.state.last_mission_code == ft.Code.PILOT_TOOK_OVER
    assert not world.armed


def demo_land(world):
    """What tools/demo land runs in the core container: its exit code and its answer.

    ROS and the network library may print warnings around the answer.
    """
    script = edra_pytest.repo_root() / 'tools/land_now.py'
    process = subprocess.Popen([sys.executable, script], stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    try:
        world.run(60.0, until=lambda: process.poll() is not None)
        output = process.stdout.read()
        answers = [line for line in output.splitlines() if line.startswith(('land now ', 'No answer'))]
        assert len(answers) == 1, output
        return process.returncode, answers[0]
    finally:
        process.kill()


@pytest.mark.flight
def test_demo_land_works_while_the_mission_program_is_frozen(world, program):
    # Time for a new program to start before the node lands by itself: other tests look at that.
    running = program(HOLD, node=['mission_dead_after:=20.0'])
    running.start_mission('HOLDING')
    running.process.send_signal(signal.SIGSTOP)
    try:
        code, said = demo_land(world)
        assert code == 0 and said.startswith('land now accepted (code 0): '), said
        world.run(60.0, until=world.phase('IDLE'))
    finally:
        running.process.send_signal(signal.SIGCONT)
    assert world.state.last_mission_code == ft.Code.LAND_NOW
    running.ends(GoalStatus.STATUS_ABORTED)


def test_demo_land_says_that_no_mission_is_running(world):
    world.start()
    world.run(60.0, until=world.phase('IDLE'))
    world.run(1.0)
    code, said = demo_land(world)
    assert (code, said) == (0, 'land now accepted (code 0): no mission is running, so there is nothing to land')


@pytest.mark.flight
def test_demo_land_says_that_a_pilot_flies_or_that_nobody_answers(world, program):
    running = program(HOLD)
    running.start_mission('HOLDING')
    world.pilot_takes()
    world.run(60.0, until=world.phase('HANDED_OVER'))
    code, said = demo_land(world)
    assert code == 1 and said.startswith('land now refused (code 107): '), said
    world.stop(signal.SIGKILL)
    code, said = demo_land(world)
    assert code == 1 and 'the flight adapter is not running' in said, said


@pytest.mark.parametrize('comes_back', [False, True])
@pytest.mark.flight
def test_a_flight_node_that_dies_ends_the_mission(world, program, comes_back):
    running = program(HOLD)
    running.start_mission('HOLDING')
    world.stop(signal.SIGKILL)
    if comes_back:
        world.run(3.0)
        world.start()
    # Without the node, the program waits for recovery_timeout_s in flight time.
    message = running.ends(GoalStatus.STATUS_ABORTED)
    assert 'the flight adapter' in message
    assert message.endswith('landed and disarmed confirmed') is comes_back
    assert world.landed and not world.armed
    if comes_back:
        running.start_mission('HOLDING')  # the next one can fly
    else:
        # PX4 landed on its own. The runner has no way of knowing that.
        assert 'the flight adapter has gone silent' in message
        assert message.endswith('landing and disarming not confirmed; inspect /flight/state')


@pytest.mark.flight
def test_a_pilot_takes_over_while_the_adapter_lands_for_a_dead_program(world, program):
    # No launch process to call LandNow. The adapter has to notice the loss of progress itself.
    running = program(HOLD)
    running.start_mission('HOLDING')
    mission = world.state.mission_id
    running.stop(signal.SIGKILL)
    world.run(7.0, until=world.phase('LANDING'))
    assert world.state.mission_ending and 'no progress' in world.state.detail
    world.run(4.0, until=lambda: world.nav == ft.Nav.LAND and not world.failsafe)
    assert world.armed and not world.landed

    # The pilot interrupts an already requested landing. Takeover wins over the earlier reason.
    world.pilot_takes()
    world.run(2.0, until=world.phase('HANDED_OVER'))
    handed_over = world.time
    world.land()
    world.run(20.0, until=world.phase('IDLE'))
    assert not world.sent(since=handed_over)
    assert (world.state.last_mission_id, world.state.last_mission_code) == (mission, ft.Code.PILOT_TOOK_OVER)
    assert world.landed and not world.armed


@pytest.mark.flight
def test_a_short_gap_in_positions_does_not_move_the_route(world, program):
    # The final landing alone cannot distinguish this flight from one that skipped the turn.
    world.filter_position()
    points = [(0, 0, 2), (2.5, 1.75, 2.5), (0, 0, 2)]
    legs = ''.join(go_to(*point, more='max_horizontal_speed="2.5"') for point in points[1:])
    running = program(f'<Sequence>{BEGIN}{TAKEOFF}{legs}{LAND}</Sequence>')
    remaining = points.copy()

    def visit():
        if remaining and math.dist(world.place, remaining[0]) <= 0.4 and math.hypot(*world.velocity) < 0.3:
            remaining.pop(0)

    world.on_step = visit
    running.start_mission('MOVING')
    world.drop_until = world.time + 0.15
    world.jump = (0.5, -0.5)
    running.ends(GoalStatus.STATUS_SUCCEEDED, seconds=60.0)
    assert world.jump_at is not None and world.state.estimate_epoch > 0
    assert world.delayed is None
    assert not remaining, f'did not reach {remaining[0]} in order'
    assert world.landed and not world.armed


def run_cli(world, scenario_path, on_hold=None, *args):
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
    world.run(60, until=lambda: world.state and (args or world.state.ground == ready))
    cli = subprocess.Popen([sys.executable, '-c', code], stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
    try:
        if on_hold:
            world.run(60, until=world.phase('HOLDING'))
            on_hold()
        world.run(60, until=lambda: cli.poll() is not None)
        out, err = cli.communicate(timeout=5)
        assert cli.returncode == (0 if args else 1), (out, err)
        return out, err
    finally:
        if cli.poll() is None:
            cli.kill()
            cli.wait()


def test_tree_typo_and_broken_ports_are_refused_before_arming(check_tree):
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
        result = check_tree(body)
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
@pytest.mark.flight
def test_cli_prints_real_cause_for_mission_failures(world, program, tmp_path, body, expected_in_err, never_armed):
    program(body, timeout=30.0)
    armed_ever = []
    world.on_step = lambda: world.armed and armed_ever.append(True)
    out, err = run_cli(world, tmp_path / 'scenario.json')
    assert out == ''
    assert re.match(r'^Mission failed \(run-[0-9a-f-]{36}\): ', err), err
    for snippet in expected_in_err:
        assert snippet in err, err
    if never_armed:
        assert not armed_ever
        assert 'restart' not in err.lower()


@pytest.mark.flight
def test_cli_reports_pilot_still_in_hold_after_recovery_timeout(world, program, tmp_path):
    # Take over between goals so the runner has only /flight/state, never an action result.
    running = program(HOLD.replace(HOVER, '<Hold duration="1"/><Wait seconds="20"/>'), timeout=60.0)
    handed_over = None

    def takeover():
        nonlocal handed_over
        world.run(5, until=world.phase('HOVERING'))
        world.pilot_takes()
        world.run(5, until=world.phase('HANDED_OVER'))
        assert world.state.mission_ending_code == ft.Code.PILOT_TOOK_OVER
        handed_over = world.time

    out, err = run_cli(world, tmp_path / 'scenario.json', takeover)
    assert world.armed and not world.landed
    assert not world.sent(since=handed_over)
    assert running.reports[-1].state == 'recovery_unconfirmed'
    assert 'a pilot took over' in err and '(code 300)' in err, (out, err)
    assert 'landing and disarming not confirmed; inspect /flight/state' in err
    world.land()


@pytest.mark.flight
def test_cli_prints_pilot_takeover_and_cancel_in_plain_words(world, program, tmp_path):
    program(HOLD, timeout=60.0)
    scen = tmp_path / 'scenario.json'

    def takeover():
        world.pilot_takes()
        world.run(5, until=world.phase('HANDED_OVER'))
        world.land()

    out, err = run_cli(world, scen, takeover)
    assert 'a pilot took over' in err and '(code 300)' in err, (out, err)

    def cancel():
        answer, _ = run_cli(world, scen, None, '--cancel')
        assert 'mission cancel accepted' in answer and '(code 0)' in answer

    out, err = run_cli(world, scen, cancel)
    world.run(5, until=lambda: world.state.last_mission_code == ft.Code.MISSION_ENDED)
    assert f'mission status={GoalStatus.STATUS_CANCELED}:' in out
    assert 'mission cancelled' in out and 'landed and disarmed confirmed' in out, (out, err)


@pytest.mark.flight
def test_cli_ends_quickly_with_reason_when_mission_runner_is_killed_in_flight(world, program, tmp_path):
    demo = program(HOLD, launched=[])

    def kill():
        nonlocal killed_at
        killed_at = time.monotonic()
        demo.kill('mission_runner')

    killed_at = None
    out, err = run_cli(world, tmp_path / 'scenario.json', kill)
    elapsed = time.monotonic() - killed_at
    assert elapsed < 10.0, f'CLI took too long after kill: {elapsed:.1f}s'
    assert 'mission_runner has exited' in err, (out, err)
    assert 'unresolved mission execution' not in err
    world.run(90.0, until=demo.ended)
    assert demo.process.returncode == 1


@pytest.mark.parametrize(('minimum', 'height'), [(2.5, 2.0), (0.3, 20.2)])
def test_takeoff_after_landing_can_start_on_different_ground(check_tree, tmp_path, minimum, height):
    # From a pad 0.5 m higher the target is 2.5 m. From 0.5 m lower it is 19.7 m.
    vehicle = scenarios.load_vehicle('x500')
    vehicle['allowed_space']['min_height_m'] = minimum
    land = '<SubTree ID="TouchDown"/>'
    (tmp_path / 'share/test_trees/trees/land.xml').write_text(
        '<root BTCPP_format="4"><BehaviorTree ID="TouchDown"><Land/></BehaviorTree></root>'
    )
    first = '<Takeoff height="3"/>'
    second = f'<Takeoff height="{height}"/>'
    result = check_tree(f'<Sequence>{first}{land}{second}</Sequence>', vehicle)
    assert result.returncode == 0, result.stderr
    assert check_tree(f'<Sequence>{second}{land}{first}</Sequence>', vehicle).returncode == 1
    low = '<Takeoff height="0.9999999"/>'
    assert check_tree(f'<Sequence>{first}{land}{low}</Sequence>', vehicle).returncode == 1


def test_loader_port_checks_match_flight_core(check_tree):
    """Keep static port validation in mission_loader.cpp in step with FlightCore's request checks."""
    from flight_world import Rig

    def core_accepts(kind, **kwargs):
        if kind == 'begin':
            code = Rig().to(ft.Phase.IDLE).begin(**kwargs).code
        else:
            rig = Rig().to(ft.Phase.WAITING if kind == 'takeoff' else ft.Phase.HOVERING)
            rig.goal({'takeoff': ft.Takeoff, 'hold': ft.Hold, 'goto': ft.GoTo}[kind], **kwargs)
            code = rig.code()
        return code not in (ft.Code.INVALID_REQUEST, ft.Code.UNKNOWN_FRAME, ft.Code.OUTSIDE_LIMITS)

    pt = ft.Point('mission', 1.0, 0.0, 2.0)
    cases = [
        ('hold-valid-dur', '<Hold duration="3"/>', ('hold', {'duration': 3.0})),
        ('hold-valid-until', '<Hold until_replaced="true"/>', ('hold', {'until_replaced': True})),
        ('hold-neither', '<Hold/>', ('hold', {})),
        (
            'hold-both',
            '<Hold duration="3" until_replaced="true"/>',
            ('hold', {'duration': 3.0, 'until_replaced': True}),
        ),
        ('hold-neg', '<Hold duration="-1"/>', ('hold', {'duration': -1.0})),
        ('takeoff-valid', '<Takeoff height="2"/>', ('takeoff', {'height': 2.0})),
        ('takeoff-neg-h', '<Takeoff height="-2"/>', ('takeoff', {'height': -2.0})),
        ('takeoff-zero-h', '<Takeoff height="0"/>', ('takeoff', {'height': 0.0})),
        ('goto-valid', go_to(1, 0, 2), ('goto', {'target': pt})),
        ('goto-bad-frame', go_to(1, 0, 2, 'enu'), ('goto', {'target': ft.Point('enu', 1.0, 0.0, 2.0)})),
        ('goto-bad-mode', go_to(1, 0, 2, more='heading_mode="north"'), ('goto', {'target': pt, 'heading_mode': 99})),
        ('begin-neg-rad', '<BeginMission max_radius="-5"/>', ('begin', {'max_radius': -5.0})),
        ('begin-neg-spd', '<BeginMission max_horizontal_speed="-1"/>', ('begin', {'max_horizontal_speed': -1.0})),
    ]
    for height in (0.9999999, 1.0, 20.0, 20.00001, 20.0001, 25.0):
        xml = f'<Takeoff height="{height}"/>'
        cases.append((xml, xml, ('takeoff', {'height': height})))
    for low, high in [(1.0, 5.0), (5.0, 1.0)]:
        xml = f'<BeginMission min_height="{low}" max_height="{high}"/>'
        cases.append((xml, xml, ('begin', {'set_heights': True, 'min_height': low, 'max_height': high})))
    for field in ('max_climb_speed', 'timeout'):
        cases.append((field, f'<Takeoff height="2" {field}="-1"/>', ('takeoff', {'height': 2.0, field: -1.0})))
    for field in ('max_horizontal_speed', 'max_vertical_speed', 'max_yaw_rate', 'tolerance', 'settle_time', 'timeout'):
        cases.append((field, go_to(1, 0, 2, more=f'{field}="-1"'), ('goto', {'target': pt, field: -1.0})))
    for label, xml_body, (kind, kwargs) in cases:
        assert (check_tree(xml_body).returncode == 0) == core_accepts(kind, **kwargs), f'mismatch on {label}'
