"""The rules of the target map, one named test each, without ROS. docs/target-map.md states them.

The first groups follow the table "What happens when" of that page, the rest what a landing needs.
"""

import math
import sys

import pytest

import edra_pytest

sys.path.insert(0, str(edra_pytest.repo_root() / 'src/target_map'))
from target_map import map_core as core, settings

SEEN = 0.03**2  # m², of one sighting


def make(**numbers):
    return core.TargetMap(settings.Settings('', settings.Errors(), settings.Kind(**numbers), {}))


def state(m, t, mission='one', phase='moving', **more):
    """One flight/state at time t."""
    m.state(
        t,
        core.Drone(
            mission,
            airborne=phase == 'moving',
            landing=phase == 'landing',
            closed=more.pop('closed', phase in ('idle', 'handed over')),
            stamp=t,
            **more,
        ),
    )


def see(m, t, *places, sigma=0.03, at=(0, 0, 3), cls='A', up=None):
    """One image with targets at these places (x, y). Returns whether the map used it."""
    found = tuple(core.Detection(cls, (x, y, 0.0), (sigma**2, 0.0, sigma**2), up or sigma**2) for x, y in places)
    used = m.image(core.Image(t, at, found))
    m.drone_at(at)
    return used


def begin(phase='moving', m=None, **numbers):
    m = m or make(**numbers)
    state(m, 0.0, phase='waiting', first=True)
    state(m, 1.0, phase=phase)
    return m


def watch(m, start, *places, seconds=6.0, epoch=0, **how):
    """Ten images a second, with the drone's news. Returns the time of the last."""
    for i in range(int(seconds * 10) + 1):
        t = start + i / 10
        state(m, t, epoch=epoch)
        see(m, t, *places, **how)
    return t


def ready(*places, **numbers):
    """A map that has watched these places long enough to allow a landing."""
    m = begin(**numbers)
    return m, watch(m, 1.1, *(places or [(0, 0)]))


def why(m, identity, t):
    return m.judge(identity, t)[1]


# ---- a sighting belongs to the nearest target of its class, within half the smallest distance
def test_a_sighting_belongs_to_the_nearest_target_of_its_class_within_half_the_distance():
    m = begin()
    see(m, 1.1, (0, 0), (3, 0))
    see(m, 1.2, (0.9, 0))
    assert [e.id for e in m.targets] == [1, 2] and m.find(1).x > 0  # 0.9 m belonged to the first
    see(m, 1.3, (m.find(1).x + 1.1, 0))
    assert len(m.targets) == 3
    see(m, 1.4, (3, 0), cls='B')
    assert [e.cls for e in m.targets].count('B') == 1 and len(m.targets) == 4


def test_the_height_of_the_camera_above_a_target_comes_from_the_newest_image_alone():
    m, t = ready(sideways_m=0.15)
    assert m.find(1).camera_above == pytest.approx(3.0)
    # The drone sinks by 1 m, but PX4's height stays: so the target seems to rise, and its place only follows slowly.
    state(m, t + 0.1)
    m.image(core.Image(t + 0.1, (0, 0, 3), (core.Detection('A', (0, 0, 1.0), (SEEN, 0.0, SEEN), SEEN),)))
    assert m.find(1).camera_above == pytest.approx(2.0) and m.find(1).z < 0.5
    # A second one in the same image lies farther from the place, so it does not count.
    state(m, t + 0.2)
    m.image(
        core.Image(
            t + 0.2,
            (0, 0, 3),
            tuple(core.Detection('A', (x, 0, z), (SEEN, 0.0, SEEN), SEEN) for x, z in ((0.5, 2.5), (0, 1.0))),
        )
    )
    assert m.find(1).camera_above == pytest.approx(2.0)


@pytest.mark.parametrize('rate', [3, 4, 10])  # images a second
@pytest.mark.parametrize('error', [0.5, 1.0, 1.4])  # m/s
def test_the_distance_stays_right_in_every_image_while_px4s_height_runs_away(error, rate):
    """The drone sinks and PX4 does not notice, so each sighting lies far from the place and from the one before."""
    m = begin()
    refused = 0
    for i in range(12 * rate):
        t = 1.1 + i / rate
        camera = 2.0 - error * max(0.0, t - 8)
        if camera < 0.1:
            break
        state(m, t)
        m.image(core.Image(t, (0, 0, 2), (core.Detection('A', (0, 0, 2 - camera), (SEEN, 0.0, SEEN), SEEN),)))
        assert (m.find(1).camera_above, m.find(1).image_t) == (pytest.approx(camera), t)
        refused += m.find(1).t != t
    assert camera < 0.6 and m.find(1).confirmed
    assert refused or (error, rate) == (0.5, 10)  # `last_seen` keeps its meaning: only what moved the place


def test_after_a_clock_went_back_no_distance_is_known_until_the_next_image():
    m, t = ready()
    state(m, t - 5)
    assert m.find(1).camera_above == 0
    see(m, t - 4.8, (0, 0))
    assert m.find(1).camera_above == pytest.approx(3.0)


def test_a_suspicion_beside_a_target_does_not_let_a_farther_sighting_go_first():
    m = begin()
    t = watch(m, 1.1, (0, 0), seconds=2)
    see(m, t + 0.1, (1.05, 0))
    assert [e.confirmed for e in m.targets] == [True, False]
    state(m, t + 0.2)
    near, far = (core.Detection('A', p, (SEEN, 0.0, SEEN), SEEN) for p in ((0.3, 0, 1.0), (0.98, 0, -2.0)))
    m.image(core.Image(t + 0.2, (0, 0, 2), (far, near)))
    assert m.find(1).camera_above == pytest.approx(1.0)


def test_two_things_in_one_image_are_never_the_same_target():
    m = begin()
    see(m, 1.1, (0, 0))
    see(m, 1.2, (0.1, 0), (-0.1, 0))
    one = begin()
    see(one, 1.1, (0, 0))
    see(one, 1.2, (0.1, 0))
    assert len(m.targets) == 1 and m.find(1).x == one.find(1).x  # only the nearest counted, not both


def test_a_visited_target_takes_only_sightings_within_1_m():
    m, t = ready(apart_m=10.0)
    m.mark('one', 1, core.MARK_VISITED)
    watch(m, t + 0.1, (1.2, 0), seconds=2, at=(1.2, 0, 3))
    assert abs(m.find(1).x) < 0.05  # farther than 1 m: the place does not move towards it
    m = begin(apart_m=10.0)  # before it is visited, half the distance counts
    watch(m, 1.1, (0, 0), seconds=0.5)
    watch(m, 1.7, (1.2, 0), seconds=2)
    assert len(m.targets) == 1


def test_a_vague_sighting_is_not_used():
    m = begin()
    see(m, 1.1, (0, 0), sigma=0.4)
    assert not m.targets
    see(m, 1.2, (0, 0), sigma=0.3)
    assert len(m.targets) == 1


# ---- confirmed, so on the list
def test_four_looks_in_three_seconds_put_a_target_on_the_list():
    m = begin()
    for i in range(3):
        see(m, 1.1 + i / 4, (0, 0))
    assert not m.confirmed()
    see(m, 1.85, (0, 0))
    assert len(m.confirmed()) == 1
    m = begin()
    for t in (1.1, 2.4, 3.7, 5.0, 6.3):  # never four within three seconds
        state(m, t)
        see(m, t, (0, 0))
    assert not m.confirmed()
    m = begin()
    for i in range(12):  # 0.15 s together is one look
        see(m, 1.1 + i / 80, (0, 0))
    assert not m.confirmed()


def test_something_unconfirmed_is_forgotten_after_30_s():
    m = begin()
    see(m, 1.1, (0, 0))
    state(m, 30.9)
    see(m, 30.9)
    assert len(m.targets) == 1
    state(m, 31.2)
    see(m, 31.2)
    assert not m.targets


def test_a_confirmed_target_only_gets_older_and_less_sure():
    m, t = ready()
    before = m.errors(m.find(1), t)
    watch(m, t + 0.1, seconds=100)  # the drone is above it, and no image shows it
    assert m.find(1) in m.confirmed() and m.find(1).x == 0
    after = m.errors(m.find(1), t + 100)
    assert after[0] > before[0] + 0.3 and after[1] > before[1] + 0.3


# ---- images that are dropped
def test_an_image_from_before_a_jump_is_dropped():
    m, t = ready()
    e = m.find(1)
    state(m, t + 0.1, epoch=1)
    before = e.x, e.var, len(e.seen), e.confirmed
    assert not see(m, t + 0.05, (0.5, 0)) and not see(m, t + 0.19, (0.5, 0))  # also within 0.1 s after it
    assert before == (e.x, e.var, len(e.seen), e.confirmed)
    assert see(m, t + 0.3, (0.5, 0))


def test_the_jump_counts_from_when_it_was_measured():
    m, t = ready()
    state(m, t + 0.1, epoch=1, jumped=t + 0.5)
    assert not see(m, t + 0.55, (0, 0)) and see(m, t + 0.65, (0, 0))


def test_an_image_from_before_this_mission_is_dropped():
    m, t = ready()
    state(m, t + 1, mission='two', phase='waiting', first=True)
    state(m, t + 2, mission='two')
    assert not m.targets and not see(m, t + 0.5, (0, 0)) and not m.targets


def test_an_image_from_a_landing_until_airborne_again_is_dropped():
    m, t = ready()
    state(m, t + 0.1, phase='landing')
    assert not see(m, t + 0.2, (0, 0))
    state(m, t + 9, phase='taking off')
    assert not see(m, t + 9.1, (0, 0))
    state(m, t + 12)
    assert not see(m, t + 5, (0, 0))  # taken during the landing, arrives now
    assert see(m, t + 12.1, (0, 0))


def test_an_older_image_changes_nothing():
    m, t = ready()
    e = m.find(1)
    before = e.x, e.y, e.z, e.var, e.var_z, e.t, list(e.seen), m.judge(1, t)
    assert not see(m, t - 0.05, (0.9, 0), sigma=0.2) and not see(m, t - 0.05)
    assert before == (e.x, e.y, e.z, e.var, e.var_z, e.t, list(e.seen), m.judge(1, t))


def test_a_late_image_from_dead_reckoning_is_dropped_after_it():
    m, t = ready()
    state(m, t + 0.1, guessing=True)
    assert not see(m, t + 0.25, (0.5, 0))  # newer than the last state, which says that the position is lost
    state(m, t + 0.3)
    assert not see(m, t + 0.28, (0.5, 0)) and not see(m, t + 0.39, (0.5, 0)) and see(m, t + 0.45, (0.5, 0))


def test_the_earliest_accepted_time_never_moves_back():
    m = begin(phase='taking off')
    state(m, 1.5, phase='taking off', epoch=1)
    state(m, 1.55, epoch=1)
    assert not see(m, 1.58, (0, 0))  # airborne, but within 0.1 s after the jump
    m, t = ready()
    state(m, t - 0.03, epoch=1)  # a clock went back: its bad news counts
    assert m.epoch == 1
    m = begin()
    see(m, 5.0, (0, 0))
    state(m, 4.5, epoch=1)  # the news of the jump arrives after a newer image
    assert not see(m, 4.9, (0.5, 0)) and see(m, 5.1, (0, 0))


# ---- a position jump, or dead reckoning
@pytest.mark.parametrize('change', [{'epoch': 1}, {'guessing': True}])
def test_after_a_jump_every_target_must_be_seen_again_and_is_less_sure(change):
    m, t = ready((0, 0), (3, 0))
    assert m.judge(1, t)[0] == core.OK
    sides, heights = zip(*(m.errors(e, t) for e in m.targets), strict=True)
    state(m, t + 0.05, **change)
    assert m.judge(1, t + 0.05)[0] != core.OK
    for e, side, height in zip(m.targets, sides, heights, strict=True):
        wider, higher = m.errors(e, t + 0.05)
        assert wider > side + 0.5 and higher > height + 0.5  # the height too, whatever the jump was
        assert not e.seen and not e.above and e.confirmed  # it stays on the list, to fly there
    state(m, t + 0.1)
    assert m.judge(1, t + 0.1)[0] != core.OK


def test_while_dead_reckoning_no_image_is_used_and_it_counts_once():
    m, t = ready()
    state(m, t + 0.1, guessing=True)
    width = m.errors(m.find(1), t)
    for i in range(20):
        state(m, t + 0.2 + i / 10, guessing=True)
        assert not see(m, t + 0.2 + i / 10, (0, 0))
    assert m.errors(m.find(1), t) == width


# ---- two entries near each other
def test_an_unconfirmed_entry_belongs_to_the_confirmed_one_whose_place_stays():
    m = begin()
    watch(m, 1.1, (0, 0), seconds=2)
    see(m, 3.2, (1.05, 0))  # just outside the gate: a second entry
    known, other = m.targets
    other.x = 0.95  # it turns out to be near
    see(m, 3.3, (0.95, 0.9))
    assert m.targets[0] is known and other not in m.targets and math.hypot(known.x, known.y) < 0.4
    assert [e.id for e in m.targets] == [1]  # the identity of the suspicion was never listed


def test_two_confirmed_targets_stay_two():
    m, t = ready((0, 0), (1.5, 0))
    m.find(2).x = 0.8
    t = watch(m, t + 0.1, (0, 0), (0.8, 0))
    assert len(m.targets) == 2 and m.judge(1, t)[0] == core.OK
    m.mark('one', 1, core.MARK_VISITED)
    assert m.judge(2, t)[0] == core.MAY_BE_VISITED  # so one pad with two entries is landed on once


@pytest.mark.parametrize('apart, gate, x', [(4, 1.0, 1.5), (2, 0.2, 0.8)])
def test_a_neighbour_outside_the_visited_gate_stays_separate_but_doubtful(apart, gate, x):
    m, t = ready(apart_m=apart, visited_gate_m=gate)
    m.mark('one', 1, core.MARK_VISITED)
    t = watch(m, t + 0.1, (x, 0), at=(x, 0, 2))
    assert [(e.id, e.mark) for e in m.confirmed()] == [(1, core.MARK_VISITED), (2, core.NO_MARK)]
    assert m.find(1).place[:2] == (0, 0)
    assert m.judge(2, t)[0] == core.MAY_BE_VISITED


def test_of_two_things_in_one_image_the_nearer_one_is_the_target():
    m = begin()
    see(m, 1.05)  # so that the speed of the drone is known
    see(m, 1.1, (0, 0))
    see(m, 1.2, (0.8, 0), (0.1, 0))  # the farther one first
    assert m.find(1).x < 0.03 and len(m.targets) == 1


def test_a_sighting_between_a_target_and_a_suspicion_belongs_to_the_target():
    m, t = ready()
    see(m, t + 0.1, (1.2, 0))  # seen once
    see(m, t + 0.2, (0.8, 0))
    assert m.find(2).t == t + 0.1 and m.find(1).far


# ---- too close to a visited one
@pytest.mark.parametrize('apart, doubt', [(1.6, True), (1.8, False)])  # 85 % of 2 m is 1.7 m
def test_closer_to_a_visited_one_than_85_percent_of_the_smallest_distance_is_a_doubt(apart, doubt):
    m = begin()
    watch(m, 1.1, (0, 0), seconds=2)
    m.mark('one', 1, core.MARK_VISITED)
    t = watch(m, 3.2, (apart, 0), at=(apart, 0, 3))  # the visited one is not seen
    assert len(m.confirmed()) == 2
    assert (m.judge(2, t)[0] == core.MAY_BE_VISITED) == doubt
    assert ('may be a visited one' in why(m, 2, t)) == doubt


def test_a_visited_one_of_another_class_is_no_doubt():
    m = begin()
    watch(m, 1.1, (0, 0), seconds=2)
    m.mark('one', 1, core.MARK_VISITED)
    t = watch(m, 3.2, (1.0, 0), cls='B', at=(1.0, 0, 3))
    assert m.judge(2, t)[0] == core.OK


# ---- the mission is ending, handed over, or over
@pytest.mark.parametrize('how', [{'closed': True}, {'phase': 'handed over'}, {'phase': 'idle'}, {'mission': ''}])
def test_the_list_closes_at_once_when_the_mission_ends(how):
    m, t = ready()
    state(m, t + 0.1, **how)
    assert not see(m, t + 0.2, (0.5, 0)) and m.judge(1, t + 0.2)[0] == core.NOT_USABLE
    assert 'the mission is over' in why(m, 1, t + 0.2)
    assert len(m.confirmed()) == 1  # still readable
    assert m.mark('one', 1, core.MARK_VISITED)[0] == 0 and m.find(1).mark == core.NO_MARK
    state(m, t + 0.3)  # and it does not open again
    assert m.usable(t + 0.3) == core.MISSION_OVER


# ---- the map starts in the middle of a mission, or its list is old
def test_a_map_that_starts_in_the_middle_is_not_usable_until_the_next_mission():
    m = make()
    state(m, 5.0)
    assert not see(m, 5.1, (0, 0)) and 'middle' in m.usable(5.1)
    assert m.mark('one', 1, core.MARK_VISITED)[0] == 0
    state(m, 9.0, mission='two', phase='waiting', first=True)
    assert m.usable(9.0) == ''


def test_a_normal_start_is_usable_before_the_first_goal():
    m = make()
    assert m.usable(0.0) == core.NO_MISSION
    state(m, 1.0, mission='', phase='idle')
    state(m, 1.5, phase='preparing', first=True)
    assert m.usable(1.5) == ''


def test_a_map_that_hears_nothing_of_the_drone_is_not_usable():
    m, t = ready()
    assert m.judge(1, t + 0.9)[0] != core.NOT_USABLE
    assert m.judge(1, t + 1.2)[0] == core.NOT_USABLE and 'nothing heard' in m.usable(t + 1.2)


# ---- what a landing needs
def test_a_remembered_place_is_no_permission():
    m, t = ready()
    state(m, t + 1.5)
    assert m.find(1).confirmed and m.judge(1, t + 1.5)[0] == core.NOT_WATCHED
    assert 'last seen 1.5 s ago' in why(m, 1, t + 1.5)


def test_a_short_look_is_not_enough():
    m = begin()
    t = watch(m, 1.1, (0, 0), seconds=1.5)
    assert m.find(1).confirmed and m.judge(1, t)[0] == core.NOT_WATCHED
    assert m.judge(1, watch(m, t + 0.1, (0, 0), seconds=3))[0] == core.OK


@pytest.mark.parametrize(
    'times', [(0, 4.1), (0, 0.5, 1, 1.5, 2, 2.5, 3, 3.5, 4), [i / 5 for i in range(12)] + [4.2, 4.4]]
)
def test_watching_needs_ten_looks_without_a_long_gap(times):
    m, t = ready()
    state(m, t + 0.1, epoch=1)
    for at in times:
        state(m, t + 0.4 + at, epoch=1)
        see(m, t + 0.4 + at, (0, 0), sigma=0.01)
    assert m.judge(1, t + 0.4 + at)[0] == core.NOT_WATCHED, times


def test_watching_starts_above_the_target():
    m = begin()
    t = watch(m, 1.1, (0, 0), at=(1.5, 0, 3))  # flies there, and sees it all the time
    t = watch(m, t + 0.1, (0, 0), seconds=2)
    assert m.judge(1, t)[0] == core.NOT_WATCHED
    assert m.judge(1, watch(m, t + 0.1, (0, 0), seconds=3))[0] == core.OK


@pytest.mark.parametrize('share, code', [(0.7, core.NOT_WATCHED), (0.0, core.OK)])
def test_seen_in_too_few_images_unless_an_empty_image_means_nothing(share, code):
    m = begin(found_share=share)
    for i in range(80):
        state(m, 1.1 + i / 10)
        see(m, 1.1 + i / 10, *([(0, 0)] if i % 2 else []))
    assert m.judge(1, 1.1 + 7.9)[0] == code


def test_ten_and_seven_looks_hold_even_when_an_empty_image_means_nothing():
    m = begin(found_share=0.0)
    t = watch(m, 1.1, (0, 0), seconds=1.5)
    for i in range(60):
        t += 0.1
        state(m, t)
        see(m, t, *([(0, 0)] if i % 10 == 9 else []), sigma=0.01)
    assert m.judge(1, t)[0] == core.NOT_WATCHED and 'often enough' in why(m, 1, t)


def test_limits_for_sideways_height_and_range():
    m, t = ready()
    m.find(1).view = 0.2
    assert m.judge(1, t)[0] == core.NOT_SURE and 'sideways' in why(m, 1, t)
    m, t = ready()
    m.find(1).view_z = 0.2
    assert m.judge(1, t)[0] == core.NOT_SURE
    m = begin()
    assert m.judge(1, watch(m, 1.1, (0, 0), at=(0, 0, 7)))[0] == core.OUT_OF_RANGE
    m = begin()
    assert m.judge(1, watch(m, 1.1, (0, 0), at=(0, 0, 0.8), sigma=0.01))[0] == core.OUT_OF_RANGE


@pytest.mark.parametrize(
    'numbers',
    [{}, {'sideways_m': 0.11}, {'height_m': 0.08}, {'watch_gap_s': 0.3}],
    ids=['seen', 'sideways', 'height', 'gap'],
)
def test_a_yes_names_the_moment_at_which_it_ends(numbers):
    m, t = ready(**numbers)
    until = m.yes_until(m.find(1))
    for i in range(1, 120):
        now = t + i / 100
        m.state(now, core.Drone('one', airborne=True, stamp=now))
        if abs(now - until) > 0.001:
            assert (m.judge(1, now)[0] == core.OK) == (now < until), now - t
    assert t < until <= t + 1.0 and (until < t + 0.99) == bool(numbers)


def test_a_wrong_heading_of_the_drone_matters_only_to_the_side():
    def errors(at):
        m = begin()
        t = watch(m, 1.1, (0, 0), at=at)
        return m.errors(m.find(1), t)

    assert errors((3, 0, 3))[0] > errors((0, 0, 3))[0] + 0.2


def test_a_moving_drone_is_less_sure():
    """PX4's position runs ahead or behind while the drone moves, so what it sees then is placed less surely."""

    def view(metres_a_second):
        m = begin()
        for i in range(10):  # the drone flies, and sees nothing yet
            x = i / 10 * metres_a_second
            state(m, 1.1 + i / 10)
            see(m, 1.1 + i / 10, at=(x, 0, 3))
        state(m, 2.1)
        see(m, 2.1, (metres_a_second, 0), at=(metres_a_second, 0, 3))  # straight below it
        return m.find(1).view

    assert view(0) < 0.03 and view(1) > 0.1  # 0.12 s at 1 m/s


@pytest.mark.parametrize('phase', ['landing', 'taking off', 'preparing'])
def test_no_permission_while_landing_or_on_the_ground(phase):
    m, t = ready()
    state(m, t + 0.01, phase=phase)
    assert m.judge(1, t + 0.01)[0] == core.NOT_FLYING


def test_an_unknown_target_is_no_target():
    m, t = ready()
    assert m.judge(7, t) == (core.NOT_USABLE, 'there is no target 7')


# ---- marks
def test_a_skip_can_be_taken_back_and_visited_stays():
    m, t = ready()
    first = m.mark('one', 1, core.MARK_SKIPPED)
    assert first == (1, '') and m.find(1).mark == core.MARK_SKIPPED and m.judge(1, t)[0] == core.OK
    assert m.mark('one', 1, core.NO_MARK) == (2, '') and m.find(1).mark == core.NO_MARK
    assert m.mark('one', 1, core.MARK_VISITED) == (3, '') and m.judge(1, t)[0] == core.VISITED
    for mark in (core.NO_MARK, core.MARK_SKIPPED):
        assert m.mark('one', 1, mark)[0] == 0 and m.find(1).mark == core.MARK_VISITED
    assert m.mark('one', 1, core.MARK_VISITED) == (4, '')  # saying it again does no harm


def test_only_the_current_mission_marks_a_target_that_is_on_the_list():
    m, t = ready()
    assert m.mark('two', 1, core.MARK_VISITED) == (0, 'this is not the mission that runs now')
    assert m.mark('one', 9, core.MARK_VISITED)[0] == 0 and m.mark('one', 1, 9)[0] == 0
    see(m, t + 0.1, (5, 5))  # seen once: not on the list
    assert m.mark('one', 2, core.MARK_VISITED)[0] == 0
    assert m.find(1).mark == core.NO_MARK


def test_a_jump_during_the_landing_keeps_the_mark_and_notes_it():
    m, t = ready()
    state(m, t + 0.1, phase='landing')
    state(m, t + 1, phase='landing', epoch=1)
    state(m, t + 2, phase='waiting', epoch=1)  # landed and disarmed
    m.mark('one', 1, core.MARK_VISITED)
    assert m.find(1).mark == core.MARK_VISITED and not m.find(1).verified
    state(m, t + 9, epoch=1)
    assert m.judge(1, watch(m, t + 9.1, (0.5, 0), epoch=1))[0] == core.VISITED


@pytest.mark.parametrize('before, after', [('moving', 'landing'), ('landing', 'waiting')])
def test_a_jump_at_either_end_of_a_landing_is_one_of_the_landing(before, after):
    m, t = ready()
    state(m, t + 0.1, phase=before)
    state(m, t + 0.2, phase=after, epoch=1)
    m.mark('one', 1, core.MARK_VISITED)
    assert not m.find(1).verified


def test_a_jump_in_flight_long_before_a_mark_says_nothing_about_the_landing():
    m, t = ready()
    state(m, t + 0.1, epoch=1)
    t = watch(m, t + 0.2, (0, 0), epoch=1)
    m.mark('one', 1, core.MARK_VISITED)
    assert m.find(1).verified


def test_a_visit_without_a_jump_in_the_landing_is_verified():
    m, t = ready()
    state(m, t + 0.1, epoch=1)  # before the landing, so it does not count
    state(m, t + 5, phase='landing', epoch=1)
    m.mark('one', 1, core.MARK_VISITED)
    assert m.find(1).verified


# ---- clocks that are set back, or that differ
@pytest.mark.parametrize('epoch', [0, 1])  # with and without a jump of the position beside it
@pytest.mark.parametrize(
    'map_by, drone_by',  # by how much each clock is set back. The camera stamps with the drone's
    [(400, 400), (400, 0), (0, 400)],
)
def test_a_clock_set_back_ends_every_permission(map_by, drone_by, epoch):
    m = begin()
    state(m, 500.0)
    t = watch(m, 500.1, (0, 0))
    assert m.judge(1, t)[0] == core.OK
    now, stamp = t + 0.1 - map_by, t + 0.1 - drone_by
    m.state(now, core.Drone('one', airborne=True, stamp=stamp, epoch=epoch))
    assert m.epoch == epoch  # news after the step counts, a jump too
    if map_by == drone_by:
        assert abs(now - m.find(1).t) <= 0.2  # about as old as it was, not from a time still to come
    assert m.judge(1, now)[0] == core.NOT_WATCHED
    for i in range(1, 70):
        m.state(now + i / 10, core.Drone('one', airborne=True, stamp=stamp + i / 10, epoch=epoch))
        see(m, stamp + i / 10, (0, 0))
    # One computer: all is well again. Two that now differ: never a landing.
    assert (m.judge(1, now + 6.9)[0] == core.OK) == (map_by == drone_by)


def test_a_time_still_to_come_is_no_permission():
    m, t = ready()
    assert m.judge(1, t - 0.1)[0] == core.OK  # the ordinary difference between two clocks
    assert m.judge(1, t - 1.0)[0] != core.OK
    assert m.usable(t - 1.0) == core.SILENT  # news from a time still to come
    see(m, t + 5, (0, 0))
    assert m.judge(1, t)[0] != core.OK


def test_images_from_the_future_are_named_as_the_reason():
    m, t = ready()
    m.clocks_differ(t)
    assert m.usable(t) == core.SKEWED and m.judge(1, t)[0] == core.NOT_USABLE
    state(m, t + 1.5)
    assert m.usable(t + 1.5) == ''


def test_one_step_of_the_clock_is_counted_once():
    m = begin()
    state(m, 500.0)
    t = watch(m, 500.1, (0, 0))
    # The first news after the step still carries the position from before it.
    m.state(t - 400 + 0.05, core.Drone('one', airborne=True, stamp=t))
    assert m.judge(1, t - 400 + 0.05)[0] == core.NOT_WATCHED
    m.state(t - 400 + 0.1, core.Drone('one', airborne=True, stamp=t - 400 + 0.1))
    assert abs(t - 400 + 0.1 - m.find(1).t) <= 0.2


def test_what_was_watched_before_a_step_of_the_maps_clock_never_comes_back():
    m, t = ready()
    m.state(t - 400, core.Drone('one', airborne=True, stamp=t + 0.1))  # only the clock here
    m.state(t + 0.5, core.Drone('one', airborne=True, stamp=t + 400.5))  # 400 s later it reads the same again
    assert m.judge(1, t + 0.5)[0] == core.NOT_WATCHED


@pytest.mark.parametrize('drone_by', [0, 400])
def test_an_old_complaint_about_clocks_does_not_outlive_a_step(drone_by):
    m, t = ready()
    m.clocks_differ(t)
    m.state(t - 400, core.Drone('one', airborne=True, stamp=t + 0.1 - drone_by))
    assert m.usable(t - 400) == ''


def test_a_jump_time_from_before_a_clock_step_stops_nothing():
    m = begin()
    # flight/state keeps the time of the last jump, stamped by a clock that has since been set back.
    state(m, 1.5, jumped=500.0)
    state(m, 2.0, guessing=True, jumped=500.0)
    state(m, 2.2, jumped=500.0)
    assert see(m, 2.5, (0, 0))


def test_images_that_arrive_late_are_named_as_the_reason():
    m = begin()
    for i in range(70):
        t = 5.0 + i / 10
        state(m, t)
        m.image(core.Image(t - 3, (0, 0, 3), (core.Detection('A', (0, 0, 0), (0.001, 0, 0.001), 0.001),), late=3.0))
        m.drone_at((0, 0, 3))
    assert m.judge(1, t)[0] == core.NOT_WATCHED and 'images arrive 3.0 s after they were taken' in why(m, 1, t)


# ---- watching starts again when what was watched is no proof
def test_a_drone_that_is_no_longer_above_must_watch_again():
    m, t = ready()
    m.drone_at((0.9, 0, 2))  # no image since
    assert m.judge(1, t)[0] == core.NOT_WATCHED
    m.drone_at((0, 0, 2))
    assert m.judge(1, t)[0] == core.NOT_WATCHED  # back again is not enough


def test_without_a_present_place_no_landing():
    m, t = ready()
    m.drone_at(None)
    assert m.judge(1, t)[0] == core.NOT_WATCHED and 'where the drone is now' in why(m, 1, t)


@pytest.mark.parametrize(
    'now_by, stamp_by',  # by how much the map's clock and the drone's are off at the next news, in seconds
    [(-0.02, -0.02), (-0.15, 0.0), (0.0, -0.15), (0.1, 0.4)],
)
def test_any_clock_that_goes_back_or_runs_ahead_ends_the_watch(now_by, stamp_by):
    m, t = ready()
    now = t + 0.01 + now_by
    m.state(now, core.Drone('one', airborne=True, stamp=t + 0.01 + stamp_by))
    assert m.judge(1, max(now, t))[0] == core.NOT_WATCHED


def test_bad_news_in_a_state_with_an_older_stamp_counts():
    m, t = ready()
    m.state(t + 0.01, core.Drone('one', airborne=False, closed=True, stamp=t - 0.2))
    assert m.usable(t + 0.01) == core.MISSION_OVER and m.mark('one', 1, core.MARK_VISITED)[0] == 0


def test_a_clock_step_leaves_no_time_below_zero_and_no_repeat_to_divide_by():
    m, t = ready()
    state(m, t + 5)  # the target was seen longer ago than the clock then shows
    state(m, 0.05)  # a simulator that was reset
    assert m.find(1).t >= 0
    m, t = ready()
    state(m, t - 0.7)
    state(m, t + 0.03)
    see(m, t, (0, 0))  # the stamp of an image from before the step


def test_a_target_not_yet_listed_can_still_be_after_a_clock_step():
    m = begin()
    state(m, 100.0)
    for i in range(3):  # not enough to be listed
        see(m, 100.1 + i / 4, (0, 0))
    for i in range(30):
        state(m, 5.0 + i / 10)
        see(m, 5.0 + i / 10, (0, 0))
    assert m.confirmed()


def seen_then(rights, wrong, falses, start=1.1, **numbers):
    """5 images a second of a target at 0, then `falses` of them at `wrong`. Returns the judgements on those."""
    m, out = begin(**numbers), []
    for i in range(rights + falses):
        t = start + i / 5
        state(m, t)
        x, z = (0.0, 0.0) if i < rights else wrong
        m.image(core.Image(t, (0, 0, 2), (core.Detection('A', (x, 0, z), (0.0004, 0, 0.0004), 0.0004),)))
        m.drone_at((0, 0, 2))
        if i >= rights:
            out.append(m.judge(1, t)[0])
    return m, t, out


@pytest.mark.parametrize('wrong', [(0.6, 0.0), (0.0, 0.6)])  # sideways, and in height
def test_false_sightings_do_not_move_a_target_under_a_permission(wrong):
    _, _, judged = seen_then(40, wrong, 10)
    assert core.OK not in judged


@pytest.mark.parametrize('wrong', [(0.6, 0.0), (0.0, 0.6)])
def test_one_false_sighting_costs_a_watch_and_no_more(wrong):
    m, t, judged = seen_then(40, wrong, 1)
    assert judged == [core.NOT_WATCHED] and 'two sightings of it disagreed' in m.judge(1, t)[1]
    for i in range(1, 30):
        state(m, t + i / 5)
        see(m, t + i / 5, (0, 0), at=(0, 0, 2))
    assert m.judge(1, t + 29 / 5)[0] == core.OK


@pytest.mark.parametrize(
    'wrong, noticed', [((0.25, 0.0), False), ((0.35, 0.0), True), ((0.0, 0.18), False), ((0.0, 0.26), True)]
)
def test_how_far_off_a_sighting_must_be_to_be_noticed(wrong, noticed):
    # What the two 95 % bounds and the drift over one watch explain is no contradiction.
    assert (seen_then(40, wrong, 1)[2] == [core.NOT_WATCHED]) == noticed


def test_strict_looks_only_at_the_nearest_sighting_in_each_image():
    m, t = ready((0.0, 0.0))
    see(m, t + 0.2, (0.0, 0.0), (0.6, 0.0))
    assert m.judge(1, t + 0.2)[0] == core.OK
    see(m, t + 0.4, (0.6, 0.0))
    assert m.judge(1, t + 0.4)[0] == core.NOT_WATCHED


@pytest.mark.parametrize('wrong', [(0.6, 0.0), (0.0, 0.6)])
def test_one_false_sighting_pauses_permission_until_two_good_looks(wrong):
    m, t, judged = seen_then(40, wrong, 1, watch_rule='agreement')
    assert judged == [core.NOT_WATCHED]
    for i in range(1, 3):
        state(m, t + i / 5)
        see(m, t + i / 5, (0, 0), at=(0, 0, 2))
        assert (m.judge(1, t + i / 5)[0] == core.OK) == (i == 2)


def test_every_sighting_in_the_last_point_two_seconds_must_agree():
    m, t = ready(watch_rule='agreement')
    see(m, t + 0.05, (0, 0), (0.4, 0))  # two possible places in one image
    for i in range(1, 6):
        now = t + 0.05 + i / 20
        see(m, now, (0, 0))
        assert (m.judge(1, now)[0] == core.OK) == (i == 5)


def test_both_ends_of_four_seconds_must_agree():
    m = begin(watch_rule='agreement')
    for i in range(46):
        t = 2 + i / 5
        state(m, t)
        see(m, t, (0.25 if i in (22, 27, 32) else 0, 0))
        if i == 44:  # three bad sightings lose six intervals of 0.2 s each
            assert m.judge(1, t)[0] == core.NOT_WATCHED
    assert m.judge(1, t)[0] == core.NOT_WATCHED
    assert m.judge(1, watch(m, t + 0.2, (0, 0), seconds=0.4))[0] == core.OK


@pytest.mark.parametrize('offset, sigma, fits', [(0.2, 0.03, False), (0.2, 0.1, True), (0.35, 0.2, False)])
def test_each_sighting_has_its_own_bounded_allowance(offset, sigma, fits):
    m, t = ready(watch_rule='agreement')
    see(m, t + 0.1, (offset, 0), sigma=sigma)
    assert (m.judge(1, t + 0.1)[0] == core.OK) == fits


def test_readings_that_disagree_never_allow_a_landing():
    m = begin()
    for i in range(60):
        t = 1.1 + i / 5
        state(m, t)
        see(m, t, (0.8 if i % 2 == 0 else 0.0, 0), at=(0.4, 0, 2))
        assert m.judge(1, t)[0] != core.OK


# ---- how often a visible target is found: 0
@pytest.mark.parametrize('rate, every, first', [(10, 2, 1), (30, 6, 1)])
def test_looks_that_show_it_count_on_their_own(rate, every, first):
    m = begin(found_share=0.0)
    for i in range(8 * rate):
        t = 1.1 + i / rate
        state(m, t)
        see(m, t, *([(0, 0)] if i % every == first else []))
        if t > 7:
            assert m.judge(1, t)[0] == core.OK, (i, why(m, 1, t))


# ---- the error of what is seen in passing
def test_a_speed_that_nobody_knows_is_not_zero():
    m = begin()
    see(m, 1.1, (0, 0))  # the first image in the air: nothing to measure a speed with
    sideways, height = m.errors(m.find(1), 1.1)
    assert sideways > 0.5 and height > 0.2
    see(m, 10.0, (8, 0), at=(8, 0, 3))  # and after a long gap
    assert m.errors(m.find(2), 10.0)[0] > 0.5


def test_a_slow_detector_still_gives_a_speed():
    m = begin()
    see(m, 1.1, at=(0, 0, 3))
    see(m, 1.9, (1.6, 0), at=(1.6, 0, 3))  # 0.8 s later, 2 m/s
    fast = m.errors(m.find(1), 1.9)[0]
    still = begin()
    see(still, 1.1, at=(1.6, 0, 3))
    see(still, 1.9, (1.6, 0), at=(1.6, 0, 3))
    assert fast > 0.5 > still.errors(still.find(1), 1.9)[0]


def one_sighting(errors, place=(0, 0), at=((0, 0, 3), (0, 0, 3))):
    m = core.TargetMap(settings.Settings('', settings.Errors(**errors), settings.Kind(), {}))
    begin(m=m)
    see(m, 1.1, at=at[0])
    see(m, 1.2, place, at=at[1])
    return m.errors(m.find(1), 1.2)


def test_the_tilt_counts_sideways_with_the_height_of_the_drone():
    believe = {'tilt_deg': 3.0, 'heading_deg': 0.0, 'delay_s': 0.0}
    low, high = (one_sighting(believe, at=((0, 0, z), (0, 0, z)))[0] for z in (2, 5))
    assert high > low + 0.2


def test_a_climbing_drone_is_less_sure_of_the_height():
    level = one_sighting({})[1]
    climbing = one_sighting({}, at=((0, 0, 2.9), (0, 0, 3)))[1]  # 1 m/s
    assert climbing > level + 0.15


def test_nothing_of_one_mission_tells_the_speed_in_the_next():
    m = begin()
    see(m, 10.0, at=(50, 0, 3))
    state(m, 10.05, mission='two', phase='waiting', first=True)
    state(m, 10.2, mission='two')
    see(m, 10.3, (0, 0))  # 50 m in 0.3 s would make this far too vague to use
    assert len(m.targets) == 1


# ---- a jump and the landing before or after it
def test_a_jump_in_the_next_takeoff_does_not_count_for_the_landing_before():
    m, t = ready()
    state(m, t + 0.1, phase='landing')
    state(m, t + 5.0, phase='waiting')
    state(m, t + 6.0, phase='taking off', epoch=1)
    m.mark('one', 1, core.MARK_VISITED)
    assert m.find(1).verified


def test_the_jump_of_a_landing_is_not_that_of_a_later_target():
    m, t = ready((0, 0), (3, 0))
    state(m, t + 0.1, phase='landing')
    state(m, t + 0.2, phase='landing', epoch=1)
    state(m, t + 5.0, phase='waiting', epoch=1)
    m.mark('one', 1, core.MARK_VISITED)
    state(m, t + 8.0, epoch=1)
    m.mark('one', 2, core.MARK_VISITED)
    assert not m.find(1).verified and m.find(2).verified


def test_what_was_watched_before_a_landing_does_not_count_after_it():
    m, t = ready(watch_gap_s=100.0)
    state(m, t + 0.1, phase='landing')
    state(m, t + 1.0)
    see(m, t + 1.1, (0, 0))
    assert m.judge(1, t + 1.1)[0] == core.NOT_WATCHED


# ---- what is old
def test_the_range_is_from_where_the_drone_is_now():
    m, t = ready()
    for i in range(1, 9):
        state(m, t + i / 10)
        see(m, t + i / 10, at=(0, 0, 3 + i * 0.75))
    assert m.judge(1, t + 0.8)[0] == core.OUT_OF_RANGE


def test_a_gap_just_before_the_question_counts():
    m, t = ready(last_seen_s=2.0)
    state(m, t + 1.0)
    assert m.judge(1, t + 1.0)[0] == core.OK
    state(m, t + 1.8)
    assert m.judge(1, t + 1.8)[0] == core.NOT_WATCHED


def test_the_shipped_mission_arrives_close_enough_to_be_above():
    text = (edra_pytest.repo_root() / 'src/reference_missions/trees/targets.xml').read_text()
    approaches = [line for line in text.splitlines() if 'GoTo' in line and '{above}' in line]
    assert len(approaches) == 2 and text.count('remembered="true"') == 2  # the second to what is known from close by
    assert all('tolerance="0.15"' in line for line in approaches)


# ---- the settings
def test_the_approved_numbers_are_the_defaults():
    kind = settings.Kind()
    assert (kind.sideways_m, kind.height_m, kind.last_seen_s, kind.watch_s) == (0.15, 0.15, 1.0, 5.0)
    assert (kind.watch_looks, kind.watch_looks_found, kind.found_share, kind.watch_gap_s) == (10, 7, 0.7, 1.5)
    assert (kind.apart_m, kind.confirm_looks, kind.confirm_within_s, kind.forget_after_s) == (2.0, 4, 3.0, 30.0)
    assert (kind.visited_gate_m, kind.doubt_share, kind.above_m) == (1.0, 0.85, 0.5)
    assert settings.Errors().jump_m == 0.5 and not settings.warnings(settings.parse({}))


def test_images_in_bursts_are_one_look_each():
    m = begin()
    for burst in range(7):
        for image in range(5):  # within 0.2 s
            t = 1.1 + burst + image * 0.04
            state(m, t)
            see(m, t, (0, 0))
    assert m.judge(1, t)[0] == core.NOT_WATCHED


def test_waiting_without_an_image_is_not_watching():
    m = begin()
    t = watch(m, 1.1, (0, 0), seconds=3.1)
    assert m.judge(1, t + 0.99)[0] == core.NOT_WATCHED


def test_an_uncertain_height_counts():
    m = begin()
    t = watch(m, 1.1, (0, 0), up=0.25)
    assert m.judge(1, t)[0] == core.NOT_SURE and 'in height' in why(m, 1, t)


def test_a_setting_changes_what_the_map_does():
    m, t = ready(sideways_m=0.001)
    assert m.judge(1, t)[0] == core.NOT_SURE


def test_each_class_has_its_own_numbers():
    given = settings.parse({'targets': {'default': {'apart_m': 4}, 'B': {'watch_s': 2}}})
    assert (given.kind('A').apart_m, given.kind('A').watch_s) == (4.0, 5.0)
    assert (given.kind('B').apart_m, given.kind('B').watch_s) == (4.0, 2.0)


def test_the_scenario_wins_over_the_mission_and_a_class_over_the_default():
    mission = {'targets': {'default': {'apart_m': 3, 'far_m': 5}, 'B': {'watch_s': 7, 'far_m': 4}}}
    scenario = {'targets': {'default': {'apart_m': 4}, 'B': {'watch_s': 8}}, 'position_errors': {'tilt_deg': 1}}
    full = settings.complete(mission, scenario)
    assert full['targets']['default']['apart_m'] == 4.0 and full['targets']['default']['far_m'] == 5.0
    assert full['targets']['B']['watch_s'] == 8.0 and full['targets']['B']['far_m'] == 4.0
    assert full['targets']['B']['apart_m'] == 4.0 and full['position_errors']['tilt_deg'] == 1.0
    assert full['detections'] == settings.TOPIC and set(full['targets']['default']) == set(vars(settings.Kind()))
    assert settings.parse(full) == settings.parse(settings.complete(full))


@pytest.mark.parametrize(
    'block, message',
    [
        ({'target': {}}, 'target_map.target: unknown setting (did you mean targets?)'),
        ({'targets': {'A': {'apart': 2}}}, 'target_map.targets.A.apart: unknown setting (did you mean apart_m?)'),
        ({'targets': {'default': {'sideways_m': '0.3'}}}, 'sideways_m: must be a number'),
        ({'targets': {'default': {'sideways_m': 0}}}, 'sideways_m: must be above 0'),
        ({'targets': {'default': {'watch_looks': 2.5}}}, 'watch_looks: must be a whole number'),
        ({'targets': {'default': {'found_share': 70}}}, 'found_share: must be between 0 and 1'),
        ({'targets': {'default': {'found_share': 0}}}, 'found_share: 0 is refused: an image without the target'),
        ({'targets': {'default': {'near_m': 7}}}, 'near_m: must be below far_m'),
        ({'targets': {'default': {'watch_looks_found': 11}}}, 'must not be above watch_looks'),
        ({'targets': {'default': {'sideways_m': math.inf}}}, 'sideways_m: must be above 0'),
        ({'position_errors': {'tilt': 1}}, 'did you mean tilt_deg?'),
        ({'position_errors': {'tilt_deg': -1}}, 'tilt_deg: must be 0 or more'),
        ({'targets': {'default': 3}}, 'must be a mapping'),
        ({'targets': {7: {}}}, 'a class is a text'),
        ({'detections': ''}, 'must be the name of a topic'),
        ({'targets': {'default': {'watch_looks': 10**400}}}, 'watch_looks: must be above 0 and at most'),
        ({'targets': {'default': {'last_seen_s': 1e10}}}, 'last_seen_s: must be above 0 and at most'),
    ],
)
def test_nothing_misspelled_or_impossible_stays_silent(block, message):
    with pytest.raises(ValueError, match=message.replace('(', r'\(').replace(')', r'\)').replace('?', r'\?')):
        settings.complete(block)


def test_every_number_that_makes_a_landing_easier_is_a_warning():
    given = settings.parse(
        {'targets': {'default': {'sideways_m': 0.3, 'watch_s': 6}, 'B': {'watch_looks': 8}},
         'position_errors': {'tilt_deg': 0.1}}
    )  # fmt: skip
    lines = settings.warnings(given)
    assert 'target_map.position_errors.tilt_deg is 0.1, looser than the default 0.5' in lines
    assert 'target_map.targets.default.sideways_m is 0.3, looser than the default 0.15' in lines
    assert 'target_map.targets.B.watch_looks is 8, looser than the default 10' in lines
    assert not any('watch_s ' in line for line in lines)  # stricter is no warning
    assert len(lines) == 4  # B has the sideways limit of default too
    easier = {
        'apart_m': 0.1,
        'confirm_looks': 1,
        'confirm_within_s': 60,
        'look_apart_s': 0.01,
        'sighting_max_m': 3,
        'visited_gate_m': 3,
    }
    assert len(settings.warnings(settings.parse({'targets': {'default': easier}}))) == len(easier)


@pytest.mark.parametrize('height', [-2.0, 0.0])
def test_only_a_pad_strictly_below_the_drone_counts_toward_the_watch(height):
    m = begin()
    t = watch(m, 1.1, (0, 0), at=(0, 0, height))
    assert m.judge(1, t)[0] == core.NOT_WATCHED
    m.drone_at((0, 0, 2))
    assert m.judge(1, t)[0] == core.NOT_WATCHED
    t = watch(m, t + 0.1, (0, 0))
    assert m.judge(1, t)[0] == core.OK
    m.drone_at((0, 0, height))
    assert m.judge(1, t)[0] == core.NOT_WATCHED


@pytest.mark.parametrize('guessing', [False, True])
def test_agreement_uses_only_the_current_watch_from_above(guessing):
    m = begin(watch_rule='agreement')
    watch(m, 1.1, (0, 0), seconds=1, at=(0 if guessing else 1, 0, 2))
    if guessing:
        state(m, 2.2, guessing=True)
        state(m, 2.3)
    # Enough images from above, but less than four seconds of agreement since the restart.
    for i in range(42):
        t = 2.6 + i / 10
        state(m, t)
        see(m, t, (0.45 if 17 <= i < 23 else 0, 0), at=(0, 0, 2))
    assert 'agree with the present place for only' in why(m, 1, t)
    t = watch(m, t + 0.1, (0, 0), seconds=1, at=(0, 0, 2))
    assert m.judge(1, t)[0] == core.OK


def test_a_paused_watch_expires_from_the_last_good_sighting():
    m, t = ready(watch_rule='agreement')
    e = m.find(1)
    first = m.permission(e, t)[2]
    expiry = e.valid_until
    state(m, t + 0.9)
    see(m, t + 0.9, (0.4, 0), sigma=0.05)
    assert m.permission(e, t + 0.9) == (core.NOT_WATCHED, core.PAUSED, first)
    assert e.valid_until == expiry
    assert m.permission(e, expiry + 0.01)[2] == 0


def test_continuing_a_watch_never_waives_the_maximum_range():
    m, t = ready()
    e = m.find(1)
    assert m.permission(e, t)[2]
    m.drone_at((0, 0, m.kind(e.cls).far_m + 0.1))
    code, _, current = m.permission(e, t)
    assert code == core.OUT_OF_RANGE and current == 0


def test_one_bad_image_pauses_descent_without_ending_the_watch():
    m, t = ready(watch_rule='agreement')
    e = m.find(1)
    first = m.permission(e, t)[2]
    assert first
    see(m, t + 0.1, (0.4, 0))
    code, _, watch_number = m.permission(e, t + 0.1)
    assert code == core.NOT_WATCHED and watch_number == first
    t = watch(m, t + 0.2, (0, 0), seconds=0.3)
    assert m.permission(e, t) == (core.OK, '', first)


def test_a_pause_cannot_hide_real_doubt_about_the_place():
    m, t = ready(watch_rule='agreement')
    e = m.find(1)
    assert m.permission(e, t)[2]
    see(m, t + 0.1, (0.4, 0))
    e.view_z = 0.2
    assert m.permission(e, t + 0.1)[2] == 0


def test_descent_needs_an_unbroken_watch_even_after_permission_returns():
    m, t = ready(watch_rule='agreement')
    e = m.find(1)
    _, _, first = m.permission(e, t)
    assert first
    see(m, t + 0.1, (0, 0), (0.4, 0))
    assert m.permission(e, t + 0.1)[2] == 0
    t = watch(m, t + 0.2, (0, 0), seconds=0.3)
    _, _, second = m.permission(e, t)
    assert second and second != first
    state(m, t + 0.1, epoch=1)
    assert m.permission(e, t + 0.1)[2] == 0
    t = watch(m, t + 0.3, (0.05, 0), epoch=1)
    assert m.permission(e, t)[2] not in (0, second)


def test_close_range_only_allows_continuing_and_still_checks_uncertainty():
    m, t = ready()
    e = m.find(1)
    m.drone_at((0, 0, 0.6))
    assert m.permission(e, t)[2] == 0
    m.drone_at((0, 0, 2))
    _, _, first = m.permission(e, t)
    assert first
    m.drone_at((0, 0, 0.6))
    code, _, current = m.permission(e, t)
    assert code == core.OUT_OF_RANGE and current == first
    e.view_z = 0.2
    assert m.permission(e, t)[2] == 0


def test_an_expired_watch_cannot_resume_on_a_fresh_image():
    m, t = ready()
    e = m.find(1)
    first = m.permission(e, t)[2]
    state(m, t + 1.1)
    see(m, t + 1.1, (0, 0))
    assert m.permission(e, t + 1.1)[2] != first


def test_a_second_object_outside_the_watch_does_not_hide_the_pad_below():
    m = begin(apart_m=4.0, watch_rule='agreement')
    t = watch(m, 1.1, (0, 0), (0.9, 0))
    assert m.judge(1, t)[0] == core.OK
    see(m, t + 0.1, (0, 0), (0.4, 0))
    assert m.judge(1, t + 0.1)[0] == core.NOT_WATCHED


def test_smooth_sideways_drift_only_counts_within_twice_the_landing_limit():
    def follow(speed):
        m = begin(watch_rule='agreement')
        for i in range(61):
            t = 1.1 + i / 10
            state(m, t)
            x = speed * i / 10
            see(m, t, (x, 0), at=(x, 0, 2))
        return m.judge(1, t)[0]

    assert follow(0.06) == core.OK
    assert follow(0.12) == core.NOT_WATCHED


def test_watch_rule_defaults_to_strict_and_only_agreement_forgives_one_error():
    assert settings.parse({}).default.watch_rule == 'strict'
    with pytest.raises(ValueError, match='watch_rule'):
        settings.parse({'targets': {'default': {'watch_rule': 'ignore'}}})
    block = settings.complete({'targets': {'default': {'watch_rule': 'agreement'}}})
    assert settings.parse(block).default.watch_rule == 'agreement'
    assert any('watch_rule' in line for line in settings.warnings(settings.parse(block)))
    m, t = ready()
    e = m.find(1)
    assert m.permission(e, t)[2]
    see(m, t + 0.1, (0.6, 0))
    assert m.permission(e, t + 0.1)[2] == 0
    t = watch(m, t + 0.2, (0, 0), seconds=0.5)
    assert m.judge(1, t)[0] == core.NOT_WATCHED


def test_the_agreement_rule_for_one_class_leaves_the_others_strict():
    given = settings.parse({'targets': {'B': {'watch_rule': 'agreement'}}})
    assert given.default.watch_rule == 'strict' and given.kind('B').watch_rule == 'agreement'
    assert settings.warnings(given) == [
        'target_map.targets.B.watch_rule allows isolated wrong sightings without restarting the watch'
    ]
    for cls, forgiven in (('A', False), ('B', True)):
        m = begin(m=core.TargetMap(given))
        t = watch(m, 1.1, (0, 0), cls=cls)
        for x in (0.4, 0, 0):  # one wrong sighting, then two good looks
            t += 0.2
            state(m, t)
            see(m, t, (x, 0), cls=cls)
        assert (m.judge(1, t)[0] == core.OK) == forgiven, cls


def test_a_clock_set_back_leaves_no_sighting_behind_for_the_agreement_rule():
    m = begin(watch_rule='agreement')
    state(m, 500.0)
    t = watch(m, 500.1, (0, 0))
    assert m.judge(1, t)[0] == core.OK
    state(m, t - 400)
    assert m.judge(1, t - 400)[0] == core.NOT_WATCHED
    later = watch(m, t - 399.9, (0, 0))
    assert m.judge(1, later)[0] == core.OK, why(m, 1, later)


def test_only_a_smooth_track_gets_the_drift_allowance():
    def follow(step):
        """The place drifts by 5 cm a second. One sighting in the middle of the watch is `step` m off."""
        m = begin(watch_rule='agreement')
        for i in range(61):
            t = 1.1 + i / 10
            state(m, t)
            x = 0.05 * i / 10
            see(m, t, (x + (step if i == 40 else 0), 0), at=(x, 0, 2))
        return m.judge(1, t)

    assert follow(0.0)[0] == core.OK
    code, reason = follow(0.25)
    assert code == core.NOT_WATCHED and 'agree with the present place for only' in reason


@pytest.mark.parametrize('rate', [3, 4, 10])
def test_one_sighting_outside_both_errors_moves_nothing_and_a_second_must_agree(rate):
    def look(*xs):
        m = begin(apart_m=40.0)
        watch(m, 1.1, (0, 0))
        t = watch(m, 66.1, at=(5, 0, 3), seconds=1)
        for x in xs:
            t += 1 / rate
            state(m, t)
            see(m, t, (x, 0), at=(5, 0, 3))
        return m.find(1)

    alone = look(10)
    assert (alone.x, alone.t) == (0, 7.1)  # neither its place nor its last sighting
    assert look(10, 2, 10, 2).x == 0  # they do not agree with each other
    assert look(10, 0, 10, 0).x == 0  # a good one in between ends it
    assert look(*[10] * (1 + math.ceil(0.2 * rate))).x > 0.5  # the second, at least 0.2 s later


@pytest.mark.parametrize('side,up', [(0.8, 0), (1.2, 0), (0, 1.2), (0, -1.2)])
def test_when_pad_and_position_disagree_the_watch_ends_and_the_pad_can_be_watched_again(side, up):
    """In height and up to half of apart_m sideways the place follows. Farther away it is another target."""

    def look(t, above):
        state(m, t)
        m.image(core.Image(t, above, (core.Detection('A', (side, 0, up), (SEEN, 0, SEEN), SEEN),)))
        m.drone_at(above)

    m, t = ready()
    watch_before = m.permission(m.find(1), t)[2]
    assert watch_before
    for i in range(1, 51):  # the rest of the watch, from where the drone hovers
        look(t + i / 10, (0, 0, 2))
        number = m.permission(m.find(1), t + i / 10)[2]
        assert number != watch_before or i <= 11
    there = m.targets[-1]
    assert (there.id, there.confirmed) == (2 if side > 1 else 1, True)
    assert math.dist(there.place, (side, 0, up)) < 0.1
    for i in range(51, 121):  # the next approach
        look(t + i / 10, (*there.place[:2], 2 + up))
    assert m.judge(there.id, t + 12)[0] == core.OK, why(m, there.id, t + 12)
    assert side < 1 or m.judge(1, t + 12)[0] == core.NOT_WATCHED


def test_a_second_opinion_agrees_in_height_too_and_comes_from_the_same_time():
    def look(m, t, z):
        assert m.image(core.Image(t, (0, 0, 3), (core.Detection('A', (0, 0, z), (0.0009, 0, 0.0009), 0.0009),)))
        return m.find(1).z

    m = begin()
    t = watch(m, 1.1, (0, 0))
    assert look(m, t + 0.2, 5) == look(m, t + 0.4, -5) == 0  # 10 m apart in height
    state(m, t + 0.5, epoch=1)  # PX4 moves its position
    t += 0.6 + core.AFTER_JUMP
    assert look(m, t, -5) == 0  # what came before the jump does not count
    state(m, t - 50, epoch=1)  # the clock goes back
    assert look(m, t - 49.5, -5) == look(m, t - 49.4, -5) == 0
    assert look(m, t - 49.2, -5) < -1  # and it does not wait for the old time to return


def test_only_the_nearest_thing_in_an_image_is_an_opinion():
    m = begin()
    t = watch(m, 1.1, (0, 0))
    seen = [core.Detection('A', place, (0.0009, 0, 0.0009), 0.0009) for place in ((0, 0, 5), (0.1, 0, 0))]
    assert m.image(core.Image(t + 0.1, (0, 0, 3), tuple(seen)))
    assert m.find(1).t == t and m.find(1).far  # the second one neither counts nor ends the doubt


def test_an_image_with_the_time_of_one_before_a_clock_step_counts():
    m = begin(watch_rule='agreement')
    t = watch(m, 1.1, (0, 0))
    state(m, t - 3)  # the clock goes back
    state(m, t)
    see(m, t, (0, 0))
    assert m.find(1).seen[-1] == t


def test_sightings_that_wander_away_never_agree():
    m = begin(apart_m=40.0)
    watch(m, 1.1, (0, 0))
    t = watch(m, 66.1, at=(10, 0, 3), seconds=1)
    for i in range(6):  # each near the one before, but not near the first
        t += 0.1
        state(m, t)
        see(m, t, (10 + 0.15 * i, 0), at=(10, 0, 3))
    assert m.find(1).x == 0


def test_two_sightings_0_1_s_apart_are_not_a_second_opinion():
    m = begin()
    t = watch(m, 1.1, (0, 0))
    for _ in range(2):
        t += 0.1
        state(m, t)
        see(m, t, (0.9, 0))
    assert m.find(1).x == 0
