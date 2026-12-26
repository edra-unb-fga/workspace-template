"""Feed the relay transform the same image more than once, as in an offline replay."""

import math

import numpy as np
import pytest
from vision_msgs.msg import Detection3DArray

from camera_tools.detections import check_detection, make_detection, orientation_known
from detection_errors import Errors, apply_errors

pytestmark = pytest.mark.core


def image(count=1):
    msg = Detection3DArray()
    msg.header.stamp.sec = 42
    msg.header.frame_id = 'optical'
    for _ in range(count):
        pad = make_detection('pad', 0.7, [1, 2, 3], np.eye(6), orientation=(0, 0, 0, 1))
        pad.header = msg.header
        msg.detections.append(pad)
    return msg


def at(seconds, count=1):
    msg = image(count)
    msg.header.stamp.sec = seconds
    return msg


def test_the_same_seed_gives_the_same_errors_and_another_one_does_not():
    def wrong(seed):
        plan = {'kind': 'drop', 'share': 0.25, 'seed': seed}
        errors = Errors(plan, str)
        return [errors.change(at(t, 2))[1] for t in range(50)]

    assert wrong(12) == wrong(12) != wrong(13)
    # Each marker of an image has its own luck.
    assert {len(changes) for changes in wrong(12)} == {0, 1, 2}


def test_every_second_image_changes_whatever_number_of_markers_it_shows():
    plan = {'kind': 'offset', 'x_m': 0.5, 'every': 2}
    for count in (1, 2, 3):
        errors = Errors(plan, str)
        places = [[d.bbox.center.position.x for d in errors.change(at(t, count))[0].detections] for t in range(4)]
        assert places == [[1] * count, [1.5] * count] * 2


def test_bursts_count_images_that_show_something():
    plan = {'kind': 'offset', 'x_m': 0.5, 'every': 100, 'burst': 2}
    errors = Errors(plan, str)
    changed = []
    for t in range(200):
        changes = errors.change(at(t, t % 2))[1]
        if changes:
            changed.append(errors.number)
    assert changed == [99, 100]


def test_times_count_from_the_first_sighting_and_not_from_the_start_on_the_ground():
    errors = Errors({'kind': 'offset', 'x_m': 0.5, 'between_s': [2, 4]}, str)
    seen = [t for t in range(30) if errors.change(at(t, int(t >= 20)))[1]]
    assert seen == [22, 23]


def test_when_image_time_goes_back_the_errors_go_on_and_say_so():
    said = []
    errors = Errors({'kind': 'offset', 'x_m': 0.5, 'every': 2}, said.append)
    changed = [bool(errors.change(at(t))[1]) for t in (100, 101, 102, 5, 6, 7)]
    assert changed == [False, True, False, False, True, False]
    assert sum('went back by 97.00 s' in text for text in said) == 1


def test_a_window_that_changed_nothing_is_reported_once():
    said = []
    errors = Errors({'kind': 'drop', 'between_s': [2, 5]}, said.append)
    for t in (10, 16, 17):
        errors.change(at(t))
    assert [text for text in said if 'no sighting was changed' in text] == [
        'between_s is over and no sighting was changed'
    ]


@pytest.mark.parametrize('kind,params,dx', [('duplicate', {'x_m': -0.5}, -0.5), ('drift', {'x_m_s': 0.1}, 0.2)])
def test_time_window_and_preservation_of_detection_data(kind, params, dx):
    plan = {'kind': kind, 'between_s': [1, 4], **params}
    msg = image()
    for t in (0, 4):
        assert apply_errors(msg, plan, 1, t) == (msg, [])
    out, changes = apply_errors(msg, plan, 1, 3)
    assert changes == [(0, dx)]
    assert out.header == msg.header
    if kind == 'duplicate':
        assert out.detections[:-1] == msg.detections
    changed = out.detections[-1]
    check_detection(changed)
    assert changed.header == msg.header
    assert changed.bbox.center.position.x == 1 + dx
    before, after = msg.detections[0].results[0], changed.results[0]
    assert after.hypothesis == before.hypothesis
    assert np.array_equal(before.pose.covariance, after.pose.covariance)


def test_unknown_orientation_keeps_position_and_its_uncertainty():
    out, changes = apply_errors(image(), {'kind': 'no_orientation'}, 1, 0)
    assert changes == [(0, 0)]
    pad = out.detections[0]
    check_detection(pad)
    assert not orientation_known(pad)
    assert math.isnan(pad.bbox.center.orientation.w)
    assert pad.bbox.center.position.x == 1
    assert np.array_equal(pad.results[0].pose.covariance.reshape(6, 6)[:3, :3], np.eye(3))


def test_a_box_without_class_hypotheses_still_moves_by_the_logged_amount():
    msg = image()
    msg.detections[0].results.clear()
    out, changes = apply_errors(msg, {'kind': 'offset', 'x_m': 0.5}, 1, 0)
    assert changes == [(0, 0.5)]
    assert out.detections[0].bbox.center.position.x == 1.5
