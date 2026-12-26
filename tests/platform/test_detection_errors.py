"""Feed the relay transform the same image more than once, as in an offline replay."""

import math

import numpy as np
import pytest
from vision_msgs.msg import Detection3DArray

from camera_tools.detections import check_detection, make_detection, orientation_known
from detection_errors import apply_errors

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


def test_seed_replays_the_same_wrong_sightings_even_when_split_across_images():
    def wrong(seed, seen, count):
        plan = {'kind': 'drop', 'share': 0.25, 'seed': seed}
        out, changes = apply_errors(image(count), plan, seen, 0)
        assert len(out.detections) + len(changes) == count
        return changes

    first = wrong(12, 0, 50)
    assert first == wrong(12, 0, 17) + wrong(12, 17, 33)
    assert first and first != wrong(13, 0, 50)


def test_offsets_alternate_and_bursts_count_sightings_not_empty_images():
    plan = {'kind': 'offset', 'x_m': 0.5, 'every': 2}
    msg = image(4)
    out, changes = apply_errors(msg, plan, 0, 0)
    assert changes == [(2, 0.5), (4, 0.5)]
    assert [d.bbox.center.position.x for d in out.detections] == [1, 1.5, 1, 1.5]
    assert msg == image(4)
    assert apply_errors(image(0), plan, 1, 0)[1] == []
    assert apply_errors(msg, dict(plan, every=100, burst=2), 97, 0)[1] == [(99, 0.5), (100, 0.5)]


@pytest.mark.parametrize('kind,params,dx', [('duplicate', {'x_m': -0.5}, -0.5), ('drift', {'x_m_s': 0.1}, 0.2)])
def test_time_window_and_preservation_of_detection_data(kind, params, dx):
    plan = {'kind': kind, 'between_s': [1, 4], **params}
    msg = image()
    for t in (0, 4):
        assert apply_errors(msg, plan, 0, t) == (msg, [])
    out, changes = apply_errors(msg, plan, 0, 3)
    assert changes == [(1, dx)]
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
    out, changes = apply_errors(image(), {'kind': 'no_orientation'}, 0, 0)
    assert changes == [(1, 0)]
    pad = out.detections[0]
    check_detection(pad)
    assert not orientation_known(pad)
    assert math.isnan(pad.bbox.center.orientation.w)
    assert pad.bbox.center.position.x == 1
    assert np.array_equal(pad.results[0].pose.covariance.reshape(6, 6)[:3, :3], np.eye(3))


def test_a_box_without_class_hypotheses_still_moves_by_the_logged_amount():
    msg = image()
    msg.detections[0].results.clear()
    out, changes = apply_errors(msg, {'kind': 'offset', 'x_m': 0.5}, 0, 0)
    assert changes == [(1, 0.5)]
    assert out.detections[0].bbox.center.position.x == 1.5
