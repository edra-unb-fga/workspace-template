"""One image should count for just one reporting interval."""

from types import SimpleNamespace
from unittest.mock import Mock

from pad_watch.front_camera import FrontCamera


def test_camera_reports_only_new_images():
    camera = SimpleNamespace(images=0, working=Mock(), view=Mock())
    FrontCamera.image(camera, None)
    FrontCamera.report(camera)
    FrontCamera.report(camera)
    assert [call.args[0].data for call in camera.working.publish.call_args_list] == [True, False]
    signs = [call.args[0].markers[0] for call in camera.view.publish.call_args_list]
    assert [sign.text for sign in signs] == ['front camera works', 'NO FRONT IMAGE']
    assert all(sign.lifetime.sec == 1 for sign in signs)
