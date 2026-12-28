"""One image should count for just one reporting interval."""

from types import SimpleNamespace
from unittest.mock import Mock

from pad_watch.front_camera import FrontCamera


def test_camera_reports_only_new_images():
    camera = SimpleNamespace(images=0, working=Mock())
    FrontCamera.image(camera, None)
    FrontCamera.report(camera)
    FrontCamera.report(camera)
    assert [call.args[0].data for call in camera.working.publish.call_args_list] == [True, False]
