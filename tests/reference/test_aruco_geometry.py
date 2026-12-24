import sys

import cv2
import numpy as np
import pytest

import edra_pytest

sys.path.insert(0, str(edra_pytest.repo_root() / 'src/aruco_perception'))
from aruco_perception.geometry import object_corners, pose_candidates


def test_metric_pose_from_calibrated_projection():
    matrix = np.array([[700.0, 0, 320], [0, 700, 240], [0, 0, 1]])
    rotation = np.array([3.0, 0.1, 0.05])
    translation = np.array([0.1, -0.2, 2.0])
    corners = cv2.projectPoints(object_corners(0.5), rotation, translation, matrix, np.zeros(5))[0].reshape(4, 2)
    candidates = pose_candidates(corners, 0.5, matrix, np.zeros(5))
    assert candidates and candidates[0][0] < 1e-5
    assert np.allclose(candidates[0][2], translation, atol=1e-5)
    expected_r = cv2.Rodrigues(rotation)[0]
    recovered_r = cv2.Rodrigues(candidates[0][1])[0]
    assert np.allclose(recovered_r, expected_r, atol=1e-4)
    from aruco_perception.geometry import quaternion_from_matrix

    quat = quaternion_from_matrix(recovered_r)
    assert np.isclose(np.linalg.norm(quat), 1.0, atol=1e-9)


def _rotation_from_xyzw(q):
    x, y, z, w = q
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ],
        dtype=np.float64,
    )


@pytest.mark.parametrize(
    'vehicle,expected_optical_z_body,expected_marker_body_z',
    [
        ('gz_x500_mono_cam', [1.0, 0.0, 0.0], 0.002),
        ('gz_x500_mono_cam_down', [0.0, 0.0, -1.0], -2.14),
        ('gz_x500_depth', [1.0, 0.0, 0.0], 0.02078),
    ],
)
def test_camera_mount_basis_directions_and_body_pose_transforms(
    vehicle, expected_optical_z_body, expected_marker_body_z
):
    from geometry_msgs.msg import Pose, TransformStamped
    from tf2_geometry_msgs import do_transform_pose

    import yamlio
    from aruco_perception.geometry import quaternion_from_matrix

    cameras = yamlio.load_unique((edra_pytest.repo_root() / 'src/reference_missions/config/cameras.yaml').read_text())
    extrinsics = cameras[vehicle]
    t_bo = np.array(extrinsics['translation'], dtype=np.float64)
    q_bo = np.array(extrinsics['rotation_xyzw'], dtype=np.float64)
    assert np.isclose(np.linalg.norm(q_bo), 1.0, atol=1e-6)
    r_bo = _rotation_from_xyzw(q_bo)
    # Optical +X points right -> body -Y; optical +Z aligns with vehicle-specific mount axis.
    assert np.allclose(r_bo[:, 0], [0.0, -1.0, 0.0], atol=1e-4)
    assert np.allclose(r_bo[:, 2], expected_optical_z_body, atol=2e-4)

    # Project a non-identity optical marker pose (2 m along optical +Z) and transform back to body frame.
    matrix = np.array([[700.0, 0.0, 320.0], [0.0, 700.0, 240.0], [0.0, 0.0, 1.0]])
    rvec_opt = np.array([0.25, -0.35, 0.6])
    tvec_opt = np.array([0.0, 0.0, 2.0])
    corners = cv2.projectPoints(object_corners(0.5), rvec_opt, tvec_opt, matrix, np.zeros(5))[0].reshape(4, 2)
    candidates = pose_candidates(corners, 0.5, matrix, np.zeros(5))
    assert candidates
    r_opt = cv2.Rodrigues(candidates[0][1])[0]
    t_opt = candidates[0][2]
    q_opt = quaternion_from_matrix(r_opt)

    pose = Pose()
    pose.position.x, pose.position.y, pose.position.z = map(float, t_opt)
    pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = q_opt
    tf = TransformStamped()
    tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z = map(float, t_bo)
    tf.transform.rotation.x, tf.transform.rotation.y, tf.transform.rotation.z, tf.transform.rotation.w = map(
        float, q_bo
    )

    body_pose = do_transform_pose(pose, tf)
    body_pos = np.array([body_pose.position.x, body_pose.position.y, body_pose.position.z])
    expected_pos = r_bo @ tvec_opt + t_bo
    assert np.allclose(body_pos, expected_pos, atol=1e-3)
    if vehicle == 'gz_x500_mono_cam_down':
        assert np.isclose(body_pos[2], expected_marker_body_z, atol=1e-3)
    else:
        assert np.isclose(body_pos[0], 2.0 + t_bo[0], atol=1e-3)
        assert np.isclose(body_pos[2], expected_marker_body_z, atol=1e-3)

    r_body_actual = _rotation_from_xyzw(
        [
            body_pose.orientation.x,
            body_pose.orientation.y,
            body_pose.orientation.z,
            body_pose.orientation.w,
        ]
    )
    r_body_expected = r_bo @ cv2.Rodrigues(rvec_opt)[0]
    angle_err = np.arccos(np.clip((np.trace(r_body_actual.T @ r_body_expected) - 1.0) / 2.0, -1.0, 1.0))
    assert angle_err < 1e-3


@pytest.mark.parametrize('size,distortion', [(float('nan'), np.zeros(5)), (0.5, np.full(5, float('nan')))])
def test_nonfinite_calibration_is_rejected(size, distortion):
    with pytest.raises(ValueError, match='calibration'):
        pose_candidates(np.zeros((4, 2)), size, np.eye(3), distortion)


def test_pose_is_the_best_fit_to_the_corners():
    """The reported uncertainty is that of a least-squares fit; the closed-form pose is not one."""
    matrix = np.array([[270.0, 0, 320], [0, 270, 180], [0, 0, 1]])
    rotation, translation = np.array([2.4, 0.3, 0.6]), np.array([0.2, -0.1, 1.2])
    corners = cv2.projectPoints(object_corners(0.5), rotation, translation, matrix, np.zeros(5))[0].reshape(4, 2)
    corners += np.array([[0.4, -0.3], [-0.2, 0.5], [0.3, 0.4], [-0.5, -0.1]])
    _, found_rotation, found_translation = pose_candidates(corners, 0.5, matrix, np.zeros(5))[0]

    def error(change):
        projected = cv2.projectPoints(
            object_corners(0.5), found_rotation + change[:3], found_translation + change[3:], matrix, np.zeros(5)
        )[0].reshape(4, 2)
        return np.sum((projected - corners) ** 2)

    for axis in range(6):
        for step in (-0.002, 0.002):
            assert error(np.eye(6)[axis] * step) > error(np.zeros(6)), axis
