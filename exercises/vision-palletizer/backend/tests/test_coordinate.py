"""Tests for coordinate transformation builders. Run with: pytest tests/test_coordinate.py -v"""

import numpy as np
import pytest

from transforms.coordinate import (
    CAMERA_ORIENTATION_DEG,
    CAMERA_POSITION_MM,
    build_homogeneous_transform,
    build_inverse_transform,
    build_rotation_matrix,
    camera_to_robot,
    camera_yaw_to_robot_yaw,
    fold_symmetric_yaw,
    orientation_delta_rad,
    robot_to_camera,
    yaw_about_base_z,
    yawed_orientation,
)


def _rotvec_matrix(rotvec) -> np.ndarray:
    """Independent Rodrigues reference for checking orientations."""
    vec = np.asarray(rotvec, dtype=float)
    angle = np.linalg.norm(vec)
    if angle < 1e-12:
        return np.eye(3)
    kx, ky, kz = vec / angle
    k = np.array([[0.0, -kz, ky], [kz, 0.0, -kx], [-ky, kx, 0.0]])
    return np.eye(3) + np.sin(angle) * k + (1.0 - np.cos(angle)) * (k @ k)


class TestBuildRotationMatrix:
    def test_zero_angles_return_float_identity(self):
        rot = build_rotation_matrix(0, 0, 0)
        assert rot.shape == (3, 3)
        assert rot.dtype == np.float64
        np.testing.assert_allclose(rot, np.eye(3), atol=1e-12)

    def test_single_axis_90_degree_rotations(self):
        half_pi = np.pi / 2.0

        # +90 deg about X maps +Y -> +Z and +Z -> -Y
        rx = build_rotation_matrix(roll=half_pi, pitch=0.0, yaw=0.0)
        np.testing.assert_allclose(rx @ np.array([0.0, 1.0, 0.0]), [0.0, 0.0, 1.0], atol=1e-12)
        np.testing.assert_allclose(rx @ np.array([0.0, 0.0, 1.0]), [0.0, -1.0, 0.0], atol=1e-12)

        # +90 deg about Y maps +Z -> +X and +X -> -Z
        ry = build_rotation_matrix(roll=0.0, pitch=half_pi, yaw=0.0)
        np.testing.assert_allclose(ry @ np.array([0.0, 0.0, 1.0]), [1.0, 0.0, 0.0], atol=1e-12)
        np.testing.assert_allclose(ry @ np.array([1.0, 0.0, 0.0]), [0.0, 0.0, -1.0], atol=1e-12)

        # +90 deg about Z maps +X -> +Y and +Y -> -X
        rz = build_rotation_matrix(roll=0.0, pitch=0.0, yaw=half_pi)
        np.testing.assert_allclose(rz @ np.array([1.0, 0.0, 0.0]), [0.0, 1.0, 0.0], atol=1e-12)
        np.testing.assert_allclose(rz @ np.array([0.0, 1.0, 0.0]), [-1.0, 0.0, 0.0], atol=1e-12)

    def test_intrinsic_zyx_order_distinct_from_xyz(self):
        half_pi = np.pi / 2.0
        # For R = Rz(90) @ Ry(90) @ Rx(0):
        # Ry(90) @ [1, 0, 0] = [0, 0, -1], then Rz(90) @ [0, 0, -1] = [0, 0, -1].
        # Reversed order (Ry @ Rz) would give [0, 1, 0].
        rot = build_rotation_matrix(roll=0.0, pitch=half_pi, yaw=half_pi)
        np.testing.assert_allclose(rot @ np.array([1.0, 0.0, 0.0]), [0.0, 0.0, -1.0], atol=1e-12)

        # Also verify full three-axis composition against explicit Rz @ Ry @ Rx.
        roll, pitch, yaw = np.deg2rad([15.0, -10.0, 45.0])
        rx = build_rotation_matrix(roll, 0.0, 0.0)
        ry = build_rotation_matrix(0.0, pitch, 0.0)
        rz = build_rotation_matrix(0.0, 0.0, yaw)
        combined = build_rotation_matrix(roll, pitch, yaw)
        np.testing.assert_allclose(combined, rz @ ry @ rx, atol=1e-12)

    def test_rotation_orthogonality_and_determinant(self):
        # camera orientation
        roll, pitch, yaw = np.deg2rad([15.0, -10.0, 45.0])
        rot = build_rotation_matrix(roll, pitch, yaw)

        assert rot.shape == (3, 3)
        np.testing.assert_allclose(rot @ rot.T, np.eye(3), atol=1e-12)
        assert np.isclose(np.linalg.det(rot), 1.0, atol=1e-12)


class TestBuildHomogeneousTransform:
    def test_builds_4x4_from_1d_translation(self):
        rot = build_rotation_matrix(*np.deg2rad([15.0, -10.0, 45.0]))
        trans = np.array([500.0, 300.0, 800.0])

        transform = build_homogeneous_transform(rot, trans)

        assert transform.shape == (4, 4)
        assert transform.dtype == np.float64
        np.testing.assert_allclose(transform[:3, :3], rot)
        np.testing.assert_allclose(transform[:3, 3], trans)
        np.testing.assert_allclose(transform[3, :], [0.0, 0.0, 0.0, 1.0])

    def test_builds_4x4_from_column_translation_and_lists(self):
        rot = np.eye(3)
        trans_col = np.array([[500.0], [300.0], [800.0]])

        transform_col = build_homogeneous_transform(rot, trans_col)
        transform_list = build_homogeneous_transform(rot.tolist(), [500, 300, 800])

        np.testing.assert_allclose(transform_col[:3, 3], [500.0, 300.0, 800.0])
        np.testing.assert_allclose(transform_col, transform_list)

    def test_does_not_mutate_inputs_or_alias_memory(self):
        rot = np.eye(3)
        trans = np.array([1.0, 2.0, 3.0])
        rot_orig = rot.copy()
        trans_orig = trans.copy()

        transform = build_homogeneous_transform(rot, trans)
        rot[0, 0] = 99.0
        trans[0] = 99.0

        np.testing.assert_allclose(transform[:3, :3], rot_orig)
        np.testing.assert_allclose(transform[:3, 3], trans_orig)

    @pytest.mark.parametrize(
        "bad_rot",
        [
            np.eye(2),
            np.zeros((3, 4)),
            np.zeros((9,)),
        ],
    )
    def test_invalid_rotation_shape_raises(self, bad_rot):
        with pytest.raises(ValueError, match="rotation"):
            build_homogeneous_transform(bad_rot, np.zeros(3))

    @pytest.mark.parametrize(
        "bad_trans",
        [
            np.zeros((1, 3)),
            np.zeros((4,)),
            np.zeros((3, 2)),
            np.zeros((2,)),
        ],
    )
    def test_invalid_translation_shape_raises(self, bad_trans):
        with pytest.raises(ValueError, match="translation"):
            build_homogeneous_transform(np.eye(3), bad_trans)


class TestBuildInverseTransform:
    def test_inverse_cancels_forward_transform(self):
        rot = build_rotation_matrix(*np.deg2rad(CAMERA_ORIENTATION_DEG))
        transform = build_homogeneous_transform(rot, CAMERA_POSITION_MM)

        inv_transform = build_inverse_transform(transform)

        assert inv_transform.shape == (4, 4)
        assert inv_transform.dtype == np.float64
        np.testing.assert_allclose(transform @ inv_transform, np.eye(4), atol=1e-12)
        np.testing.assert_allclose(inv_transform @ transform, np.eye(4), atol=1e-12)
        np.testing.assert_allclose(inv_transform, np.linalg.inv(transform), atol=1e-12)

    def test_does_not_mutate_input(self):
        transform = build_homogeneous_transform(np.eye(3), [10.0, 20.0, 30.0])
        orig = transform.copy()

        _ = build_inverse_transform(transform)
        np.testing.assert_allclose(transform, orig)

    @pytest.mark.parametrize(
        "bad_transform",
        [
            np.eye(3),
            np.zeros((4, 3)),
            np.array(
                [
                    [1.0, 0.0, 0.0, 1.0],
                    [0.0, 1.0, 0.0, 2.0],
                    [0.0, 0.0, 1.0, 3.0],
                    [0.0, 0.0, 0.0, 2.0],
                ]
            ),
            build_homogeneous_transform(2.0 * np.eye(3), [1.0, 2.0, 3.0]),
        ],
    )
    def test_invalid_transform_raises(self, bad_transform):
        with pytest.raises(ValueError):
            build_inverse_transform(bad_transform)


class TestCameraAndRobotTransforms:
    def test_camera_origin_maps_to_mounting_position(self):
        robot_pt = camera_to_robot(np.array([0.0, 0.0, 0.0]))
        np.testing.assert_allclose(robot_pt, CAMERA_POSITION_MM, atol=1e-12)

    def test_mounting_position_maps_back_to_camera_origin(self):
        cam_pt = robot_to_camera(CAMERA_POSITION_MM)
        np.testing.assert_allclose(cam_pt, [0.0, 0.0, 0.0], atol=1e-12)

    def test_camera_to_robot_matches_rotation_plus_translation(self):
        rot = build_rotation_matrix(*np.deg2rad(CAMERA_ORIENTATION_DEG))
        for point in ([50.0, -30.0, 0.0], [120.0, 45.0, 100.0]):
            expected = rot @ np.array(point) + CAMERA_POSITION_MM
            actual = camera_to_robot(np.array(point))
            np.testing.assert_allclose(actual, expected, atol=1e-12)

    @pytest.mark.parametrize(
        "point_cam",
        [
            [50.0, -30.0, 0.0],
            [120.0, 45.0, 0.0],
            [-25.0, 80.0, 0.0],
            [90.0, -60.0, 250.0],
        ],
    )
    def test_round_trip_camera_robot_camera(self, point_cam):
        robot_pt = camera_to_robot(np.array(point_cam))
        recovered = robot_to_camera(robot_pt)
        np.testing.assert_allclose(recovered, point_cam, atol=1e-12)

    def test_round_trip_robot_camera_robot(self):
        point_robot = np.array([420.0, -180.0, 150.0])
        cam_pt = robot_to_camera(point_robot)
        recovered = camera_to_robot(cam_pt)
        np.testing.assert_allclose(recovered, point_robot, atol=1e-12)

    @pytest.mark.parametrize("bad_point", [[1.0, 2.0], [1.0, 2.0, 3.0, 4.0], [[1.0, 2.0, 3.0]]])
    def test_invalid_point_shape_raises(self, bad_point):
        with pytest.raises(ValueError, match="point_camera"):
            camera_to_robot(np.array(bad_point))
        with pytest.raises(ValueError, match="point_robot"):
            robot_to_camera(np.array(bad_point))


class TestCameraYawToRobotYaw:
    def test_zero_yaw_is_reference(self):
        assert camera_yaw_to_robot_yaw(0.0) == 0.0

    @pytest.mark.parametrize(
        "yaw_deg, expected_deg",
        [(15.0, 14.899), (-10.0, -9.735), (5.0, 4.924)],
    )
    def test_projects_through_camera_tilt(self, yaw_deg, expected_deg):
        # Camera Z is ~18 deg off base +Z, so the base-plane angle shrinks slightly but keeps its sign.
        assert np.isclose(np.degrees(camera_yaw_to_robot_yaw(yaw_deg)), expected_deg, atol=1e-3)

    def test_matches_hand_projection_of_box_x_axis(self):
        rot = build_rotation_matrix(*np.deg2rad(CAMERA_ORIENTATION_DEG))

        def plane_angle(deg):
            v = rot @ np.array([np.cos(np.radians(deg)), np.sin(np.radians(deg)), 0.0])
            return np.arctan2(v[1], v[0])

        assert np.isclose(camera_yaw_to_robot_yaw(37.0), plane_angle(37.0) - plane_angle(0.0), atol=1e-12)

    @pytest.mark.parametrize("bad_yaw", [float("nan"), float("inf")])
    def test_non_finite_yaw_raises(self, bad_yaw):
        with pytest.raises(ValueError, match="yaw_deg"):
            camera_yaw_to_robot_yaw(bad_yaw)


class TestFoldSymmetricYaw:
    @pytest.mark.parametrize(
        "yaw_deg, period_deg, expected_deg",
        [
            (0.0, 180.0, 0.0),
            (15.0, 180.0, 15.0),
            (100.0, 180.0, -80.0),
            (-100.0, 180.0, 80.0),
            (90.0, 180.0, 90.0),
            (-90.0, 180.0, 90.0),
            (50.0, 90.0, -40.0),
            (45.0, 90.0, 45.0),
            (-45.0, 90.0, 45.0),
            (190.0, 360.0, -170.0),
        ],
    )
    def test_folds_into_half_open_symmetric_range(self, yaw_deg, period_deg, expected_deg):
        folded = fold_symmetric_yaw(np.radians(yaw_deg), np.radians(period_deg))
        assert np.isclose(np.degrees(folded), expected_deg, atol=1e-9)

    @pytest.mark.parametrize("bad_period", [0.0, -np.pi, float("nan")])
    def test_invalid_period_raises(self, bad_period):
        with pytest.raises(ValueError, match="period"):
            fold_symmetric_yaw(0.1, bad_period)


class TestYawedOrientation:
    DOWN = [0.0, np.pi, 0.0]

    def test_zero_yaw_returns_input_unchanged(self):
        result = yawed_orientation(self.DOWN, 0.0)
        assert list(result) == self.DOWN

    @pytest.mark.parametrize("yaw_deg", [5.0, 14.899, -9.735, 45.0, 90.0, -90.0])
    def test_tool_stays_vertical_and_turns_about_base_z(self, yaw_deg):
        yaw = np.radians(yaw_deg)
        result = yawed_orientation(self.DOWN, yaw)
        rot = _rotvec_matrix(result)

        np.testing.assert_allclose(rot[:, 2], [0.0, 0.0, -1.0], atol=1e-9)
        expected_x = build_rotation_matrix(0.0, 0.0, yaw) @ np.array([-1.0, 0.0, 0.0])
        np.testing.assert_allclose(rot[:, 0], expected_x, atol=1e-9)
        assert np.isclose(np.linalg.norm(result), np.pi, atol=1e-9)

    def test_adding_yaw_to_rz_would_tilt_the_tool(self):
        # The naive alternative this function replaces: tool Z leaves vertical.
        naive = _rotvec_matrix([0.0, np.pi, np.radians(15.0)])
        assert not np.allclose(naive[:, 2], [0.0, 0.0, -1.0], atol=1e-3)

    @pytest.mark.parametrize(
        "base",
        [[2.019, -2.407, 0.0], [0.3, -0.2, 0.5], [0.0, 0.0, 0.0], [0.0, np.pi - 1e-5, 0.0]],
    )
    def test_general_orientation_is_premultiplied_by_rz(self, base):
        yaw = np.radians(30.0)
        result = yawed_orientation(base, yaw)
        expected = build_rotation_matrix(0.0, 0.0, yaw) @ _rotvec_matrix(base)
        np.testing.assert_allclose(_rotvec_matrix(result), expected, atol=1e-9)
        assert np.linalg.norm(result) <= np.pi + 1e-9

    @pytest.mark.parametrize("bad_rotvec", [[0.0, np.pi], [0.0, np.pi, 0.0, 0.0], [0.0, float("nan"), 0.0]])
    def test_invalid_rotvec_raises(self, bad_rotvec):
        with pytest.raises(ValueError, match="rotvec"):
            yawed_orientation(bad_rotvec, 0.1)


class TestYawAboutBaseZ:
    DOWN = [0.0, np.pi, 0.0]

    @pytest.mark.parametrize("yaw_deg", [0.0, 9.7, -9.735, 45.0, -90.0])
    def test_recovers_yaw_applied_by_yawed_orientation(self, yaw_deg):
        turned = yawed_orientation(self.DOWN, np.radians(yaw_deg))
        assert np.degrees(yaw_about_base_z(self.DOWN, turned)) == pytest.approx(yaw_deg, abs=1e-6)

    def test_sign_flipped_pi_rotvec_is_zero_yaw(self):
        assert yaw_about_base_z(self.DOWN, [0.0, -np.pi, 0.0]) == pytest.approx(0.0, abs=1e-9)

    def test_tilted_orientation_is_not_a_pure_yaw(self):
        assert yaw_about_base_z(self.DOWN, [0.0, np.pi, 0.26]) is None


class TestOrientationDelta:
    def test_identical_and_sign_flipped_pi_rotvecs_have_zero_delta(self):
        assert orientation_delta_rad([0.0, np.pi, 0.0], [0.0, np.pi, 0.0]) == pytest.approx(0.0, abs=1e-6)
        assert orientation_delta_rad([0.0, np.pi, 0.0], [0.0, -np.pi, 0.0]) == pytest.approx(0.0, abs=1e-6)

    @pytest.mark.parametrize("yaw_deg", [0.5, 10.0, 90.0, 180.0])
    def test_delta_equals_applied_yaw(self, yaw_deg):
        base = [0.0, np.pi, 0.0]
        turned = yawed_orientation(base, np.radians(yaw_deg))
        assert np.degrees(orientation_delta_rad(base, turned)) == pytest.approx(yaw_deg, abs=1e-6)
