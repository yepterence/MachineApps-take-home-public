"""Tests for coordinate transformation builders. Run with: pytest tests/test_coordinate.py -v"""

import numpy as np
import pytest

from transforms.coordinate import (
    build_homogeneous_transform,
    build_rotation_matrix,
)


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
