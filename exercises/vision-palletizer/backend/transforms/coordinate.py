"""
Coordinate Transformations
=========================

Transform coordinates between camera frame and robot base frame.

Refer to the README for camera mounting specifications.
"""

from typing import Optional

import numpy as np

# Camera mounting specification in the robot base frame (mm and degrees).
CAMERA_POSITION_MM = np.array([500.0, 300.0, 800.0], dtype=float)
CAMERA_ORIENTATION_DEG = (15.0, -10.0, 45.0)  # (roll, pitch, yaw)


def build_rotation_matrix(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """
    Build a 3x3 rotation matrix from Roll-Pitch-Yaw (Euler) angles.
    
    Args:
        roll: Rotation about X-axis in radians
        pitch: Rotation about Y-axis in radians
        yaw: Rotation about Z-axis in radians
    
    Returns:
        3x3 rotation matrix
    """
    cr, sr = np.cos(roll), np.sin(roll)
    cp, sp = np.cos(pitch), np.sin(pitch)
    cy, sy = np.cos(yaw), np.sin(yaw)

    rx = np.array(
        [
            [1.0, 0.0, 0.0],
            [0.0, cr, -sr],
            [0.0, sr, cr],
        ],
        dtype=float,
    )
    ry = np.array(
        [
            [cp, 0.0, sp],
            [0.0, 1.0, 0.0],
            [-sp, 0.0, cp],
        ],
        dtype=float,
    )
    rz = np.array(
        [
            [cy, -sy, 0.0],
            [sy, cy, 0.0],
            [0.0, 0.0, 1.0],
        ],
        dtype=float,
    )

    # Intrinsic Z -> Y -> X composition post-multiplies each subsequent axis rotation.
    return rz @ ry @ rx


def _validate_point_3d(point: np.ndarray, name: str) -> np.ndarray:
    """Validate and coerce a 3D point to a (3,) float64 array."""
    pt = np.asarray(point, dtype=float)
    if pt.shape != (3,):
        raise ValueError(f"{name} must have shape (3,), got {pt.shape}")
    return pt


def _camera_to_robot_transform() -> np.ndarray:
    """Build the 4x4 camera-to-robot homogeneous transform from mounting specs."""
    roll, pitch, yaw = np.deg2rad(CAMERA_ORIENTATION_DEG)
    rotation = build_rotation_matrix(roll, pitch, yaw)
    return build_homogeneous_transform(rotation, CAMERA_POSITION_MM)


def camera_to_robot(point_camera: np.ndarray) -> np.ndarray:
    """
    Transform a point from camera frame to robot base frame.
    
    Args:
        point_camera: [x, y, z] coordinates in camera frame (mm)
    
    Returns:
        [x, y, z] coordinates in robot base frame (mm)
    """
    pt = _validate_point_3d(point_camera, "point_camera")
    transform = _camera_to_robot_transform()
    point_h = np.array([pt[0], pt[1], pt[2], 1.0], dtype=float)
    return (transform @ point_h)[:3]


def robot_to_camera(point_robot: np.ndarray) -> np.ndarray:
    """
    Transform a point from robot base frame to camera frame.
    
    Args:
        point_robot: [x, y, z] coordinates in robot base frame (mm)
    
    Returns:
        [x, y, z] coordinates in camera frame (mm)
    """
    pt = _validate_point_3d(point_robot, "point_robot")
    inv_transform = build_inverse_transform(_camera_to_robot_transform())
    point_h = np.array([pt[0], pt[1], pt[2], 1.0], dtype=float)
    return (inv_transform @ point_h)[:3]


def camera_yaw_to_robot_yaw(yaw_deg: float) -> float:
    """
    Convert a detected box yaw (camera frame) to a rotation about base Z.

    The camera's yaw 0 is the reference: a box at yaw 0 is squared to the
    default tool orientation. The camera's optical axis is tilted from base Z,
    so the box's x-axis is projected into the base XY plane rather than the
    yaw being added directly.

    Args:
        yaw_deg: Box rotation about camera Z (degrees)

    Returns:
        Rotation about base Z relative to yaw 0, in radians, in (-pi, pi]
    """
    yaw = float(yaw_deg)
    if not np.isfinite(yaw):
        raise ValueError(f"yaw_deg must be finite, got {yaw_deg}")
    if yaw == 0.0:
        return 0.0

    rotation = build_rotation_matrix(*np.deg2rad(CAMERA_ORIENTATION_DEG))

    def plane_angle(angle_deg: float) -> float:
        rad = np.deg2rad(angle_deg)
        axis = rotation @ np.array([np.cos(rad), np.sin(rad), 0.0])
        return float(np.arctan2(axis[1], axis[0]))

    return fold_symmetric_yaw(plane_angle(yaw) - plane_angle(0.0), 2.0 * np.pi)


def fold_symmetric_yaw(yaw_rad: float, period_rad: float) -> float:
    """
    Fold a yaw into (-period/2, period/2] using the box's rotational symmetry.

    A rectangular box looks the same every pi, a square one every pi/2, so the
    smallest equivalent wrist turn is used.

    Args:
        yaw_rad: Yaw in radians
        period_rad: Symmetry period in radians (> 0)

    Returns:
        Equivalent yaw in radians
    """
    period = float(period_rad)
    if not np.isfinite(period) or period <= 0.0:
        raise ValueError(f"period_rad must be a positive finite number, got {period_rad}")
    yaw = float(yaw_rad)
    return yaw - period * float(np.ceil(yaw / period - 0.5))


def _rotvec_to_matrix(rotvec: np.ndarray) -> np.ndarray:
    """Axis-angle rotation vector to 3x3 matrix (Rodrigues)."""
    angle = float(np.linalg.norm(rotvec))
    if angle < 1e-12:
        return np.eye(3)
    kx, ky, kz = rotvec / angle
    skew = np.array([[0.0, -kz, ky], [kz, 0.0, -kx], [-ky, kx, 0.0]])
    return np.eye(3) + np.sin(angle) * skew + (1.0 - np.cos(angle)) * (skew @ skew)


def _matrix_to_rotvec(rotation: np.ndarray) -> np.ndarray:
    """3x3 matrix to axis-angle rotation vector with angle in [0, pi]."""
    cos_angle = np.clip((np.trace(rotation) - 1.0) / 2.0, -1.0, 1.0)
    angle = float(np.arccos(cos_angle))
    if angle < 1e-12:
        return np.zeros(3)

    antisym = np.array(
        [
            rotation[2, 1] - rotation[1, 2],
            rotation[0, 2] - rotation[2, 0],
            rotation[1, 0] - rotation[0, 1],
        ]
    )
    if angle < np.pi - 1e-3:
        return antisym / (2.0 * np.sin(angle)) * angle

    # Every downward tool pose sits here, where sin(angle) ~ 0 makes the
    # antisymmetric form unusable; recover the axis from the symmetric part.
    sym = (rotation + rotation.T) / 2.0
    outer = (sym - cos_angle * np.eye(3)) / (1.0 - cos_angle)
    i = int(np.argmax(np.diag(outer)))
    axis = outer[:, i] / np.sqrt(outer[i, i])
    axis /= np.linalg.norm(axis)
    if axis @ antisym < 0.0:
        axis = -axis
    return axis * angle


def yawed_orientation(rotvec, yaw_rad: float) -> np.ndarray:
    """
    Rotate a tool orientation about base Z, keeping its tool axis direction.

    Adding the yaw to the rz component instead would tilt a downward tool,
    because a downward pose is a pi rotation about a horizontal axis.

    Args:
        rotvec: [rx, ry, rz] tool orientation (axis-angle, radians)
        yaw_rad: Rotation about base Z (radians)

    Returns:
        [rx, ry, rz] of Rz(yaw) @ R(rotvec); the input unchanged when yaw is 0
    """
    vec = np.asarray(rotvec, dtype=float)
    if vec.shape != (3,) or not np.all(np.isfinite(vec)):
        raise ValueError(f"rotvec must be 3 finite numbers, got {rotvec}")
    if float(yaw_rad) == 0.0:
        return vec.copy()
    rotation = build_rotation_matrix(0.0, 0.0, float(yaw_rad)) @ _rotvec_to_matrix(vec)
    return _matrix_to_rotvec(rotation)


def yaw_about_base_z(base_rotvec, rotvec, tilt_tol_rad: float = 1e-5) -> Optional[float]:
    """
    Yaw that turns base_rotvec into rotvec about base Z, or None if the two
    differ by more than a rotation about base Z (the tool axis also tilted).

    Returns:
        Yaw in radians, in (-pi, pi], or None
    """
    base = _rotvec_to_matrix(np.asarray(base_rotvec, dtype=float))
    target = _rotvec_to_matrix(np.asarray(rotvec, dtype=float))
    relative = target @ base.T
    tilt = float(np.arccos(np.clip(relative[2, 2], -1.0, 1.0)))
    if tilt > tilt_tol_rad:
        return None
    return float(np.arctan2(relative[1, 0], relative[0, 0]))


def orientation_delta_rad(rotvec_a, rotvec_b) -> float:
    """
    Angle of the rotation between two orientations, in radians [0, pi].

    Compared as matrices because near pi a rotation vector and its negation
    are the same orientation.
    """
    a = _rotvec_to_matrix(np.asarray(rotvec_a, dtype=float))
    b = _rotvec_to_matrix(np.asarray(rotvec_b, dtype=float))
    cos_angle = np.clip((np.trace(a.T @ b) - 1.0) / 2.0, -1.0, 1.0)
    return float(np.arccos(cos_angle))


def build_homogeneous_transform(
    rotation: np.ndarray,
    translation: np.ndarray,
) -> np.ndarray:
    """
    Build a 4x4 homogeneous transformation matrix.
    
    Args:
        rotation: 3x3 rotation matrix
        translation: 3x1 or (3,) translation vector
    
    Returns:
        4x4 homogeneous transformation matrix
    """
    rot = np.asarray(rotation, dtype=float)
    trans = np.asarray(translation, dtype=float)

    if rot.shape != (3, 3):
        raise ValueError(f"rotation must have shape (3, 3), got {rot.shape}")
    if trans.shape not in {(3,), (3, 1)}:
        raise ValueError(
            f"translation must have shape (3,) or (3, 1), got {trans.shape}"
        )

    transform = np.eye(4, dtype=float)
    transform[:3, :3] = rot
    transform[:3, 3] = trans.reshape(3)
    return transform

def build_inverse_transform(transform: np.ndarray) -> np.ndarray:
    """
    Invert a 4x4 rigid homogeneous transformation matrix.

    Args:
        transform: 4x4 homogeneous transformation matrix with orthonormal 3x3 rotation block

    Returns:
        4x4 inverse homogeneous transformation matrix
    """
    mat = np.asarray(transform, dtype=float)
    if mat.shape != (4, 4):
        raise ValueError(f"transform must have shape (4, 4), got {mat.shape}")
    if not np.allclose(mat[3, :], [0.0, 0.0, 0.0, 1.0], atol=1e-9):
        raise ValueError(f"transform bottom row must be [0, 0, 0, 1], got {mat[3, :]}")

    rot = mat[:3, :3]
    if not np.allclose(rot @ rot.T, np.eye(3), atol=1e-6):
        raise ValueError("transform rotation block must be orthonormal")

    # Closed-form rigid inverse avoids general matrix inversion error: T^-1 = [[R^T, -R^T t], [0, 1]].
    rot_inv = rot.T
    trans_inv = -(rot_inv @ mat[:3, 3])
    return build_homogeneous_transform(rot_inv, trans_inv)
