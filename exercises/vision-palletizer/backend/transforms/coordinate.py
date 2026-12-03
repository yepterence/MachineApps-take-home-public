"""
Coordinate Transformations
=========================

Transform coordinates between camera frame and robot base frame.

Refer to the README for camera mounting specifications.
"""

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
