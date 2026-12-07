"""
Motion Controller
================

Implements robot motion commands for pick and place operations.
"""

import logging
import math
import threading
import time
from typing import Callable, Optional, Sequence
import numpy as np

from transforms.coordinate import orientation_delta_rad, yaw_about_base_z

from .connection import RobotConnection

logger = logging.getLogger(__name__)


class MotionController:
    """
    Controls robot motion for palletizing operations.
    
    Coordinates:
    - All positions are in meters
    - All orientations are in radians (axis-angle representation for UR)
    """
    
    # Safety parameters
    MIN_APPROACH_HEIGHT_OFFSET = 0.050  # 50mm minimum spec clearance
    APPROACH_HEIGHT_OFFSET = 0.100      # 100mm above pick/place position
    DEFAULT_VELOCITY = 0.5              # m/s
    DEFAULT_ACCELERATION = 0.5          # m/s²
    DEFAULT_JOINT_VELOCITY = 1.0        # rad/s
    DEFAULT_JOINT_ACCELERATION = 1.0    # rad/s²
    LINEAR_XY_TOLERANCE_M = 1e-3        # 1mm max lateral delta for strict vertical moveL
    LINEAR_ROT_TOLERANCE_RAD = math.radians(0.5)  # max tool rotation during a vertical moveL
    WRIST_YAW_MIN_RAD = 1e-6            # below this a target is treated as unyawed
    DEFAULT_ORIENTATION = [2.019, -2.407, 0.0] # orientation confirmed from ursim
    HOME_JOINTS = [-0.0873, -1.7453, -1.5708, -1.396263, 1.5708, 0.0873] # derived from ursim joint
    STOP_JOINT_DECELERATION = 2.0       # rad/s², stopJ (ur_rtde default)
    STOP_LINEAR_DECELERATION = 10.0     # m/s², stopL (ur_rtde default)
    ASYNC_POLL_S = 0.01                 # progress polling interval for async moves
    ASYNC_MOVE_TIMEOUT_S = 120.0        # backstop if the controller never reports completion
    def __init__(self, connection: RobotConnection):
        """
        Initialize motion controller.
        
        Args:
            connection: Active robot connection instance.
        """
        self.connection = connection
        self._gripper_closed = False
        self._mock_tcp_pose: Optional[list[float]] = None
        self._stop_requested = threading.Event()

    def stop_motion(self) -> None:
        """
        Halt the in-flight move (stopJ/stopL) and refuse further moves until
        clear_stop(). Safe to call from any thread; the halt itself is issued by
        the thread running the move.
        """
        self._stop_requested.set()
        logger.warning("Motion stop requested")

    def clear_stop(self) -> None:
        """Allow moves again after stop_motion()."""
        self._stop_requested.clear()

    def _get_actual_q_safe(self) -> Optional[list[float]]:
        """
        Read actual joint positions for diagnostics.

        Returns:
            Joint angles in radians, or None if they cannot be read.
        """
        try:
            return list(self.connection.get_joint_positions())
        except Exception as exc:
            logger.warning("Could not read actual joint positions: %s", exc)
            return None

    def _refuse_if_stopped(self, command: str) -> bool:
        if self._stop_requested.is_set():
            logger.warning("%s not sent: motion stop requested", command)
            return True
        return False

    def _run_async_move(
        self,
        ctrl,
        command: str,
        send: Callable[[], bool],
        halt: Callable[[], None],
    ) -> bool:
        """
        Send an asynchronous move and wait for it to finish, halting it if
        stop_motion() is called. Blocking ur_rtde moves cannot be stopped, so
        every move goes through here.
        """
        before = ctrl.getAsyncOperationProgressEx().changeCount()
        if not send():
            logger.error("%s rejected by controller", command)
            return False

        deadline = time.monotonic() + self.ASYNC_MOVE_TIMEOUT_S
        while True:
            if self._stop_requested.is_set():
                halt()
                logger.warning("%s halted by stop request", command)
                return False
            status = ctrl.getAsyncOperationProgressEx()
            # changeCount moves on start and finish, so a changed count with
            # nothing running means this move ended (even if too short to observe).
            if not status.isAsyncOperationRunning() and status.changeCount() != before:
                return True
            if time.monotonic() >= deadline:
                halt()
                logger.error("%s did not finish within %g s; halted", command, self.ASYNC_MOVE_TIMEOUT_S)
                return False
            time.sleep(self.ASYNC_POLL_S)

    @staticmethod
    def _validate_vector(
        values: Sequence[float],
        expected_len: int,
        name: str,
    ) -> list[float]:
        """Validate a fixed-length finite numeric vector and return list[float]."""
        try:
            items = list(values)
        except TypeError as exc:
            raise ValueError(f"{name} must be a sequence of {expected_len} numbers") from exc

        if len(items) != expected_len:
            raise ValueError(f"{name} must have length {expected_len}, got {len(items)}")

        result: list[float] = []
        for value in items:
            if isinstance(value, (bool, np.bool_)):
                raise ValueError(f"{name} elements must be finite numbers, not bool")
            try:
                fval = float(value)
            except (TypeError, ValueError) as exc:
                raise ValueError(f"{name} elements must be finite numbers") from exc
            if not math.isfinite(fval):
                raise ValueError(f"{name} elements must be finite numbers")
            result.append(fval)
        return result

    @staticmethod
    def _validate_motion_params(
        velocity: float,
        acceleration: float,
    ) -> tuple[float, float]:
        """Validate positive finite velocity and acceleration."""
        validated: list[float] = []
        for name, value in (("velocity", velocity), ("acceleration", acceleration)):
            if isinstance(value, (bool, np.bool_)):
                raise ValueError(f"{name} must be a positive finite number, not bool")
            try:
                fval = float(value)
            except (TypeError, ValueError) as exc:
                raise ValueError(f"{name} must be a positive finite number") from exc
            if not math.isfinite(fval) or fval <= 0.0:
                raise ValueError(f"{name} must be a positive finite number")
            validated.append(fval)
        return validated[0], validated[1]

    def _validate_approach_offset(self) -> float:
        """Ensure configured approach clearance meets the >= 50mm safety requirement."""
        offset = self.APPROACH_HEIGHT_OFFSET
        if isinstance(offset, (bool, np.bool_)):
            raise ValueError("APPROACH_HEIGHT_OFFSET must be a finite number >= 0.050 m")
        try:
            fval = float(offset)
        except (TypeError, ValueError) as exc:
            raise ValueError("APPROACH_HEIGHT_OFFSET must be a finite number >= 0.050 m") from exc
        if not math.isfinite(fval) or fval < self.MIN_APPROACH_HEIGHT_OFFSET:
            logger.error(
                "Motion refused: APPROACH_HEIGHT_OFFSET %s m is below minimum %s m",
                fval,
                self.MIN_APPROACH_HEIGHT_OFFSET,
            )
            raise ValueError(
                f"APPROACH_HEIGHT_OFFSET ({fval}) must be >= {self.MIN_APPROACH_HEIGHT_OFFSET} m"
            )
        return fval

    def _build_pose(
        self,
        position: Sequence[float],
        orientation: Optional[Sequence[float]] = None,
    ) -> list[float]:
        """Build a validated 6-DOF pose [x, y, z, rx, ry, rz] in meters and radians."""
        pos = self._validate_vector(position, 3, "position")
        ori = (
            self.get_default_orientation()
            if orientation is None
            else self._validate_vector(orientation, 3, "orientation")
        )
        return pos + ori

    def _get_current_tcp_pose(self) -> list[float]:
        """Return current TCP pose, tracking simulated pose in mock mode."""
        if self.connection.is_mock_mode():
            if self._mock_tcp_pose is None:
                self._mock_tcp_pose = list(self.connection.get_tcp_pose())
            return list(self._mock_tcp_pose)
        return list(self.connection.get_tcp_pose())

    def _poses_reachable(self, poses: Sequence[list[float]], action: str) -> bool:
        """
        Check every pose of a sequence has an IK solution before any of them
        is commanded. An unreachable moveJ_IK target makes the controller kill
        the RTDE control script, so it must never be sent. Mock mode has no IK
        solver and skips the check.
        """
        if self.connection.is_mock_mode():
            return True
        ctrl = self.connection.control
        if ctrl is None:
            return True
        for pose in poses:
            if not ctrl.getInverseKinematicsHasSolution(pose):
                logger.error(
                    "Aborting %s: pose %s has no inverse kinematics solution (outside robot workspace)",
                    action,
                    pose,
                )
                return False
        return True

    def move_to_home(self) -> bool:
        """
        Move robot to home/safe position.
        
        Returns:
            True if move completed successfully.
        """
        return self._move_joint(list(self.HOME_JOINTS))

    def _execute_pick_or_place(
        self,
        position: Sequence[float],
        orientation: Optional[Sequence[float]],
        *,
        close_on_target: bool,
    ) -> bool:
        """
        Execute approach -> (wrist 3 yaw) -> vertical descend -> gripper action -> vertical retract.

        A target that is the default orientation turned about base Z is reached
        by transiting at the default orientation and then turning only wrist 3
        at approach height, so the yaw is a distinct joint move rather than
        being folded into the IK transit.
        """
        approach_offset = self._validate_approach_offset()
        target_pose = self._build_pose(position, orientation)
        approach_pose = list(target_pose)
        approach_pose[2] += approach_offset

        default_orientation = self.get_default_orientation()
        wrist_yaw = yaw_about_base_z(default_orientation, target_pose[3:])
        turn_wrist = wrist_yaw is not None and abs(wrist_yaw) > self.WRIST_YAW_MIN_RAD
        transit_pose = approach_pose[:3] + list(default_orientation) if turn_wrist else approach_pose

        action = "pick" if close_on_target else "place"
        logger.info("Starting %s at %s", action, target_pose[:3])

        checks = (transit_pose, approach_pose, target_pose) if turn_wrist else (approach_pose, target_pose)
        if not self._poses_reachable(checks, action):
            return False

        if close_on_target and self._gripper_closed:
            logger.info("Gripper closed before pick; opening first")
            if not self.open_gripper():
                logger.error("Aborting %s: failed to open gripper before approach", action)
                return False

        if not self._move_joint_ik(transit_pose):
            # read ursim for actual pose when pickup failed
            actual_q = self._get_actual_q_safe()
            logger.error("Aborting %s: approach move to %s failed. Actual Q: %s", action, transit_pose[:3], actual_q)
            return False

        if turn_wrist and not self._turn_wrist(wrist_yaw, approach_pose):
            logger.error("Aborting %s: wrist yaw of %.1f deg failed", action, math.degrees(wrist_yaw))
            return False

        if not self._move_linear(target_pose):
            logger.error("Aborting %s: descent to %s failed", action, target_pose[:3])
            return False

        gripper_ok = self.close_gripper() if close_on_target else self.open_gripper()
        if not gripper_ok:
            logger.error("Aborting %s: gripper %s failed", action, "close" if close_on_target else "open")
            return False

        if not self._move_linear(approach_pose):
            logger.error("Aborting %s: retract to %s failed", action, approach_pose[:3])
            return False

        logger.info("Completed %s at %s", action, target_pose[:3])
        return True
    
    def _turn_wrist(self, yaw_rad: float, expected_pose: list[float]) -> bool:
        """
        Turn the downward tool about base Z by yaw_rad using wrist 3 only.

        The tool Z axis points down, so a +yaw about base Z is a -yaw about
        the flange axis that wrist 3 turns. expected_pose is the TCP pose this
        should produce (tracked in mock mode, checked by the next moveL).
        """
        joints = self._get_actual_q_safe()
        if joints is None:
            logger.error("Wrist turn not sent: actual joint positions unavailable")
            return False
        joints[5] -= yaw_rad
        logger.info("Turning wrist 3 by %.1f deg for tool yaw %.1f deg", -math.degrees(yaw_rad), math.degrees(yaw_rad))
        if not self._move_joint(joints):
            return False
        if self.connection.is_mock_mode():
            self._mock_tcp_pose = list(expected_pose)
        return True

    def move_to_pick(
        self,
        position: list[float],
        orientation: Optional[list[float]] = None,
    ) -> bool:
        """
        Execute pick motion sequence.
        
        Args:
            position: [x, y, z] pick position in robot base frame (meters)
            orientation: [rx, ry, rz] tool orientation (axis-angle, radians)
                        If None, use default downward orientation.
        
        Returns:
            True if pick completed successfully.
        """
        return self._execute_pick_or_place(
            position,
            orientation,
            close_on_target=True,
        )
    
    def move_to_place(
        self,
        position: list[float],
        orientation: Optional[list[float]] = None,
    ) -> bool:
        """
        Execute place motion sequence.
        
        Args:
            position: [x, y, z] place position in robot base frame (meters)
            orientation: [rx, ry, rz] tool orientation (axis-angle, radians)
                        If None, use default downward orientation.
        
        Returns:
            True if place completed successfully.
        """
        return self._execute_pick_or_place(
            position,
            orientation,
            close_on_target=False,
        )
    
    def open_gripper(self) -> bool:
        """
        Open the gripper to release object.
        
        Returns:
            True if gripper opened successfully.
        """
        self._gripper_closed = False
        logger.info("MOCK Gripper opened")
        return True
    
    def close_gripper(self) -> bool:
        """
        Close the gripper to grasp object.
        
        Returns:
            True if gripper closed successfully.
        """
        self._gripper_closed = True
        logger.info("MOCK Gripper closed")
        return True
    
    def _move_linear(
        self,
        pose: list[float],
        velocity: float = DEFAULT_VELOCITY,
        acceleration: float = DEFAULT_ACCELERATION,
    ) -> bool:
        """
        Execute linear move to target pose.
        
        Args:
            pose: [x, y, z, rx, ry, rz] target pose
            velocity: Move velocity in m/s
            acceleration: Move acceleration in m/s²
        
        Returns:
            True if move completed.
        """
        target = self._validate_vector(pose, 6, "pose")
        vel, acc = self._validate_motion_params(velocity, acceleration)

        # Restrict moveL to vertical motion so lateral sweeps cannot occur at low Z.
        current = self._get_current_tcp_pose()
        lateral_delta = math.hypot(target[0] - current[0], target[1] - current[1])
        if lateral_delta > self.LINEAR_XY_TOLERANCE_M:
            logger.error(
                "moveL refused: lateral XY delta %.4f m exceeds %.4f m (current %s -> target %s)",
                lateral_delta,
                self.LINEAR_XY_TOLERANCE_M,
                current[:2],
                target[:2],
            )
            raise ValueError(
                f"_move_linear forbids lateral XY motion "
                f"({lateral_delta:.4f} m > {self.LINEAR_XY_TOLERANCE_M:.4f} m); "
                f"use _move_joint_ik for lateral transit"
            )

        # Rotating a held or about-to-be-gripped box below approach height can
        # sweep it into neighbours; yaw belongs on the joint-space approach.
        rotation_delta = orientation_delta_rad(current[3:], target[3:])
        if rotation_delta > self.LINEAR_ROT_TOLERANCE_RAD:
            logger.error(
                "moveL refused: orientation change %.2f deg exceeds %.2f deg (current %s -> target %s)",
                math.degrees(rotation_delta),
                math.degrees(self.LINEAR_ROT_TOLERANCE_RAD),
                current[3:],
                target[3:],
            )
            raise ValueError(
                f"_move_linear forbids orientation change "
                f"({math.degrees(rotation_delta):.2f} deg > "
                f"{math.degrees(self.LINEAR_ROT_TOLERANCE_RAD):.2f} deg); "
                f"apply orientation on the _move_joint_ik approach"
            )

        if self._refuse_if_stopped("moveL"):
            return False

        if self.connection.is_mock_mode():
            self._mock_tcp_pose = list(target)
            logger.info("MOCK moveL to %s", target[:3])
            return True

        ctrl = self.connection.control
        if ctrl is None:
            logger.error("moveL not sent: robot control interface unavailable")
            return False
        return self._run_async_move(
            ctrl,
            "moveL",
            lambda: bool(ctrl.moveL(target, vel, acc, True)),
            lambda: ctrl.stopL(self.STOP_LINEAR_DECELERATION),
        )
    
    def _move_joint(
        self,
        joints: list[float],
        velocity: float = DEFAULT_JOINT_VELOCITY,
        acceleration: float = DEFAULT_JOINT_ACCELERATION,
    ) -> bool:
        """
        Execute joint move to target configuration.
        
        Args:
            joints: List of 6 joint angles in radians
            velocity: Joint velocity in rad/s
            acceleration: Joint acceleration in rad/s²
        
        Returns:
            True if move completed.
        """
        target = self._validate_vector(joints, 6, "joints")
        vel, acc = self._validate_motion_params(velocity, acceleration)

        if self._refuse_if_stopped("moveJ"):
            return False

        if self.connection.is_mock_mode():
            logger.info("MOCK moveJ to %s", target)
            return True

        ctrl = self.connection.control
        if ctrl is None:
            logger.error("moveJ not sent: robot control interface unavailable")
            return False
        return self._run_async_move(
            ctrl,
            "moveJ",
            lambda: bool(ctrl.moveJ(target, vel, acc, True)),
            lambda: ctrl.stopJ(self.STOP_JOINT_DECELERATION),
        )

    def _move_joint_ik(
        self,
        pose: list[float],
        velocity: float = DEFAULT_JOINT_VELOCITY,
        acceleration: float = DEFAULT_JOINT_ACCELERATION,
    ) -> bool:
        """
        Execute joint-space move to a Cartesian target pose via inverse kinematics.

        Used for safe transit and tool reorientation to approach/home poses
        without executing Cartesian lateral sweeps.

        Args:
            pose: [x, y, z, rx, ry, rz] target pose in meters and radians
            velocity: Joint velocity in rad/s
            acceleration: Joint acceleration in rad/s²

        Returns:
            True if move completed.
        """
        target = self._validate_vector(pose, 6, "pose")
        vel, acc = self._validate_motion_params(velocity, acceleration)

        if self._refuse_if_stopped("moveJ_IK"):
            return False

        if self.connection.is_mock_mode():
            self._mock_tcp_pose = list(target)
            logger.info("MOCK moveJ_IK to %s", target[:3])
            return True

        ctrl = self.connection.control
        if ctrl is None:
            logger.error("moveJ_IK not sent: robot control interface unavailable")
            return False
        return self._run_async_move(
            ctrl,
            "moveJ_IK",
            lambda: bool(ctrl.moveJ_IK(target, vel, acc, True)),
            lambda: ctrl.stopJ(self.STOP_JOINT_DECELERATION),
        )
    
    def get_default_orientation(self) -> list[float]:
        """
        Get default tool orientation for picking (pointing down).
        
        Returns:
            [rx, ry, rz] in axis-angle representation.
        
        Note: For a tool pointing straight down (Z toward floor),
        the rotation from base frame is typically [0, π, 0] or [π, 0, 0]
        depending on your tool frame setup.
        """
        return [0.0, np.pi, 0.0]
