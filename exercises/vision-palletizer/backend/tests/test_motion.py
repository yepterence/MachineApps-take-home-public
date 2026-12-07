"""Tests for MotionController (T4). Run with: pytest tests/test_motion.py -v"""

import logging
import math
import threading
import time
from typing import Callable, Optional

import numpy as np
import pytest

from robot.connection import RobotConnection
from robot.motion import MotionController
from transforms.coordinate import orientation_delta_rad, yawed_orientation


class _FakeAsyncStatus:
    """Mirrors rtde_control.AsyncOperationStatus."""

    def __init__(self, running: bool, change_count: int):
        self._running = running
        self._change_count = change_count

    def isAsyncOperationRunning(self) -> bool:
        return self._running

    def changeCount(self) -> int:
        return self._change_count


class _FakeRTDEControl:
    """
    Fake RTDE control interface recording all motion commands.

    Async moves complete instantly unless their method is in hold_moves, in
    which case they keep running (pose unchanged) until stopJ/stopL.
    """

    def __init__(
        self,
        connection: "_FakeRobotConnection",
        fail_on: Optional[dict[str, int]] = None,
    ):
        self._connection = connection
        self._fail_on = fail_on or {}
        self._counts: dict[str, int] = {}
        self.calls: list[tuple[str, list[float], float, float]] = []
        self.async_flags: list[bool] = []
        self.hold_moves: set[str] = set()
        self.stops: list[tuple[str, float]] = []
        self.ik_checks: list[list[float]] = []
        self.ik_solvable: Callable[[list[float]], bool] = lambda pose: True
        self._running = False
        self._change_count = 0

    def _record_and_check(
        self,
        method: str,
        target: list[float],
        velocity: float,
        acceleration: float,
        asynchronous: bool,
    ) -> bool:
        self._counts[method] = self._counts.get(method, 0) + 1
        self.calls.append((method, list(target), velocity, acceleration))
        self.async_flags.append(asynchronous)
        if self._fail_on.get(method) == self._counts[method]:
            return False
        if method in self.hold_moves:
            self._running = True
            self._change_count += 1
        else:
            self._change_count += 2
        return True

    def _completes(self, method: str) -> bool:
        return method not in self.hold_moves

    def moveJ(
        self,
        joints: list[float],
        velocity: float = 1.0,
        acceleration: float = 1.0,
        asynchronous: bool = False,
    ) -> bool:
        ok = self._record_and_check("moveJ", joints, velocity, acceleration, asynchronous)
        if ok and self._completes("moveJ"):
            # Wrist 3 turns the downward tool about its own Z, i.e. about base Z by -dq6.
            dq6 = joints[5] - self._connection.current_q[5]
            pose = self._connection.current_tcp_pose
            pose[3:] = list(yawed_orientation(pose[3:], -dq6))
            self._connection.current_q = list(joints)
        return ok

    def moveJ_IK(
        self,
        pose: list[float],
        velocity: float = 1.0,
        acceleration: float = 1.0,
        asynchronous: bool = False,
    ) -> bool:
        ok = self._record_and_check("moveJ_IK", pose, velocity, acceleration, asynchronous)
        if ok and self._completes("moveJ_IK"):
            self._connection.current_tcp_pose = list(pose)
        return ok

    def moveL(
        self,
        pose: list[float],
        velocity: float = 0.5,
        acceleration: float = 0.5,
        asynchronous: bool = False,
    ) -> bool:
        ok = self._record_and_check("moveL", pose, velocity, acceleration, asynchronous)
        if ok and self._completes("moveL"):
            self._connection.current_tcp_pose = list(pose)
        return ok

    def _stop(self, method: str, deceleration: float) -> None:
        self.stops.append((method, deceleration))
        if self._running:
            self._running = False
            self._change_count += 1

    def stopJ(self, a: float = 2.0, asynchronous: bool = False) -> None:
        self._stop("stopJ", a)

    def stopL(self, a: float = 10.0, asynchronous: bool = False) -> None:
        self._stop("stopL", a)

    def getAsyncOperationProgressEx(self) -> _FakeAsyncStatus:
        return _FakeAsyncStatus(self._running, self._change_count)

    def getInverseKinematicsHasSolution(self, pose: list[float]) -> bool:
        self.ik_checks.append(list(pose))
        return self.ik_solvable(list(pose))


class _FakeRobotConnection:
    """Fake non-mock RobotConnection backed by _FakeRTDEControl."""

    def __init__(
        self,
        initial_tcp_pose: Optional[list[float]] = None,
        connected: bool = True,
        fail_on: Optional[dict[str, int]] = None,
    ):
        self.current_tcp_pose = list(
            initial_tcp_pose or [0.0, -0.4, 0.4, 0.0, float(np.pi), 0.0]
        )
        self._connected = connected
        self._control = _FakeRTDEControl(self, fail_on=fail_on)
        self.current_q = list(MotionController.HOME_JOINTS)
        self.joint_read_error: Optional[Exception] = None

    def is_mock_mode(self) -> bool:
        return False

    def get_joint_positions(self) -> list[float]:
        if self.joint_read_error is not None:
            raise self.joint_read_error
        return list(self.current_q)

    @property
    def control(self) -> Optional[_FakeRTDEControl]:
        return self._control if self._connected else None

    def get_tcp_pose(self) -> list[float]:
        return list(self.current_tcp_pose)


def _mock_lines(caplog: pytest.LogCaptureFixture) -> list[str]:
    """Messages the controller logged for simulated (mock-mode) commands."""
    return [
        r.getMessage()
        for r in caplog.records
        if r.name == "robot.motion" and r.getMessage().startswith("MOCK")
    ]


@pytest.fixture(autouse=True)
def _capture_motion_logs(caplog):
    caplog.set_level(logging.INFO, logger="robot.motion")


def _make_mock_connection() -> RobotConnection:
    """Create a RobotConnection forced into mock mode without network I/O."""
    conn = RobotConnection(host="localhost")
    conn._mock_mode = True
    conn._connected = True
    return conn


class TestMoveToHome:
    def test_move_to_home_mock_mode_logs_home_pose_and_returns_true(self, caplog):
        controller = MotionController(_make_mock_connection())

        result = controller.move_to_home()
        out = _mock_lines(caplog)

        assert result is True
        assert out == [f"MOCK moveJ to {MotionController.HOME_JOINTS}"]

    def test_move_to_home_rtde_uses_movej_with_home_joints(self):
        conn = _FakeRobotConnection(
            initial_tcp_pose=[0.4, -0.2, 0.2, 0.0, float(np.pi), 0.0]
        )
        controller = MotionController(conn)

        result = controller.move_to_home()

        assert result is True
        assert len(conn._control.calls) == 1
        method, joints, vel, acc = conn._control.calls[0]
        assert method == "moveJ"
        assert joints == pytest.approx(MotionController.HOME_JOINTS)
        assert vel == MotionController.DEFAULT_JOINT_VELOCITY
        assert acc == MotionController.DEFAULT_JOINT_ACCELERATION

    def test_move_to_home_disconnected_returns_false(self):
        conn = _FakeRobotConnection(connected=False)
        controller = MotionController(conn)

        assert controller.move_to_home() is False
        assert conn._control.calls == []


class TestMoveToPick:
    def test_pick_sequence_mock_log_order(self, caplog):
        controller = MotionController(_make_mock_connection())
        pick_pos = [0.5, 0.3, 0.2]

        result = controller.move_to_pick(pick_pos)
        lines = _mock_lines(caplog)

        assert result is True
        assert controller._gripper_closed is True
        assert lines == [
            "MOCK moveJ_IK to [0.5, 0.3, 0.30000000000000004]",
            "MOCK moveL to [0.5, 0.3, 0.2]",
            "MOCK Gripper closed",
            "MOCK moveL to [0.5, 0.3, 0.30000000000000004]",
        ]

    def test_pick_sequence_rtde_calls_and_default_orientation(self):
        conn = _FakeRobotConnection()
        controller = MotionController(conn)
        events: list[tuple[str, list[float] | None]] = []

        orig_close = controller.close_gripper

        def tracked_close() -> bool:
            events.append(("close_gripper", None))
            return orig_close()

        controller.close_gripper = tracked_close  # type: ignore[method-assign]
        orig_move_ik = conn._control.moveJ_IK
        orig_move_l = conn._control.moveL

        def tracked_ik(pose, vel=1.0, acc=1.0, asynchronous=False):
            events.append(("moveJ_IK", list(pose)))
            return orig_move_ik(pose, vel, acc, asynchronous)

        def tracked_l(pose, vel=0.5, acc=0.5, asynchronous=False):
            events.append(("moveL", list(pose)))
            return orig_move_l(pose, vel, acc, asynchronous)

        conn._control.moveJ_IK = tracked_ik  # type: ignore[method-assign]
        conn._control.moveL = tracked_l  # type: ignore[method-assign]

        result = controller.move_to_pick([0.5, 0.3, 0.2])

        expected_approach = [0.5, 0.3, 0.3, 0.0, float(np.pi), 0.0]
        expected_target = [0.5, 0.3, 0.2, 0.0, float(np.pi), 0.0]

        assert result is True
        assert [name for name, _ in events] == [
            "moveJ_IK",
            "moveL",
            "close_gripper",
            "moveL",
        ]
        assert events[0][1] == pytest.approx(expected_approach)
        assert events[1][1] == pytest.approx(expected_target)
        assert events[3][1] == pytest.approx(expected_approach)
        assert controller._gripper_closed is True

    def test_pick_passes_custom_orientation(self):
        conn = _FakeRobotConnection()
        controller = MotionController(conn)
        custom_ori = [0.1, float(np.pi), 0.25]

        assert controller.move_to_pick([0.4, 0.2, 0.15], orientation=custom_ori) is True
        for _, pose, _, _ in conn._control.calls:
            assert pose[3:] == pytest.approx(custom_ori)

    def test_yawed_pick_turns_wrist_3_at_approach_then_holds_yaw(self):
        conn = _FakeRobotConnection()
        controller = MotionController(conn)
        default = controller.get_default_orientation()
        yaw = np.radians(-9.7)
        yawed = list(yawed_orientation(default, yaw))

        assert controller.move_to_pick([0.4, 0.2, 0.15], orientation=yawed) is True

        calls = conn._control.calls
        assert [c[0] for c in calls] == ["moveJ_IK", "moveJ", "moveL", "moveL"]
        assert calls[0][1] == pytest.approx([0.4, 0.2, 0.25, *default])
        q_before = list(MotionController.HOME_JOINTS)
        assert calls[1][1][:5] == pytest.approx(q_before[:5])
        assert calls[1][1][5] == pytest.approx(q_before[5] - yaw)
        assert calls[2][1] == pytest.approx([0.4, 0.2, 0.15, *yawed])
        assert calls[3][1] == pytest.approx([0.4, 0.2, 0.25, *yawed])
        assert orientation_delta_rad(conn.current_tcp_pose[3:], yawed) < 1e-9

    def test_yawed_pick_checks_ik_for_transit_yawed_approach_and_target(self):
        conn = _FakeRobotConnection()
        controller = MotionController(conn)
        default = controller.get_default_orientation()
        yawed = list(yawed_orientation(default, np.radians(15.0)))

        assert controller.move_to_pick([0.4, 0.2, 0.15], orientation=yawed) is True

        assert conn._control.ik_checks == [
            pytest.approx([0.4, 0.2, 0.25, *default]),
            pytest.approx([0.4, 0.2, 0.25, *yawed]),
            pytest.approx([0.4, 0.2, 0.15, *yawed]),
        ]

    def test_yawed_pick_aborts_when_wrist_move_fails(self):
        conn = _FakeRobotConnection(fail_on={"moveJ": 1})
        controller = MotionController(conn)
        yawed = list(yawed_orientation(controller.get_default_orientation(), np.radians(15.0)))

        assert controller.move_to_pick([0.4, 0.2, 0.15], orientation=yawed) is False

        assert [c[0] for c in conn._control.calls] == ["moveJ_IK", "moveJ"]
        assert controller._gripper_closed is False

    def test_yawed_pick_aborts_when_joints_cannot_be_read(self):
        conn = _FakeRobotConnection()
        conn.joint_read_error = RuntimeError("rtde receive dropped")
        controller = MotionController(conn)
        yawed = list(yawed_orientation(controller.get_default_orientation(), np.radians(15.0)))

        assert controller.move_to_pick([0.4, 0.2, 0.15], orientation=yawed) is False

        assert [c[0] for c in conn._control.calls] == ["moveJ_IK"]

    def test_yawed_pick_in_mock_mode_logs_wrist_move(self, caplog):
        controller = MotionController(_make_mock_connection())
        yawed = list(yawed_orientation(controller.get_default_orientation(), np.radians(15.0)))

        assert controller.move_to_pick([0.5, 0.3, 0.2], orientation=yawed) is True

        lines = _mock_lines(caplog)
        assert [line.split(" to ")[0] for line in lines] == [
            "MOCK moveJ_IK", "MOCK moveJ", "MOCK moveL", "MOCK Gripper closed", "MOCK moveL",
        ]

    def test_pick_opens_gripper_first_when_already_closed(self, caplog):
        controller = MotionController(_make_mock_connection())
        controller.close_gripper()
        caplog.clear()

        result = controller.move_to_pick([0.5, 0.3, 0.2])
        lines = _mock_lines(caplog)

        assert result is True
        assert lines[0] == "MOCK Gripper opened"
        assert lines[1].startswith("MOCK moveJ_IK")
        assert lines[2].startswith("MOCK moveL")
        assert lines[3] == "MOCK Gripper closed"
        assert lines[4].startswith("MOCK moveL")
        assert controller._gripper_closed is True


class TestMoveToPlace:
    def test_place_sequence_mock_log_order(self, caplog):
        controller = MotionController(_make_mock_connection())
        controller.close_gripper()
        caplog.clear()

        result = controller.move_to_place([0.4, -0.2, 0.1])
        lines = _mock_lines(caplog)

        assert result is True
        assert controller._gripper_closed is False
        assert lines == [
            "MOCK moveJ_IK to [0.4, -0.2, 0.2]",
            "MOCK moveL to [0.4, -0.2, 0.1]",
            "MOCK Gripper opened",
            "MOCK moveL to [0.4, -0.2, 0.2]",
        ]

    def test_place_sequence_rtde_calls_and_custom_orientation(self):
        conn = _FakeRobotConnection()
        controller = MotionController(conn)
        custom_ori = [0.0, float(np.pi), 0.5]

        result = controller.move_to_place([0.4, -0.2, 0.1], orientation=custom_ori)

        assert result is True
        assert [c[0] for c in conn._control.calls] == ["moveJ_IK", "moveL", "moveL"]
        assert conn._control.calls[0][1] == pytest.approx([0.4, -0.2, 0.2, *custom_ori])
        assert conn._control.calls[1][1] == pytest.approx([0.4, -0.2, 0.1, *custom_ori])
        assert conn._control.calls[2][1] == pytest.approx([0.4, -0.2, 0.2, *custom_ori])
        assert controller._gripper_closed is False

    def test_pick_then_place_at_different_xy_succeeds_in_mock_and_rtde(self):
        mock_ctrl = MotionController(_make_mock_connection())
        assert mock_ctrl.move_to_home() is True
        assert mock_ctrl.move_to_pick([0.5, 0.3, 0.2]) is True
        assert mock_ctrl.move_to_place([0.4, -0.2, 0.1]) is True
        assert mock_ctrl.move_to_home() is True

        conn = _FakeRobotConnection()
        rtde_ctrl = MotionController(conn)
        assert rtde_ctrl.move_to_home() is True
        assert rtde_ctrl.move_to_pick([0.5, 0.3, 0.2]) is True
        assert rtde_ctrl.move_to_place([0.4, -0.2, 0.1]) is True
        assert rtde_ctrl.move_to_home() is True


class TestMotionPrimitives:
    def test_move_joint_mock_and_rtde(self, caplog):
        joints = [0.0, -1.57, 1.57, -1.57, -1.57, 0.0]

        mock_ctrl = MotionController(_make_mock_connection())
        assert mock_ctrl._move_joint(joints, velocity=0.8, acceleration=0.9) is True
        assert "MOCK moveJ to" in _mock_lines(caplog)[0]

        conn = _FakeRobotConnection()
        rtde_ctrl = MotionController(conn)
        assert rtde_ctrl._move_joint(joints, velocity=0.8, acceleration=0.9) is True
        assert conn._control.calls == [("moveJ", joints, 0.8, 0.9)]

    def test_move_joint_ik_mock_and_rtde(self, caplog):
        pose = [0.4, -0.2, 0.3, 0.0, float(np.pi), 0.0]

        mock_ctrl = MotionController(_make_mock_connection())
        assert mock_ctrl._move_joint_ik(pose, velocity=0.7, acceleration=0.6) is True
        assert _mock_lines(caplog) == ["MOCK moveJ_IK to [0.4, -0.2, 0.3]"]

        conn = _FakeRobotConnection()
        rtde_ctrl = MotionController(conn)
        assert rtde_ctrl._move_joint_ik(pose, velocity=0.7, acceleration=0.6) is True
        assert conn._control.calls == [("moveJ_IK", pose, 0.7, 0.6)]

    def test_move_linear_pure_vertical_and_within_1mm_tolerance_succeeds(self):
        conn = _FakeRobotConnection(
            initial_tcp_pose=[0.4, -0.2, 0.3, 0.0, float(np.pi), 0.0]
        )
        controller = MotionController(conn)

        assert controller._move_linear([0.4, -0.2, 0.2, 0.0, float(np.pi), 0.0]) is True
        assert controller._move_linear(
            [0.4005, -0.2005, 0.3, 0.0, float(np.pi), 0.0],
            velocity=0.25,
            acceleration=0.4,
        ) is True
        assert len(conn._control.calls) == 2
        assert conn._control.calls[1] == (
            "moveL",
            [0.4005, -0.2005, 0.3, 0.0, float(np.pi), 0.0],
            0.25,
            0.4,
        )


class TestSafetyGuardrailsAndErrorPaths:
    def test_move_linear_rejects_lateral_sweep_in_rtde_mode_without_command(self):
        initial = [0.4, -0.2, 0.3, 0.0, float(np.pi), 0.0]
        conn = _FakeRobotConnection(initial_tcp_pose=initial)
        controller = MotionController(conn)

        with pytest.raises(ValueError, match="lateral"):
            controller._move_linear([0.45, -0.2, 0.3, 0.0, float(np.pi), 0.0])

        assert conn._control.calls == []
        assert conn.current_tcp_pose == initial

    def test_move_linear_rejects_lateral_sweep_in_mock_mode(self, caplog):
        controller = MotionController(_make_mock_connection())
        # Mock starts at [0.0, -0.4, 0.4, ...]; moving laterally to x=0.2 must fail.
        with pytest.raises(ValueError, match="lateral"):
            controller._move_linear([0.2, -0.4, 0.4, 0.0, float(np.pi), 0.0])

        assert _mock_lines(caplog) == []
        assert any(r.levelno == logging.ERROR and "lateral" in r.getMessage() for r in caplog.records)

    def test_move_linear_rejects_orientation_change_without_command(self):
        initial = [0.4, -0.2, 0.3, 0.0, float(np.pi), 0.0]
        conn = _FakeRobotConnection(initial_tcp_pose=initial)
        controller = MotionController(conn)
        turned = list(yawed_orientation(initial[3:], np.radians(10.0)))

        with pytest.raises(ValueError, match="orientation"):
            controller._move_linear([0.4, -0.2, 0.2, *turned])

        assert conn._control.calls == []
        assert conn.current_tcp_pose == initial

    def test_move_linear_rejects_orientation_change_in_mock_mode(self, caplog):
        controller = MotionController(_make_mock_connection())
        start = controller._get_current_tcp_pose()
        turned = list(yawed_orientation(start[3:], np.radians(10.0)))

        with pytest.raises(ValueError, match="orientation"):
            controller._move_linear([*start[:2], start[2] - 0.1, *turned])

        assert _mock_lines(caplog) == []

    def test_move_linear_allows_equivalent_rotvec_and_sub_tolerance_change(self):
        conn = _FakeRobotConnection(
            initial_tcp_pose=[0.4, -0.2, 0.3, 0.0, float(np.pi), 0.0]
        )
        controller = MotionController(conn)
        nudged = list(yawed_orientation([0.0, float(np.pi), 0.0], np.radians(0.2)))

        # [0, -pi, 0] is the same rotation as [0, pi, 0]; a controller may report either.
        assert controller._move_linear([0.4, -0.2, 0.2, 0.0, -float(np.pi), 0.0]) is True
        assert controller._move_linear([0.4, -0.2, 0.3, *nudged]) is True
        assert len(conn._control.calls) == 2

    def test_move_linear_rejects_just_over_1mm_lateral_delta(self):
        conn = _FakeRobotConnection(
            initial_tcp_pose=[0.4, -0.2, 0.3, 0.0, float(np.pi), 0.0]
        )
        controller = MotionController(conn)

        with pytest.raises(ValueError, match="lateral"):
            controller._move_linear([0.4015, -0.2, 0.2, 0.0, float(np.pi), 0.0])

        assert conn._control.calls == []

    @pytest.mark.parametrize("bad_offset", [0.049, 0.0, -0.1, math.nan])
    def test_approach_height_below_50mm_raises_and_sends_no_commands(self, bad_offset):
        conn = _FakeRobotConnection()
        controller = MotionController(conn)
        controller.APPROACH_HEIGHT_OFFSET = bad_offset

        with pytest.raises(ValueError, match="APPROACH_HEIGHT_OFFSET"):
            controller.move_to_pick([0.5, 0.3, 0.2])
        with pytest.raises(ValueError, match="APPROACH_HEIGHT_OFFSET"):
            controller.move_to_place([0.4, -0.2, 0.1])

        assert conn._control.calls == []
        assert controller._gripper_closed is False

    @pytest.mark.parametrize(
        "bad_pos",
        [
            [0.5, 0.3],
            [0.5, 0.3, 0.2, 0.1],
            [math.nan, 0.3, 0.2],
            [0.5, math.inf, 0.2],
            [True, 0.3, 0.2],
        ],
    )
    def test_invalid_position_raises_without_sending_commands(self, bad_pos):
        conn = _FakeRobotConnection()
        controller = MotionController(conn)

        with pytest.raises(ValueError):
            controller.move_to_pick(bad_pos)
        with pytest.raises(ValueError):
            controller.move_to_place(bad_pos)

        assert conn._control.calls == []

    @pytest.mark.parametrize(
        "bad_ori",
        [
            [0.0, float(np.pi)],
            [0.0, math.nan, 0.0],
            [0.0, False, 0.0],
        ],
    )
    def test_invalid_orientation_raises_without_sending_commands(self, bad_ori):
        conn = _FakeRobotConnection()
        controller = MotionController(conn)

        with pytest.raises(ValueError):
            controller.move_to_pick([0.5, 0.3, 0.2], orientation=bad_ori)

        assert conn._control.calls == []

    @pytest.mark.parametrize(
        "bad_joints",
        [
            [0.0, 0.0, 0.0],
            [0.0, -1.57, 1.57, -1.57, -1.57, math.inf],
            [0.0, -1.57, 1.57, -1.57, -1.57, True],
        ],
    )
    def test_invalid_joints_raises_without_sending_commands(self, bad_joints):
        conn = _FakeRobotConnection()
        controller = MotionController(conn)

        with pytest.raises(ValueError):
            controller._move_joint(bad_joints)

        assert conn._control.calls == []

    @pytest.mark.parametrize(
        "vel,acc",
        [
            (0.0, 0.5),
            (-0.5, 0.5),
            (0.5, 0.0),
            (0.5, -0.5),
            (math.nan, 0.5),
            (0.5, math.inf),
            (True, 0.5),
        ],
    )
    def test_invalid_velocity_or_acceleration_raises(self, vel, acc):
        conn = _FakeRobotConnection(
            initial_tcp_pose=[0.4, -0.2, 0.3, 0.0, float(np.pi), 0.0]
        )
        controller = MotionController(conn)

        with pytest.raises(ValueError):
            controller._move_linear(
                [0.4, -0.2, 0.2, 0.0, float(np.pi), 0.0],
                velocity=vel,
                acceleration=acc,
            )
        with pytest.raises(ValueError):
            controller._move_joint(
                [0.0, -1.57, 1.57, -1.57, -1.57, 0.0],
                velocity=vel,
                acceleration=acc,
            )
        with pytest.raises(ValueError):
            controller._move_joint_ik(
                [0.4, -0.2, 0.3, 0.0, float(np.pi), 0.0],
                velocity=vel,
                acceleration=acc,
            )

        assert conn._control.calls == []

    def test_disconnected_robot_aborts_without_gripper_change(self):
        conn = _FakeRobotConnection(connected=False)
        controller = MotionController(conn)

        assert controller.move_to_pick([0.5, 0.3, 0.2]) is False
        assert controller._gripper_closed is False
        assert conn._control.calls == []

    def test_approach_failure_aborts_before_descent_and_grip(self):
        conn = _FakeRobotConnection(fail_on={"moveJ_IK": 1})
        controller = MotionController(conn)

        assert controller.move_to_pick([0.5, 0.3, 0.2]) is False
        assert [c[0] for c in conn._control.calls] == ["moveJ_IK"]
        assert controller._gripper_closed is False

    def test_descent_failure_aborts_before_grip_and_retract(self):
        conn = _FakeRobotConnection(fail_on={"moveL": 1})
        controller = MotionController(conn)

        assert controller.move_to_pick([0.5, 0.3, 0.2]) is False
        assert [c[0] for c in conn._control.calls] == ["moveJ_IK", "moveL"]
        assert controller._gripper_closed is False

    def test_retract_failure_returns_false(self):
        conn = _FakeRobotConnection(fail_on={"moveL": 2})
        controller = MotionController(conn)

        assert controller.move_to_pick([0.5, 0.3, 0.2]) is False
        assert [c[0] for c in conn._control.calls] == ["moveJ_IK", "moveL", "moveL"]
        assert controller._gripper_closed is True


class TestWorkspaceValidation:
    APPROACH = [0.5, 0.3, 0.3, 0.0, float(np.pi), 0.0]
    TARGET = [0.5, 0.3, 0.2, 0.0, float(np.pi), 0.0]

    @pytest.mark.parametrize("move", ["move_to_pick", "move_to_place"])
    def test_reachable_target_checks_approach_and_target_then_moves(self, move):
        conn = _FakeRobotConnection()
        controller = MotionController(conn)

        assert getattr(controller, move)([0.5, 0.3, 0.2]) is True

        assert conn._control.ik_checks == [pytest.approx(self.APPROACH), pytest.approx(self.TARGET)]
        assert [c[0] for c in conn._control.calls] == ["moveJ_IK", "moveL", "moveL"]

    @pytest.mark.parametrize("move", ["move_to_pick", "move_to_place"])
    @pytest.mark.parametrize("unreachable_z", [0.3, 0.2], ids=["approach", "target"])
    def test_unreachable_pose_returns_false_without_any_motion(self, move, unreachable_z, caplog):
        conn = _FakeRobotConnection()
        conn._control.ik_solvable = lambda pose: not math.isclose(pose[2], unreachable_z)
        controller = MotionController(conn)
        initial = list(conn.current_tcp_pose)

        assert getattr(controller, move)([0.5, 0.3, 0.2]) is False

        assert conn._control.calls == []
        assert conn.current_tcp_pose == initial
        assert controller._gripper_closed is False
        assert any(
            r.levelno == logging.ERROR and "no inverse kinematics solution" in r.getMessage()
            for r in caplog.records
        )

    def test_unreachable_pick_leaves_closed_gripper_untouched(self):
        conn = _FakeRobotConnection()
        conn._control.ik_solvable = lambda pose: False
        controller = MotionController(conn)
        controller.close_gripper()

        assert controller.move_to_pick([0.5, 0.3, 0.2]) is False

        assert controller._gripper_closed is True
        assert conn._control.calls == []

    def test_mock_mode_skips_ik_check(self, caplog):
        controller = MotionController(_make_mock_connection())

        assert controller.move_to_pick([0.5, 0.3, 0.2]) is True
        assert len(_mock_lines(caplog)) == 4


def _run_in_thread(fn) -> tuple[threading.Thread, dict]:
    result: dict = {}
    thread = threading.Thread(target=lambda: result.setdefault("value", fn()))
    thread.start()
    return thread, result


def _wait_for(predicate, timeout: float = 1.0) -> None:
    deadline = time.monotonic() + timeout
    while not predicate():
        assert time.monotonic() < deadline, "condition not met before timeout"
        time.sleep(0.005)


class TestStopMotion:
    def test_rtde_moves_are_sent_asynchronously_so_they_can_be_stopped(self):
        conn = _FakeRobotConnection()
        controller = MotionController(conn)

        assert controller.move_to_home() is True
        assert controller.move_to_pick([0.5, 0.3, 0.2]) is True
        assert conn._control.async_flags == [True, True, True, True]

    def test_stop_during_approach_halts_with_stopj_and_skips_descent_and_grip(self):
        initial = [0.0, -0.4, 0.4, 0.0, float(np.pi), 0.0]
        conn = _FakeRobotConnection(initial_tcp_pose=initial)
        conn._control.hold_moves = {"moveJ_IK"}
        controller = MotionController(conn)

        thread, result = _run_in_thread(lambda: controller.move_to_pick([0.5, 0.3, 0.2]))
        _wait_for(lambda: conn._control.calls)
        controller.stop_motion()
        thread.join(2.0)

        assert not thread.is_alive()
        assert result["value"] is False
        assert conn._control.stops == [("stopJ", MotionController.STOP_JOINT_DECELERATION)]
        assert [c[0] for c in conn._control.calls] == ["moveJ_IK"]
        assert conn.current_tcp_pose == initial
        assert controller._gripper_closed is False

    def test_stop_during_descent_halts_with_stopl_before_grip(self):
        conn = _FakeRobotConnection()
        conn._control.hold_moves = {"moveL"}
        controller = MotionController(conn)

        thread, result = _run_in_thread(lambda: controller.move_to_pick([0.5, 0.3, 0.2]))
        _wait_for(lambda: len(conn._control.calls) == 2)
        controller.stop_motion()
        thread.join(2.0)

        assert result["value"] is False
        assert conn._control.stops == [("stopL", MotionController.STOP_LINEAR_DECELERATION)]
        assert [c[0] for c in conn._control.calls] == ["moveJ_IK", "moveL"]
        assert controller._gripper_closed is False

    @pytest.mark.parametrize("make_conn", [_make_mock_connection, _FakeRobotConnection])
    def test_stop_refuses_new_moves_until_clear_stop(self, make_conn):
        conn = make_conn()
        controller = MotionController(conn)

        controller.stop_motion()
        assert controller.move_to_home() is False
        assert controller.move_to_pick([0.5, 0.3, 0.2]) is False
        if isinstance(conn, _FakeRobotConnection):
            assert conn._control.calls == []

        controller.clear_stop()
        assert controller.move_to_home() is True

    def test_async_move_that_never_finishes_times_out_and_stops(self):
        conn = _FakeRobotConnection()
        conn._control.hold_moves = {"moveJ"}
        controller = MotionController(conn)
        controller.ASYNC_MOVE_TIMEOUT_S = 0.05

        assert controller.move_to_home() is False
        assert conn._control.stops == [("stopJ", MotionController.STOP_JOINT_DECELERATION)]
