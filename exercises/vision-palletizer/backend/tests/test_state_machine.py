"""Tests for PalletizerStateMachine. Run with: pytest tests/test_state_machine.py -v"""

import asyncio
import json
import logging
import threading
import time
from pathlib import Path

import numpy as np
import pytest

from palletizer.grid import calculate_place_positions
from robot.motion import MotionController
from palletizer.state_machine import (
    PalletizerState,
    PalletizerContext,
    PalletizerStateMachine,
    States,
    TRANSITIONS,
)
from state_machine.core import StateMachine
from state_machine.decorators import on_enter_state
from transforms.coordinate import (
    camera_to_robot,
    camera_yaw_to_robot_yaw,
    fold_symmetric_yaw,
    orientation_delta_rad,
    yawed_orientation,
)


class _TestablePalletizerStateMachine(StateMachine):
    """Testable version with no-op entry handlers."""
    
    def __init__(self):
        super().__init__(states=States, transitions=TRANSITIONS, enable_last_state_recovery=False)
        self.context = PalletizerContext()
    
    @property
    def current_state(self) -> PalletizerState:
        mapping = {
            "ready": PalletizerState.IDLE,
            "fault": PalletizerState.FAULT,
            "Running_homing": PalletizerState.HOMING,
            "Running_picking": PalletizerState.PICKING,
            "Running_placing": PalletizerState.PLACING,
        }
        return mapping.get(self.state, PalletizerState.IDLE)
    
    @property
    def progress(self) -> dict:
        return {
            "state": self.current_state.name,
            "current_box": self.context.current_box_index,
            "total_boxes": self.context.total_boxes,
            "error": self.context.error_message if self.context.error_message else None,
        }
    
    def configure(self, rows, cols, box_size_mm, pallet_origin_mm) -> bool:
        if self.current_state != PalletizerState.IDLE:
            return False
        self.context.rows = rows
        self.context.cols = cols
        self.context.box_size_mm = box_size_mm
        self.context.pallet_origin_mm = pallet_origin_mm
        self.context.total_boxes = rows * cols
        self.context.current_box_index = 0
        return True
    
    def do_stop(self) -> bool:
        if self.current_state == PalletizerState.IDLE:
            return True
        try:
            self.trigger("stop")
            return True
        except Exception:
            return False
    
    def fault(self, message: str) -> bool:
        self.context.error_message = message
        try:
            self.trigger("to_fault")
            return True
        except Exception:
            return False
    
    def do_reset(self) -> bool:
        try:
            self.trigger("reset")
            self.context.error_message = ""
            return True
        except Exception:
            return False
    
    @on_enter_state(States.running.homing)
    def on_enter_homing(self, _):
        pass
    
    @on_enter_state(States.running.picking)
    def on_enter_picking(self, _):
        pass
    
    @on_enter_state(States.running.placing)
    def on_enter_placing(self, _):
        pass


def create_machine() -> _TestablePalletizerStateMachine:
    return _TestablePalletizerStateMachine()


class TestInitialState:
    def test_starts_in_idle(self):
        machine = create_machine()
        assert machine.current_state == PalletizerState.IDLE
    
    def test_progress_shows_idle(self):
        machine = create_machine()
        progress = machine.progress
        assert progress["state"] == "IDLE"
        assert progress["current_box"] == 0
        assert progress["error"] is None


class TestConfiguration:
    def test_configure_in_idle_succeeds(self):
        machine = create_machine()
        result = machine.configure(
            rows=3, cols=4,
            box_size_mm=(150.0, 150.0, 75.0),
            pallet_origin_mm=(500.0, -300.0, 150.0),
        )
        assert result is True
        assert machine.context.rows == 3
        assert machine.context.cols == 4
        assert machine.context.total_boxes == 12
    
    def test_configure_not_in_idle_fails(self):
        machine = create_machine()
        machine.trigger("start")
        result = machine.configure(
            rows=2, cols=2,
            box_size_mm=(100.0, 100.0, 50.0),
            pallet_origin_mm=(400.0, -200.0, 100.0),
        )
        assert result is False


class TestStateTransitions:
    def test_start_transitions_to_homing(self):
        machine = create_machine()
        machine.trigger("start")
        assert machine.current_state == PalletizerState.HOMING
    
    def test_homing_to_picking(self):
        machine = create_machine()
        machine.trigger("start")
        machine.trigger("finished_homing")
        assert machine.current_state == PalletizerState.PICKING
    
    def test_picking_to_placing(self):
        machine = create_machine()
        machine.trigger("start")
        machine.trigger("finished_homing")
        machine.trigger("finished_picking")
        assert machine.current_state == PalletizerState.PLACING
    
    def test_placing_to_picking_continues_cycle(self):
        machine = create_machine()
        machine.trigger("start")
        machine.trigger("finished_homing")
        machine.trigger("finished_picking")
        machine.trigger("finished_placing")
        assert machine.current_state == PalletizerState.PICKING
    
    def test_cycle_complete_homes_then_returns_to_idle(self):
        machine = create_machine()
        machine.trigger("start")
        machine.trigger("finished_homing")
        machine.trigger("finished_picking")
        machine.trigger("cycle_complete")
        assert machine.current_state == PalletizerState.HOMING
        machine.trigger("finished_rehoming")
        assert machine.current_state == PalletizerState.IDLE

    def test_queue_empty_homes_then_returns_to_picking(self):
        machine = create_machine()
        machine.trigger("start")
        machine.trigger("finished_homing")
        machine.trigger("finished_picking")
        machine.trigger("queue_empty")
        assert machine.current_state == PalletizerState.HOMING
        machine.trigger("finished_homing")
        assert machine.current_state == PalletizerState.PICKING


class TestStopAndReset:
    def test_stop_from_homing(self):
        machine = create_machine()
        machine.trigger("start")
        assert machine.do_stop() is True
        assert machine.current_state == PalletizerState.IDLE
    
    def test_stop_from_picking(self):
        machine = create_machine()
        machine.trigger("start")
        machine.trigger("finished_homing")
        assert machine.do_stop() is True
        assert machine.current_state == PalletizerState.IDLE
    
    def test_fault_and_reset(self):
        machine = create_machine()
        machine.fault("Test error")
        assert machine.current_state == PalletizerState.FAULT
        assert machine.context.error_message == "Test error"
        
        machine.do_reset()
        assert machine.current_state == PalletizerState.IDLE
        assert machine.context.error_message == ""


# ============================================================================
# Tests for PalletizerStateMachine
# ============================================================================

DETECTIONS_FILE = Path(__file__).resolve().parent.parent / "data" / "camera_detections.json"
STATE_LOGGER = "palletizer.state_machine"


def _camera_detections(count: int) -> list[tuple[float, float, float, float]]:
    detections = json.loads(DETECTIONS_FILE.read_text())["detections"]
    return [(d["x_mm"], d["y_mm"], d["z_mm"], d["yaw_deg"]) for d in detections[:count]]


class Stepping:
    """FakeMotion behaviour: travel to the approach pose in steps, halting if stop_motion() is called."""

    def __init__(self, steps: int = 100, step_s: float = 0.01):
        self.steps = steps
        self.step_s = step_s


START_POSE_M = [0.0, -0.4, 0.4]
DEFAULT_ORIENTATION = [0.0, float(np.pi), 0.0]


class FakeMotion:
    """
    Records motion calls. Each behaviour is a bool to return, an exception to
    raise, a threading.Event to block on (then succeed), or Stepping.
    """

    def __init__(self, home=True, pick=True, place=True):
        self.behaviour = {"home": home, "pick": pick, "place": place}
        self.calls: list[tuple[str, tuple]] = []
        self.pick_orientations: list = []
        self.place_orientations: list = []
        self.pose = list(START_POSE_M)
        self.stop_requested = threading.Event()
        self.stop_calls = 0

    def stop_motion(self):
        self.stop_calls += 1
        self.stop_requested.set()

    def clear_stop(self):
        self.stop_requested.clear()

    def _act(self, name: str, *args):
        self.calls.append((name, args))
        behaviour = self.behaviour[name]
        if isinstance(behaviour, BaseException):
            raise behaviour
        if isinstance(behaviour, threading.Event):
            behaviour.wait(5.0)
            return True
        if isinstance(behaviour, Stepping):
            target = START_POSE_M if name == "home" else _approach_pose(args[0])
            return self._step_towards(target, behaviour)
        return behaviour

    def _step_towards(self, target: list[float], stepping: Stepping) -> bool:
        start = list(self.pose)
        for i in range(1, stepping.steps + 1):
            if self.stop_requested.is_set():
                return False
            self.pose = [s + (t - s) * i / stepping.steps for s, t in zip(start, target)]
            time.sleep(stepping.step_s)
        return True

    def calls_named(self, name: str) -> list[tuple]:
        return [args for call_name, args in self.calls if call_name == name]

    def move_to_home(self):
        return self._act("home")

    def get_default_orientation(self):
        return list(DEFAULT_ORIENTATION)

    def move_to_pick(self, position, orientation=None):
        self.pick_orientations.append(orientation)
        return self._act("pick", list(position))

    def move_to_place(self, position, orientation=None):
        self.place_orientations.append(orientation)
        return self._act("place", list(position))


def _approach_pose(position_m: list[float]) -> list[float]:
    x, y, z = position_m
    return [x, y, z + MotionController.APPROACH_HEIGHT_OFFSET]


def _machine(motion, *, rows=None, cols=None, detections=0, **timeouts) -> PalletizerStateMachine:
    machine = PalletizerStateMachine(motion=motion)
    machine.HOMING_TIMEOUT_S = timeouts.get("homing", 2.0)
    machine.PICK_TIMEOUT_S = timeouts.get("pick", 2.0)
    machine.PLACE_TIMEOUT_S = timeouts.get("place", 2.0)
    machine.DETECTION_WAIT_S = timeouts.get("detection", 0.3)
    machine.DETECTION_POLL_S = 0.005
    if rows is not None:
        assert machine.configure(
            rows=rows, cols=cols,
            box_size_mm=(100.0, 100.0, 50.0),
            pallet_origin_mm=(400.0, -200.0, 100.0),
        )
    machine.context.pending_detections_mm.extend(_camera_detections(detections))
    return machine


async def _wait_until(predicate, timeout: float = 2.0) -> None:
    loop = asyncio.get_running_loop()
    deadline = loop.time() + timeout
    while not predicate():
        if loop.time() > deadline:
            raise AssertionError("condition not met before timeout")
        await asyncio.sleep(0.005)


def _in_state(machine, state: PalletizerState):
    return lambda: machine.current_state == state


async def _assert_motion_ceased(motion, expected_calls: list[str], settle_s: float = 0.1) -> None:
    """
    Assert a halt was commanded, and the call log is exactly expected_calls
    and stays that way after settle_s.
    """
    assert motion.stop_calls >= 1
    assert [name for name, _ in motion.calls] == expected_calls
    await asyncio.sleep(settle_s)
    assert [name for name, _ in motion.calls] == expected_calls


def _state_change_messages(caplog) -> list[str]:
    return [
        r.getMessage() for r in caplog.records
        if r.name == STATE_LOGGER and r.getMessage().startswith("State ")
    ]


class TestConfigureComputesPlacePositions:
    def test_configure_fills_place_positions_from_grid(self):
        machine = _machine(FakeMotion(), rows=2, cols=2)
        assert machine.context.place_positions == calculate_place_positions(
            2, 2, (100.0, 100.0, 50.0), (400.0, -200.0, 100.0), spacing_mm=10.0
        )

    def test_invalid_grid_is_rejected_and_context_unchanged(self):
        machine = _machine(FakeMotion(), rows=2, cols=2)
        before = list(machine.context.place_positions)
        assert machine.configure(
            rows=0, cols=2,
            box_size_mm=(100.0, 100.0, 50.0),
            pallet_origin_mm=(400.0, -200.0, 100.0),
        ) is False
        assert machine.context.rows == 2
        assert machine.context.place_positions == before


class TestHomingCallback:
    def test_homing_success_reaches_picking_when_detection_present(self):
        pick_gate = threading.Event()
        motion = FakeMotion(pick=pick_gate)
        machine = _machine(motion, rows=1, cols=1, detections=1)

        async def scenario():
            try:
                assert machine.begin() is True
                await _wait_until(_in_state(machine, PalletizerState.PICKING))
                await _wait_until(lambda: motion.calls_named("pick"))
                assert motion.calls_named("home") == [()]
                assert machine.state == States.running.picking.name
                assert machine.current_state == PalletizerState.PICKING
            finally:
                pick_gate.set()

        asyncio.run(scenario())

    def test_home_move_returns_false_faults_and_never_starts_pick(self):
        motion = FakeMotion(home=False)
        # A queued detection means the failed home is the only thing that can block the pick.
        machine = _machine(motion, rows=1, cols=1, detections=1)

        async def scenario():
            machine.begin()
            await _wait_until(_in_state(machine, PalletizerState.FAULT))
            await _assert_motion_ceased(motion, ["home"])

        asyncio.run(scenario())
        assert machine.current_state == PalletizerState.FAULT
        assert "Homing failed" in machine.context.error_message

    def test_home_move_raises_faults_and_never_starts_pick(self):
        motion = FakeMotion(home=RuntimeError("rtde dropped"))
        machine = _machine(motion, rows=1, cols=1, detections=1)

        async def scenario():
            machine.begin()
            await _wait_until(_in_state(machine, PalletizerState.FAULT))
            await _assert_motion_ceased(motion, ["home"])

        asyncio.run(scenario())
        assert machine.current_state == PalletizerState.FAULT
        assert "rtde dropped" in machine.context.error_message

    def test_missing_motion_controller_faults(self):
        machine = _machine(None, rows=1, cols=1, detections=1)

        async def scenario():
            machine.begin()
            await _wait_until(_in_state(machine, PalletizerState.FAULT))

        asyncio.run(scenario())
        assert "not configured" in machine.context.error_message


class TestPickingCallback:
    def test_queued_detection_is_transformed_and_picked_in_meters(self):
        place_gate = threading.Event()
        motion = FakeMotion(place=place_gate)
        machine = _machine(motion, rows=1, cols=1, detections=1)
        detection = _camera_detections(1)[0]

        async def scenario():
            try:
                machine.begin()
                await _wait_until(_in_state(machine, PalletizerState.PLACING))
            finally:
                place_gate.set()

        asyncio.run(scenario())
        expected_mm = camera_to_robot(np.array(detection[:3]))
        [(pick_m,)] = motion.calls_named("pick")
        assert np.allclose(pick_m, expected_mm / 1000.0)
        assert np.allclose(machine.context.pick_position, expected_mm)
        assert len(machine.context.pending_detections_mm) == 0

    @staticmethod
    def _pick_one(detection, box_size_mm=(100.0, 100.0, 50.0)):
        motion = FakeMotion()
        machine = _machine(motion, detections=0)
        assert machine.configure(
            rows=1, cols=1, box_size_mm=box_size_mm, pallet_origin_mm=(400.0, -200.0, 100.0)
        )
        machine.context.pending_detections_mm.append(detection)

        async def scenario():
            machine.begin()
            await _wait_until(_in_state(machine, PalletizerState.IDLE))

        asyncio.run(scenario())
        [orientation] = motion.pick_orientations
        return motion, machine, orientation

    def test_yaw_15_rotates_pick_orientation_about_base_z(self, caplog):
        caplog.set_level(logging.INFO, logger=STATE_LOGGER)
        x, y, z, _ = _camera_detections(1)[0]

        motion, _, orientation = self._pick_one((x, y, z, 15.0))

        expected = yawed_orientation(DEFAULT_ORIENTATION, camera_yaw_to_robot_yaw(15.0))
        assert np.allclose(orientation, expected)
        assert np.degrees(orientation_delta_rad(DEFAULT_ORIENTATION, orientation)) == pytest.approx(14.899, abs=1e-3)
        assert any(
            "yaw 15.0 deg" in r.getMessage() and "tool yaw 14.9 deg" in r.getMessage()
            for r in caplog.records
        )

    def test_yaw_0_uses_default_orientation_unchanged(self):
        x, y, z, _ = _camera_detections(1)[0]
        _, _, orientation = self._pick_one((x, y, z, 0.0))
        assert list(orientation) == DEFAULT_ORIENTATION

    def test_place_keeps_default_orientation_after_yawed_pick(self):
        motion, _, _ = self._pick_one(_camera_detections(2)[1])
        assert motion.place_orientations == [None]

    @pytest.mark.parametrize(
        "box_size_mm, period, limit_deg",
        [((100.0, 100.0, 50.0), np.pi / 2.0, 45.0), ((150.0, 100.0, 50.0), np.pi, 90.0)],
    )
    def test_yaw_folds_by_box_symmetry(self, box_size_mm, period, limit_deg):
        x, y, z, _ = _camera_detections(1)[0]

        _, _, orientation = self._pick_one((x, y, z, 120.0), box_size_mm=box_size_mm)

        expected_yaw = fold_symmetric_yaw(camera_yaw_to_robot_yaw(120.0), period)
        assert np.allclose(orientation, yawed_orientation(DEFAULT_ORIENTATION, expected_yaw))
        assert np.degrees(orientation_delta_rad(DEFAULT_ORIENTATION, orientation)) <= limit_deg + 1e-9

    def test_malformed_detection_faults_without_pick(self):
        motion = FakeMotion()
        machine = _machine(motion, rows=1, cols=1)
        machine.context.pending_detections_mm.append((50.0, -30.0, -631.8))

        async def scenario():
            machine.begin()
            await _wait_until(_in_state(machine, PalletizerState.FAULT))

        asyncio.run(scenario())
        assert "invalid detection" in machine.context.error_message
        assert motion.calls_named("pick") == []

    def test_pick_returns_false_faults_and_motion_ceases(self):
        motion = FakeMotion(pick=False)
        machine = _machine(motion, rows=1, cols=1, detections=1)

        async def scenario():
            machine.begin()
            await _wait_until(_in_state(machine, PalletizerState.FAULT))
            await _assert_motion_ceased(motion, ["home", "pick"])

        asyncio.run(scenario())
        assert machine.current_state == PalletizerState.FAULT
        assert "Picking" in machine.context.error_message

    def test_unreachable_pick_target_faults_and_motion_ceases(self):
        motion = FakeMotion(pick=ValueError("unreachable"))
        machine = _machine(motion, rows=1, cols=1, detections=1)

        async def scenario():
            machine.begin()
            await _wait_until(_in_state(machine, PalletizerState.FAULT))
            await _assert_motion_ceased(motion, ["home", "pick"])

        asyncio.run(scenario())
        assert machine.current_state == PalletizerState.FAULT
        assert "unreachable" in machine.context.error_message

    def test_empty_queue_faults_after_wait_without_motion(self):
        motion = FakeMotion()
        machine = _machine(motion, rows=1, cols=1, detections=0, detection=0.05)

        async def scenario():
            machine.begin()
            await _wait_until(_in_state(machine, PalletizerState.FAULT))

        asyncio.run(scenario())
        assert "No detection" in machine.context.error_message
        assert motion.calls_named("pick") == []

    def test_detection_queued_during_wait_is_picked(self):
        motion = FakeMotion()
        machine = _machine(motion, rows=1, cols=1, detections=0, detection=2.0)

        async def scenario():
            machine.begin()
            await _wait_until(_in_state(machine, PalletizerState.PICKING))
            await asyncio.sleep(0.05)
            assert motion.calls_named("pick") == []
            machine.context.pending_detections_mm.append(_camera_detections(1)[0])
            await _wait_until(lambda: machine.context.current_box_index == 1)
            await _wait_until(_in_state(machine, PalletizerState.IDLE))

        asyncio.run(scenario())
        assert len(motion.calls_named("pick")) == 1


class TestPlacingCallback:
    def test_full_2x2_cycle_places_grid_in_order_and_returns_to_idle(self):
        motion = FakeMotion()
        machine = _machine(motion, rows=2, cols=2, detections=4)

        async def scenario():
            machine.begin()
            await _wait_until(lambda: machine.context.current_box_index == 4)
            await _wait_until(_in_state(machine, PalletizerState.IDLE))

        asyncio.run(scenario())
        placed = [args[0] for args in motion.calls_named("place")]
        expected = [[c / 1000.0 for c in slot] for slot in machine.context.place_positions]
        assert np.allclose(placed, expected)
        assert len(motion.calls_named("pick")) == 4

    def test_cycle_complete_homes_arm_before_idle(self):
        motion = FakeMotion()
        machine = _machine(motion, rows=1, cols=1, detections=1)

        async def scenario():
            machine.begin()
            await _wait_until(_in_state(machine, PalletizerState.IDLE))

        asyncio.run(scenario())
        assert [name for name, _ in motion.calls] == ["home", "pick", "place", "home"]
        assert machine.context.current_box_index == 1

    def test_cycle_complete_home_failure_faults(self):
        place_gate = threading.Event()
        motion = FakeMotion(place=place_gate)
        machine = _machine(motion, rows=1, cols=1, detections=1)

        async def scenario():
            machine.begin()
            await _wait_until(lambda: motion.calls_named("place"))
            motion.behaviour["home"] = False
            place_gate.set()
            await _wait_until(_in_state(machine, PalletizerState.FAULT))

        asyncio.run(scenario())
        assert "Homing failed" in machine.context.error_message
        assert machine.context.current_box_index == 1

    def test_empty_queue_after_place_homes_then_waits_for_detection(self):
        motion = FakeMotion()
        machine = _machine(motion, rows=2, cols=1, detections=1, detection=2.0)

        async def scenario():
            machine.begin()
            await _wait_until(lambda: len(motion.calls_named("home")) == 2)
            await _wait_until(_in_state(machine, PalletizerState.PICKING))
            await asyncio.sleep(0.05)
            assert [name for name, _ in motion.calls] == ["home", "pick", "place", "home"]

            machine.context.pending_detections_mm.append(_camera_detections(2)[1])
            await _wait_until(_in_state(machine, PalletizerState.IDLE))

        asyncio.run(scenario())
        assert [name for name, _ in motion.calls] == [
            "home", "pick", "place", "home", "pick", "place", "home",
        ]
        assert machine.context.current_box_index == 2

    def test_queued_detection_after_place_picks_without_homing(self):
        motion = FakeMotion()
        machine = _machine(motion, rows=2, cols=1, detections=2)

        async def scenario():
            machine.begin()
            await _wait_until(_in_state(machine, PalletizerState.IDLE))

        asyncio.run(scenario())
        assert [name for name, _ in motion.calls] == [
            "home", "pick", "place", "pick", "place", "home",
        ]

    def test_boxes_remaining_returns_to_picking(self):
        motion = FakeMotion()
        machine = _machine(motion, rows=2, cols=1, detections=1, detection=2.0)

        async def scenario():
            machine.begin()
            await _wait_until(lambda: machine.context.current_box_index == 1)
            await _wait_until(_in_state(machine, PalletizerState.PICKING))
            machine.stop()

        asyncio.run(scenario())
        assert len(motion.calls_named("place")) == 1

    def test_place_returns_false_faults_and_keeps_index(self):
        motion = FakeMotion(place=False)
        machine = _machine(motion, rows=1, cols=1, detections=1)

        async def scenario():
            machine.begin()
            await _wait_until(_in_state(machine, PalletizerState.FAULT))

        asyncio.run(scenario())
        assert "Placing" in machine.context.error_message
        assert machine.context.current_box_index == 0

    def test_place_raises_faults_and_keeps_index(self):
        motion = FakeMotion(place=RuntimeError("gripper failed close"))
        machine = _machine(motion, rows=1, cols=1, detections=1)

        async def scenario():
            machine.begin()
            await _wait_until(_in_state(machine, PalletizerState.FAULT))

        asyncio.run(scenario())
        assert "gripper failed close" in machine.context.error_message
        assert machine.context.current_box_index == 0

    def test_unconfigured_grid_faults_on_missing_slot(self):
        motion = FakeMotion()
        machine = _machine(motion, detections=1)

        async def scenario():
            machine.begin()
            await _wait_until(_in_state(machine, PalletizerState.FAULT))

        asyncio.run(scenario())
        assert "No place position" in machine.context.error_message
        assert motion.calls_named("place") == []

    def test_begin_after_completed_cycle_restarts_from_first_slot(self):
        motion = FakeMotion()
        machine = _machine(motion, rows=1, cols=1, detections=2)

        async def scenario():
            for _ in range(2):
                machine.begin()
                await _wait_until(lambda: machine.context.current_box_index == 1)
                await _wait_until(_in_state(machine, PalletizerState.IDLE))

        asyncio.run(scenario())
        assert len(motion.calls_named("place")) == 2


class TestStopAndTimeout:
    def test_stop_during_move_drops_late_result(self):
        home_gate = threading.Event()
        motion = FakeMotion(home=home_gate)
        machine = _machine(motion, rows=1, cols=1, detections=1)

        async def scenario():
            try:
                machine.begin()
                await _wait_until(lambda: motion.calls_named("home"))
                assert machine.stop() is True
            finally:
                home_gate.set()
            await asyncio.sleep(0.1)

        asyncio.run(scenario())
        assert machine.current_state == PalletizerState.IDLE
        assert machine.context.error_message == ""
        assert motion.calls_named("pick") == []

    def test_home_exceeding_timeout_faults_with_timeout_error(self):
        home_gate = threading.Event()
        motion = FakeMotion(home=home_gate)
        machine = _machine(motion, rows=1, cols=1, detections=1, homing=0.05)

        async def scenario():
            try:
                machine.begin()
                await _wait_until(_in_state(machine, PalletizerState.FAULT))
            finally:
                home_gate.set()
            await _assert_motion_ceased(motion, ["home"])

        asyncio.run(scenario())
        assert machine.current_state == PalletizerState.FAULT
        assert machine.context.error_message == "Homing timed out after 0.05 s"

    def test_stop_during_pick_approach_halts_arm_short_of_approach_pose(self):
        motion = FakeMotion(pick=Stepping(steps=100, step_s=0.01))
        machine = _machine(motion, rows=1, cols=1, detections=1)

        async def scenario():
            machine.begin()
            await _wait_until(lambda: motion.calls_named("pick") and motion.pose != START_POSE_M)
            assert machine.stop() is True
            await asyncio.sleep(0.05)
            pose_after_stop = list(motion.pose)
            await asyncio.sleep(0.1)
            assert motion.pose == pose_after_stop

        asyncio.run(scenario())
        [(pick_m,)] = motion.calls_named("pick")
        assert motion.stop_calls == 1
        assert not np.allclose(motion.pose, _approach_pose(pick_m))
        assert machine.current_state == PalletizerState.IDLE
        assert machine.context.error_message == ""
        assert motion.calls_named("place") == []


class TestStopEdgeCases:
    def test_stop_while_idle_is_noop_returning_true(self):
        motion = FakeMotion()
        machine = _machine(motion, rows=1, cols=1, detections=1)

        assert machine.stop() is True
        assert machine.current_state == PalletizerState.IDLE
        assert motion.stop_calls == 0
        assert motion.calls == []

    def test_stop_during_place_halts_arm_short_of_approach_pose(self):
        motion = FakeMotion(place=Stepping(steps=100, step_s=0.01))
        machine = _machine(motion, rows=1, cols=1, detections=1)

        async def scenario():
            machine.begin()
            await _wait_until(lambda: motion.calls_named("place"))
            assert machine.stop() is True
            await asyncio.sleep(0.05)
            pose_after_stop = list(motion.pose)
            await asyncio.sleep(0.1)
            assert motion.pose == pose_after_stop

        asyncio.run(scenario())
        [(place_m,)] = motion.calls_named("place")
        assert motion.stop_calls == 1
        assert not np.allclose(motion.pose, _approach_pose(place_m))
        assert machine.current_state == PalletizerState.IDLE
        assert machine.context.error_message == ""
        assert machine.context.current_box_index == 0


class TestResetHomes:
    def test_stop_then_reset_homes_arm_and_returns_to_idle(self, caplog):
        caplog.set_level(logging.INFO, logger=STATE_LOGGER)
        motion = FakeMotion(pick=Stepping(steps=100, step_s=0.01))
        machine = _machine(motion, rows=1, cols=1, detections=1)

        async def scenario():
            machine.begin()
            await _wait_until(lambda: motion.calls_named("pick"))
            machine.stop()
            await _wait_until(_in_state(machine, PalletizerState.IDLE))

            assert machine.reset() is True
            assert machine.current_state == PalletizerState.HOMING
            await _wait_until(lambda: len(motion.calls_named("home")) == 2)
            await _wait_until(_in_state(machine, PalletizerState.IDLE))

        asyncio.run(scenario())
        assert len(motion.calls_named("pick")) == 1
        assert _state_change_messages(caplog)[-2:] == [
            "State ready -> Running_homing (trigger=rehome)",
            "State Running_homing -> ready (trigger=finished_rehoming)",
        ]

    def test_fault_then_reset_homes_clears_error_and_does_not_restart_cycle(self):
        motion = FakeMotion(pick=False)
        machine = _machine(motion, rows=2, cols=1, detections=2)

        async def scenario():
            machine.begin()
            await _wait_until(_in_state(machine, PalletizerState.FAULT))

            assert machine.reset() is True
            assert machine.context.error_message == ""
            await _wait_until(lambda: len(motion.calls_named("home")) == 2)
            await _wait_until(_in_state(machine, PalletizerState.IDLE))
            await asyncio.sleep(0.05)

        asyncio.run(scenario())
        assert machine.current_state == PalletizerState.IDLE
        assert len(motion.calls_named("pick")) == 1
        assert len(machine.context.pending_detections_mm) == 1

    def test_reset_home_failure_faults_again(self):
        motion = FakeMotion(pick=False)
        machine = _machine(motion, rows=1, cols=1, detections=1)

        async def scenario():
            machine.begin()
            await _wait_until(_in_state(machine, PalletizerState.FAULT))
            motion.behaviour["home"] = False

            machine.reset()
            await _wait_until(lambda: len(motion.calls_named("home")) == 2)
            await _wait_until(_in_state(machine, PalletizerState.FAULT))

        asyncio.run(scenario())
        assert "Homing failed" in machine.context.error_message

    def test_reset_rejected_while_running(self):
        pick_gate = threading.Event()
        motion = FakeMotion(pick=pick_gate)
        machine = _machine(motion, rows=1, cols=1, detections=1)

        async def scenario():
            try:
                machine.begin()
                await _wait_until(lambda: motion.calls_named("pick"))
                assert machine.reset() is False
                assert machine.current_state == PalletizerState.PICKING
            finally:
                pick_gate.set()

        asyncio.run(scenario())
        assert len(motion.calls_named("home")) == 1


class TestStateMachineLogging:
    def test_full_cycle_logs_each_state_change_in_order(self, caplog):
        caplog.set_level(logging.INFO, logger=STATE_LOGGER)
        motion = FakeMotion()
        machine = _machine(motion, rows=2, cols=1, detections=2)

        async def scenario():
            machine.begin()
            await _wait_until(lambda: machine.context.current_box_index == 2)
            await _wait_until(_in_state(machine, PalletizerState.IDLE))

        asyncio.run(scenario())
        assert _state_change_messages(caplog) == [
            "State ready -> Running_homing (trigger=start)",
            "State Running_homing -> Running_picking (trigger=finished_homing)",
            "State Running_picking -> Running_placing (trigger=finished_picking)",
            "State Running_placing -> Running_picking (trigger=finished_placing)",
            "State Running_picking -> Running_placing (trigger=finished_picking)",
            "State Running_placing -> Running_homing (trigger=cycle_complete)",
            "State Running_homing -> ready (trigger=finished_rehoming)",
        ]

    def test_fault_logs_error_with_message(self, caplog):
        caplog.set_level(logging.INFO, logger=STATE_LOGGER)
        machine = _machine(FakeMotion(home=False), rows=1, cols=1, detections=1)

        async def scenario():
            machine.begin()
            await _wait_until(_in_state(machine, PalletizerState.FAULT))

        asyncio.run(scenario())
        errors = [
            r.getMessage() for r in caplog.records
            if r.name == STATE_LOGGER and r.levelno == logging.ERROR
        ]
        assert any("Homing failed" in message for message in errors)
        assert "State Running_homing -> fault (trigger=to_fault)" in _state_change_messages(caplog)
