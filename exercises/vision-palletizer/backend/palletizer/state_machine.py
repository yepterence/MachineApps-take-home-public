"""
Palletizer State Machine

Manages the lifecycle of palletizing operations using vention-state-machine.
Documentation: https://docs.vention.io/docs/state-machine
"""

import asyncio
import logging
from collections import deque
from enum import Enum, auto
from typing import TYPE_CHECKING, Any, Callable, Coroutine, Optional, Sequence
from dataclasses import dataclass, field

import numpy as np
from state_machine.core import StateMachine, BaseStates, BaseTriggers
from state_machine.defs import StateGroup, State, Trigger
from state_machine.decorators import on_enter_state, on_state_change

from palletizer.grid import calculate_place_positions
from transforms.coordinate import (
    camera_to_robot,
    camera_yaw_to_robot_yaw,
    fold_symmetric_yaw,
    yawed_orientation,
)

if TYPE_CHECKING:
    from robot.motion import MotionController

logger = logging.getLogger(__name__)


class PalletizerState(Enum):
    """Palletizer operation states."""
    IDLE = auto()
    HOMING = auto()
    PICKING = auto()
    PLACING = auto()
    FAULT = auto()


class Running(StateGroup):
    """Active operation states."""
    homing: State = State()
    picking: State = State()
    placing: State = State()


class States:
    running = Running()


class Triggers:
    """Named events that initiate transitions."""
    finished_homing = Trigger("finished_homing")
    finished_picking = Trigger("finished_picking")
    finished_placing = Trigger("finished_placing")
    cycle_complete = Trigger("cycle_complete")
    queue_empty = Trigger("queue_empty")
    stop = Trigger("stop")
    rehome = Trigger("rehome")
    finished_rehoming = Trigger("finished_rehoming")


TRANSITIONS = [
    Trigger("start").transition("ready", States.running.homing),
    Triggers.rehome.transition("ready", States.running.homing),
    Triggers.finished_rehoming.transition(States.running.homing, "ready"),
    Triggers.finished_homing.transition(States.running.homing, States.running.picking),
    Triggers.finished_picking.transition(States.running.picking, States.running.placing),
    Triggers.finished_placing.transition(States.running.placing, States.running.picking),
    # Both home the arm: cycle_complete then ends in IDLE (finished_rehoming),
    # queue_empty waits in PICKING for the next detection (finished_homing).
    Triggers.cycle_complete.transition(States.running.placing, States.running.homing),
    Triggers.queue_empty.transition(States.running.placing, States.running.homing),
    Triggers.stop.transition(States.running.homing, "ready"),
    Triggers.stop.transition(States.running.picking, "ready"),
    Triggers.stop.transition(States.running.placing, "ready"),
]


@dataclass
class PalletizerContext:
    """Shared context for state machine operations."""
    rows: int = 2
    cols: int = 2
    box_size_mm: tuple[float, float, float] = (100.0, 100.0, 50.0)
    pallet_origin_mm: tuple[float, float, float] = (400.0, -200.0, 100.0)
    current_box_index: int = 0
    total_boxes: int = 0
    spacing_mm: float = 10.0
    # Camera-frame detections (x, y, z mm, yaw deg), oldest first; PICKING consumes one per box.
    pending_detections_mm: deque[tuple[float, float, float, float]] = field(default_factory=deque)
    # Robot-frame (mm) result of the latest pick transform.
    pick_position: Optional[tuple[float, float, float]] = None
    place_positions: list[tuple[float, float, float]] = field(default_factory=list)
    error_message: str = ""


def _fmt_mm(point: Sequence[float]) -> str:
    return "(" + ", ".join(f"{float(v):.1f}" for v in point) + ")"


class PalletizerStateMachine(StateMachine):
    """
    State machine for palletizing operations.
    
    Usage:
        machine = PalletizerStateMachine(motion=MotionController(connection))
        machine.begin()  # Transitions to HOMING; must run inside an event loop
    """

    HOMING_TIMEOUT_S = 30.0
    PICK_TIMEOUT_S = 60.0
    PLACE_TIMEOUT_S = 60.0
    DETECTION_WAIT_S = 30.0
    DETECTION_POLL_S = 0.05
    
    def __init__(self, motion: Optional["MotionController"] = None):
        super().__init__(
            states=States,
            transitions=TRANSITIONS,
            enable_last_state_recovery=False,
        )
        self.context = PalletizerContext()
        self.motion = motion
        # Bumped on every running-state entry so a late result from an earlier
        # entry of the same state (e.g. stop then start) cannot advance this one.
        self._step_token = 0
        self._logged_state = self.state
        # True when HOMING was entered by reset() or cycle completion: finish in IDLE instead of picking.
        self._home_only = False
    
    @property
    def current_state(self) -> PalletizerState:
        """Get current state. Note: library uses format 'Running_homing' not 'running.homing'."""
        state_str = self.state
        mapping = {
            "ready": PalletizerState.IDLE,
            "fault": PalletizerState.FAULT,
            "Running_homing": PalletizerState.HOMING,
            "Running_picking": PalletizerState.PICKING,
            "Running_placing": PalletizerState.PLACING,
        }
        return mapping.get(state_str, PalletizerState.IDLE)
    
    @property
    def progress(self) -> dict:
        """Get current progress: state, current_box, total_boxes, error."""
        return {
            "state": self.current_state.name,
            "current_box": self.context.current_box_index,
            "total_boxes": self.context.total_boxes,
            "error": self.context.error_message if self.context.error_message else None,
        }
    
    def configure(
        self,
        rows: int,
        cols: int,
        box_size_mm: tuple[float, float, float],
        pallet_origin_mm: tuple[float, float, float],
    ) -> bool:
        """Configure palletizing parameters and compute place slots. Only valid in IDLE state."""
        if self.current_state != PalletizerState.IDLE:
            logger.warning("Palletizing Configuration rejected in state %s", self.current_state.name)
            return False

        try:
            positions = calculate_place_positions(
                rows,
                cols,
                box_size_mm,
                pallet_origin_mm,
                spacing_mm=self.context.spacing_mm,
            )
        except ValueError as exc:
            logger.error("Palletizing Configuration rejected: %s", exc)
            return False

        self.context.rows = rows
        self.context.cols = cols
        self.context.box_size_mm = box_size_mm
        self.context.pallet_origin_mm = pallet_origin_mm
        self.context.total_boxes = rows * cols
        self.context.current_box_index = 0
        self.context.place_positions = positions
        logger.info(
            "Configured %dx%d grid: %d place slots, box %s mm, origin %s mm, spacing %.1f mm",
            rows,
            cols,
            len(positions),
            _fmt_mm(box_size_mm),
            _fmt_mm(pallet_origin_mm),
            self.context.spacing_mm,
        )
        return True
    
    def begin(self) -> bool:
        """Start the palletizing sequence. Must be called from a running event loop."""
        if self.current_state != PalletizerState.IDLE:
            logger.warning("Start rejected in state %s", self.current_state.name)
            return False
        self.context.current_box_index = 0
        self._home_only = False
        logger.info(
            "Start requested: %d boxes, %d detections queued",
            len(self.context.place_positions),
            len(self.context.pending_detections_mm),
        )
        try:
            self.trigger("start")
            return True
        except Exception:
            logger.exception("Start failed")
            return False
    
    def stop(self) -> bool:
        """Halt any in-flight motion and return to IDLE."""
        logger.info("Stop requested in state %s", self.current_state.name)
        if self.current_state == PalletizerState.IDLE:
            return True
        self._halt_motion()
        try:
            self.trigger("stop")
            return True
        except Exception:
            logger.exception("Stop failed in state %s", self.current_state.name)
            return False
    
    def reset(self) -> bool:
        """
        Recover to IDLE by homing the arm. Valid from FAULT (clears the error)
        or from IDLE (e.g. after stop); passes through HOMING, and a failed
        home faults again.

        Returns:
            True if the home move was started.
        """
        state = self.current_state
        logger.info("Reset requested in state %s", state.name)
        if state not in (PalletizerState.FAULT, PalletizerState.IDLE):
            logger.warning("Reset rejected in state %s; stop first", state.name)
            return False
        try:
            if state == PalletizerState.FAULT:
                self.trigger(BaseTriggers.RESET.value)
                self.context.error_message = ""
            self._home_only = True
            self.trigger(Triggers.rehome.name)
        except Exception:
            logger.exception("Reset failed in state %s", self.current_state.name)
            return False
        return self.current_state == PalletizerState.HOMING
    
    def fault(self, message: str) -> bool:
        """Halt any in-flight motion and transition to FAULT with an error message."""
        logger.error("Fault: %s", message)
        self._halt_motion()
        self.context.error_message = message
        try:
            self.trigger(BaseTriggers.TO_FAULT.value)
            return True
        except Exception:
            logger.exception("Fault transition failed")
            return False

    # State entry callbacks only spawn work: transitions run synchronously, so
    # blocking here would stall /status and /stop for the whole motion.
    
    @on_enter_state(States.running.homing)
    def on_enter_homing(self, _):
        """Spawn the home move; triggers finished_homing on success."""
        self._spawn_step("Homing", self._home_step)
    
    @on_enter_state(States.running.picking)
    def on_enter_picking(self, _):
        """Spawn: wait for a queued detection, transform it, pick it; triggers finished_picking."""
        self._spawn_step("Picking", self._pick_step)
    
    @on_enter_state(States.running.placing)
    def on_enter_placing(self, _):
        """Spawn the place into the current grid slot; triggers finished_placing or cycle_complete."""
        self._spawn_step("Placing", self._place_step)
    
    @on_state_change
    def on_any_state_change(self, old_state: str, new_state: str, trigger: str):
        """Called on every state transition. Useful for logging."""
        # Wildcard transitions (to_fault) report the parent group ("Running") as
        # old_state, so track the leaf ourselves to keep the log precise.
        previous, self._logged_state = self._logged_state, self.state
        logger.info("State %s -> %s (trigger=%s)", previous, self.state, trigger)
        if self.state == BaseStates.FAULT.value:
            logger.warning("Entered FAULT: %s", self.context.error_message)

    # Step coroutines

    def _spawn_step(
        self,
        step_name: str,
        step: Callable[[int], Coroutine[Any, Any, None]],
    ) -> None:
        self._step_token += 1
        coro = step(self._step_token)
        try:
            self.spawn(coro)
        except RuntimeError:
            coro.close()
            self.fault(f"{step_name} failed: no running event loop")

    def _is_current_step(self, token: int, state_name: str) -> bool:
        return self._step_token == token and self.state == state_name

    def _halt_motion(self) -> None:
        if self.motion is not None:
            self.motion.stop_motion()

    async def _home_step(self, token: int) -> None:
        home_only = self._home_only
        logger.info("Homing started%s", " (ending in IDLE)" if home_only else "")
        await self._run_motion(
            token,
            States.running.homing.name,
            "Homing",
            self.HOMING_TIMEOUT_S,
            "move_to_home",
            (),
            lambda: (
                Triggers.finished_rehoming.name if home_only else Triggers.finished_homing.name
            ),
        )

    async def _pick_step(self, token: int) -> None:
        state_name = States.running.picking.name
        box = f"{self.context.current_box_index + 1}/{len(self.context.place_positions)}"
        detection = await self._wait_for_detection(token, state_name)
        if detection is None:
            return

        try:
            x, y, z, yaw_deg = detection
            robot_mm = camera_to_robot(np.asarray((x, y, z), dtype=float))
            tool_yaw = self._pick_tool_yaw(yaw_deg)
        except (TypeError, ValueError) as exc:
            self.fault(f"Picking box {box} failed: invalid detection {detection}: {exc}")
            return

        orientation = None
        if self.motion is not None:
            orientation = [
                float(v) for v in yawed_orientation(self.motion.get_default_orientation(), tool_yaw)
            ]

        self.context.pick_position = (float(robot_mm[0]), float(robot_mm[1]), float(robot_mm[2]))
        logger.info(
            "Picking box %s: camera %s mm yaw %.1f deg -> robot %s mm, tool yaw %.1f deg",
            box,
            _fmt_mm((x, y, z)),
            float(yaw_deg),
            _fmt_mm(robot_mm),
            float(np.degrees(tool_yaw)),
        )
        await self._run_motion(
            token,
            state_name,
            f"Picking box {box}",
            self.PICK_TIMEOUT_S,
            "move_to_pick",
            ([float(v) / 1000.0 for v in robot_mm], orientation),
            lambda: Triggers.finished_picking.name,
        )

    def _pick_tool_yaw(self, yaw_deg: float) -> float:
        """Base-Z tool yaw for a detection, folded to the smallest equivalent wrist turn."""
        box_x, box_y, _ = self.context.box_size_mm
        period = np.pi / 2.0 if np.isclose(box_x, box_y) else np.pi
        return fold_symmetric_yaw(camera_yaw_to_robot_yaw(yaw_deg), period)

    async def _place_step(self, token: int) -> None:
        state_name = States.running.placing.name
        index = self.context.current_box_index
        positions = self.context.place_positions
        if index >= len(positions):
            self.fault(f"No place position for box {index} ({len(positions)} slots configured)")
            return

        slot = positions[index]
        box = f"{index + 1}/{len(positions)}"
        logger.info("Placing box %s at slot %s mm", box, _fmt_mm(slot))

        def on_success() -> str:
            self.context.current_box_index = index + 1
            if self.context.current_box_index >= len(positions):
                logger.info("Cycle complete: %d boxes placed; homing", self.context.current_box_index)
                self._home_only = True
                return Triggers.cycle_complete.name
            if not self.context.pending_detections_mm:
                logger.info("Detection queue empty after box %s; homing to wait for the next detection", box)
                self._home_only = False
                return Triggers.queue_empty.name
            return Triggers.finished_placing.name

        await self._run_motion(
            token, 
            state_name,
            f"Placing box {box}",
            self.PLACE_TIMEOUT_S,
            "move_to_place",
            ([float(v) / 1000.0 for v in slot],),
            on_success,
        )

    async def _wait_for_detection(
        self,
        token: int,
        state_name: str,
    ) -> Optional[tuple[float, float, float]]:
        """Pop the oldest queued detection, waiting up to DETECTION_WAIT_S for one."""
        loop = asyncio.get_running_loop()
        deadline = loop.time() + self.DETECTION_WAIT_S
        warned = False
        while not self.context.pending_detections_mm:
            if not self._is_current_step(token, state_name):
                return None
            if loop.time() >= deadline:
                self.fault(f"No detection received within {self.DETECTION_WAIT_S:g} s")
                return None
            if not warned:
                logger.warning("No detection queued; waiting up to %g s", self.DETECTION_WAIT_S)
                warned = True
            await asyncio.sleep(self.DETECTION_POLL_S)

        if not self._is_current_step(token, state_name):
            return None
        return self.context.pending_detections_mm.popleft()

    def _timeout_trigger(self, step_name: str, seconds: float) -> Callable[[], str]:
        def fire() -> str:
            message = f"{step_name} timed out after {seconds:g} s"
            logger.error(message)
            self._halt_motion()
            self.context.error_message = message
            return BaseTriggers.TO_FAULT.value

        return fire

    async def _run_motion(
        self,
        token: int,
        state_name: str,
        step_name: str,
        timeout_s: float,
        command: str,
        args: tuple,
        on_success: Callable[[], str],
    ) -> None:
        """
        Run a blocking MotionController command off the event loop, then advance
        with the trigger returned by on_success, or fault.

        Results that arrive after the state has moved on (stop, fault, timeout)
        are dropped so they cannot fault or advance an unrelated state.
        """
        if self.motion is None:
            self.fault(f"{step_name} failed: motion controller not configured")
            return
        if not self._is_current_step(token, state_name):
            return

        # Cleared here, on the event loop, so a stop() issued after this point
        # is guaranteed to be seen by the worker thread running the move.
        self.motion.clear_stop()
        self.set_timeout(state_name, timeout_s, self._timeout_trigger(step_name, timeout_s))
        try:
            ok = await asyncio.to_thread(getattr(self.motion, command), *args)
        except Exception as exc:
            if self._is_current_step(token, state_name):
                self.fault(f"{step_name} failed: {type(exc).__name__}: {exc}")
            else:
                logger.warning("Dropping %s error after state changed to %s: %s", step_name, self.state, exc)
            return

        if not self._is_current_step(token, state_name):
            logger.warning("Dropping %s result after state changed to %s", step_name, self.state)
            return
        if not ok:
            self.fault(f"{step_name} failed: {command} failed to perform")
            return

        logger.info("%s succeeded", step_name)
        try:
            self.trigger(on_success())
        except Exception as exc:
            self.fault(f"{step_name} failed to advance: {type(exc).__name__}: {exc}")
