"""
Palletizer API Routes
====================

FastAPI routes for palletizer control.
"""

import logging

from fastapi import APIRouter, Body, Depends, HTTPException, Query, Request
from fastapi.exceptions import RequestValidationError
from fastapi.responses import JSONResponse
import numpy as np
from pydantic import BaseModel, Field, ValidationError
from typing import Annotated, Optional

from palletizer.grid import calculate_place_positions
from palletizer.state_machine import PalletizerState, PalletizerStateMachine
from transforms.coordinate import camera_to_robot, robot_to_camera

logger = logging.getLogger(__name__)

router = APIRouter()

RUNNING_STATES = (PalletizerState.HOMING, PalletizerState.PICKING, PalletizerState.PLACING)

STOP_HINT = "Stop the running cycle, then retry."
RESET_HINT = "Reset the fault, then retry."
CONFIGURE_HINT = "Configure your pallet first, then try starting again."
MISSING_FIELD_MESSAGE = "Missing field required for palletizing operation"
VISION_MISSING_FIELD_MESSAGE = "Missing field required for vision detection"


# ============================================================================
# Request/Response Models
# ============================================================================

class PalletConfig(BaseModel):
    """Configuration for palletizing operation."""
    
    rows: int = Field(..., ge=1, le=10, description="Number of rows in the grid")
    cols: int = Field(..., ge=1, le=10, description="Number of columns in the grid")
    box_width_mm: float = Field(..., gt=0, description="Box width in mm (X direction)")
    box_depth_mm: float = Field(..., gt=0, description="Box depth in mm (Y direction)")
    box_height_mm: float = Field(..., gt=0, description="Box height in mm (Z direction)")
    pallet_origin_x_mm: float = Field(..., description="Pallet origin X in mm")
    pallet_origin_y_mm: float = Field(..., description="Pallet origin Y in mm")
    pallet_origin_z_mm: float = Field(..., description="Pallet origin Z in mm")
    
    class Config:
        allow_inf_nan = False
        json_schema_extra = {
            "example": {
                "rows": 2,
                "cols": 2,
                "box_width_mm": 100.0,
                "box_depth_mm": 100.0,
                "box_height_mm": 50.0,
                "pallet_origin_x_mm": 400.0,
                "pallet_origin_y_mm": -200.0,
                "pallet_origin_z_mm": 100.0,
            }
        }


class VisionDetection(BaseModel):
    """Simulated vision detection of a box."""
    
    x_mm: float = Field(..., description="Box X position in camera frame (mm)")
    y_mm: float = Field(..., description="Box Y position in camera frame (mm)")
    z_mm: float = Field(..., description="Box Z position in camera frame (mm)")
    yaw_deg: Optional[float] = Field(0.0, description="Box rotation about Z (degrees)")
    
    class Config:
        allow_inf_nan = False
        json_schema_extra = {
            "example": {
                "x_mm": 50.0,
                "y_mm": -30.0,
                "z_mm": 0.0,
                "yaw_deg": 15.0,
            }
        }


class StatusResponse(BaseModel):
    """Palletizer status response."""
    
    state: str = Field(..., description="Current state machine state")
    current_box: int = Field(..., description="Current box index (0-based)")
    total_boxes: int = Field(..., description="Total boxes to palletize")
    error: Optional[str] = Field(None, description="Error message if in FAULT state")


class ConfigResponse(BaseModel):
    """Configuration response."""
    
    success: bool
    message: str
    grid_size: Optional[str] = None


class CommandResponse(BaseModel):
    """Generic command response."""
    
    success: bool
    message: str


# ============================================================================
# Dependencies and error helpers
# ============================================================================

def get_state_machine(request: Request) -> PalletizerStateMachine:
    """Return the app-wide state machine created at startup."""
    machine = getattr(request.app.state, "palletizer", None)
    if machine is None:
        logger.error("Palletizer state machine is not initialised")
        raise HTTPException(
            status_code=503,
            detail="Palletizer is not ready: the backend is still starting. Retry shortly.",
        )
    return machine


Palletizer = Annotated[PalletizerStateMachine, Depends(get_state_machine)]


def _rejected(action: str, status_code: int, reason: str, hint: str) -> HTTPException:
    logger.warning("%s rejected (%d): %s", action, status_code, reason)
    return HTTPException(status_code=status_code, detail=f"{action} rejected: {reason}. {hint}")


def _state_conflict(action: str, state: PalletizerState) -> HTTPException:
    if state == PalletizerState.FAULT:
        return _rejected(action, 409, "palletizer is in FAULT", RESET_HINT)
    return _rejected(action, 409, f"palletizer is running ({state.name})", STOP_HINT)


def _internal_error(action: str) -> HTTPException:
    """Client-facing 500; the cause must already be logged."""
    return HTTPException(
        status_code=500,
        detail=f"{action} failed due to an internal error. Check the backend logs.",
    )


def _fmt_mm(point) -> str:
    return "(" + ", ".join(f"{float(v):.1f}" for v in point) + ")"


async def request_validation_handler(request: Request, exc: RequestValidationError) -> JSONResponse:
    """422 naming the rejected action and fields, without echoing the submitted input."""
    action = f"{request.method} {request.url.path}"
    errors = []
    for error in exc.errors():
        loc = [str(part) for part in error.get("loc", ())]
        if loc and loc[0] in ("body", "query", "path", "header"):
            loc = loc[1:] or loc
        errors.append({"field": ".".join(loc) or "request", "message": error.get("msg", "invalid value")})
    logger.warning("%s rejected (422): %s", action, errors)
    return JSONResponse(
        status_code=422,
        content={
            "detail": f"{action} rejected: request payload failed validation. Fix the listed fields and retry.",
            "errors": errors,
        },
    )


# ============================================================================
# API Endpoints
# ============================================================================

@router.post(
    "/configure",
    response_model=ConfigResponse,
    openapi_extra={
        "requestBody": {
            "content": {"application/json": {"schema": PalletConfig.model_json_schema()}},
            "required": True,
        },
    },
)
async def configure_palletizer(
    machine: Palletizer,
    payload: Annotated[Optional[dict], Body()] = None,
):
    """
    Configure the palletizing operation.
    
    Sets up the grid dimensions, box size, and pallet origin.
    Can only be called when the palletizer is in IDLE state.
    """
    action = "Configure"
    try:
        config = PalletConfig.model_validate(payload or {})
    except ValidationError as exc:
        missing = [".".join(map(str, e["loc"])) for e in exc.errors() if e["type"] == "missing"]
        if missing:
            logger.warning("%s rejected (422): missing fields %s", action, missing)
            raise HTTPException(status_code=422, detail=MISSING_FIELD_MESSAGE)
        raise RequestValidationError(exc.errors())

    box_size_mm = (config.box_width_mm, config.box_depth_mm, config.box_height_mm)
    origin_mm = (config.pallet_origin_x_mm, config.pallet_origin_y_mm, config.pallet_origin_z_mm)
    state = machine.current_state
    logger.info(
        "API configure requested in state %s: %dx%d grid, box %s mm, origin %s mm",
        state.name, config.rows, config.cols, _fmt_mm(box_size_mm), _fmt_mm(origin_mm),
    )
    if state != PalletizerState.IDLE:
        raise _state_conflict(action, state)

    try:
        configured = machine.configure(
            rows=config.rows,
            cols=config.cols,
            box_size_mm=box_size_mm,
            pallet_origin_mm=origin_mm,
        )
    except Exception:
        logger.exception("%s failed", action)
        raise _internal_error(action)
    if not configured:
        raise _rejected(
            action, 400, "grid parameters are invalid",
            "Check rows, cols, box dimensions and pallet origin, then retry.",
        )

    grid_size = f"{config.rows}x{config.cols}"
    return ConfigResponse(
        success=True,
        message=f"Configured {grid_size} grid with {len(machine.context.place_positions)} place slots.",
        grid_size=grid_size,
    )


@router.post("/start", response_model=CommandResponse)
async def start_palletizer(machine: Palletizer):
    """
    Start the palletizing sequence.
    
    Begins the pick-and-place cycle. The palletizer must be configured first.
    """
    action = "Start"
    state = machine.current_state
    logger.info("API start requested in state %s", state.name)
    if state != PalletizerState.IDLE:
        raise _state_conflict(action, state)
    # begin() itself allows an empty grid (it faults later in PLACING); refuse up front instead.
    if not machine.context.place_positions:
        raise _rejected(action, 409, "palletizer is not configured", CONFIGURE_HINT)

    try:
        started = machine.begin()
    except Exception:
        logger.exception("%s failed", action)
        raise _internal_error(action)
    if not started:
        logger.error("%s failed: begin() returned False in state %s", action, machine.current_state.name)
        raise _internal_error(action)

    boxes = len(machine.context.place_positions)
    queued = len(machine.context.pending_detections_mm)
    message = f"Palletizing started: homing, then {boxes} boxes ({queued} detections queued)."
    if queued < boxes:
        message += f"Box queue is empty."
    return CommandResponse(success=True, message=message)


@router.post("/stop", response_model=CommandResponse)
async def stop_palletizer(machine: Palletizer):
    """
    Stop the palletizing sequence.
    
    Gracefully stops the operation and returns to IDLE state.
    """
    action = "Stop"
    state = machine.current_state
    logger.info("API stop requested in state %s", state.name)
    if state == PalletizerState.IDLE:
        return CommandResponse(success=True, message="Palletizer is already idle; nothing to stop.")
    if state == PalletizerState.FAULT:
        raise _rejected(action, 409, "palletizer is in FAULT and motion is already halted", RESET_HINT)

    try:
        stopped = machine.stop()
    except Exception:
        logger.exception("%s failed", action)
        raise _internal_error(action)
    if not stopped:
        logger.error("%s failed in state %s", action, machine.current_state.name)
        raise _internal_error(action)

    return CommandResponse(
        success=True,
        message=(
            "Stopped: motion halted."
        ),
    )


@router.post("/reset", response_model=CommandResponse)
async def reset_palletizer(machine: Palletizer):
    """
    Reset from FAULT state.
    
    Clears the fault and returns to IDLE state.
    """
    action = "Reset"
    state = machine.current_state
    logger.info("API reset requested in state %s", state.name)
    if state in RUNNING_STATES:
        raise _rejected(action, 409, f"palletizer is running ({state.name})", STOP_HINT)

    try:
        homing = machine.reset()
    except Exception:
        logger.exception("%s failed", action)
        raise _internal_error(action)
    if not homing:
        logger.error("%s failed: home move not started (state %s)", action, machine.current_state.name)
        raise _internal_error(action)

    return CommandResponse(
        success=True,
        message="Fault cleared; homing." if state == PalletizerState.FAULT else "Homing.",
    )


@router.get("/status", response_model=StatusResponse)
async def get_status(machine: Palletizer):
    """
    Get current palletizer status.
    
    Returns the current state, progress, and any error messages.
    """
    return StatusResponse(**machine.progress)


@router.post(
    "/vision/detect",
    response_model=CommandResponse,
    openapi_extra={
        "requestBody": {
            "content": {"application/json": {"schema": {
                "type": "object",
                "required": ["detections"],
                "properties": {
                    "description": {"type": "string"},
                    "detections": {"type": "array", "items": VisionDetection.model_json_schema()},
                },
            }}},
            "required": True,
        },
    },
)
async def simulate_vision_detection(
    machine: Palletizer,
    payload: Annotated[Optional[dict], Body()] = None,
):
    """
    Queue a batch of vision detections.

    The body is a JSON object in the shape of camera_detections.json.
    `detections` is a list; every entry is validated, and the queue is
    extended only when the whole list is usable.
    """
    action = "Vision detect"
    # Body() only parses application/json. Anything else never arrives as an object.
    if not isinstance(payload, dict):
        raise _rejected(
            action, 422, "request body must be a JSON object",
            "Send application/json with a detections list, as in camera_detections.json.",
        )
    if "detections" not in payload:
        logger.warning("%s rejected (422): missing fields ['detections']", action)
        raise HTTPException(status_code=422, detail="detections key missing")
    raw_detections = payload["detections"]
    if not isinstance(raw_detections, list):
        raise RequestValidationError([{
            "type": "list_type", "loc": ("body", "detections"),
            "msg": "Input should be a valid list", "input": raw_detections,
        }])

    detections: list[VisionDetection] = []
    missing: list[str] = []
    errors: list[dict] = []
    for index, item in enumerate(raw_detections):
        try:
            detections.append(VisionDetection.model_validate(item))
        except ValidationError as exc:
            for error in exc.errors():
                loc = ("body", "detections", index, *error["loc"])
                if error["type"] == "missing":
                    missing.append(".".join(map(str, loc[1:])))
                else:
                    errors.append({**error, "loc": loc})
    if missing:
        logger.warning("%s rejected (422): missing fields %s", action, missing)
        raise HTTPException(status_code=422, detail=VISION_MISSING_FIELD_MESSAGE)
    if errors:
        logger.warning(
            "%s rejected (422): %s",
            action,
            [
                {"field": ".".join(map(str, e["loc"][1:])), "message": e.get("msg", "invalid value")}
                for e in errors
            ],
        )
        raise RequestValidationError(errors)

    state = machine.current_state
    logger.info(
        "API vision detect requested in state %s: %d detection(s)",
        state.name, len(detections),
    )
    # Queued detections survive reset, so a stale one would be picked on the next cycle.
    if state == PalletizerState.FAULT:
        raise _rejected(action, 409, "palletizer is in FAULT", RESET_HINT)

    # Validate every entry before touching the queue so one bad box drops the batch.
    prepared: list[tuple[tuple[float, float, float], float]] = []
    transform_failed = False
    for detection in detections:
        camera_mm = (float(detection.x_mm), float(detection.y_mm), float(detection.z_mm))
        try:
            camera_to_robot(np.array(camera_mm, dtype=float))
        except ValueError as exc:
            transform_failed = True
            logger.warning("%s transform failed for camera %s mm: %s", action, _fmt_mm(camera_mm), exc)
            continue
        except Exception:
            logger.exception("%s failed", action)
            raise _internal_error(action)
        yaw_deg = 0.0 if detection.yaw_deg is None else float(detection.yaw_deg)
        prepared.append((camera_mm, yaw_deg))
    if transform_failed:
        raise _rejected(
            action, 400, "detection could not be transformed to the robot frame",
            "Send finite x_mm, y_mm and z_mm values in the camera frame.",
        )

    # PICKING re-runs camera_to_robot when it consumes an entry and records pick_position.
    machine.context.pending_detections_mm.extend(
        (*camera_mm, yaw_deg) for camera_mm, yaw_deg in prepared
    )
    log_message = f"Poses queued for pick ({len(prepared)} added)"
    logger.info(log_message)
    return CommandResponse(
        success=True,
        message=log_message,
    )


# ============================================================================
# Helper/Debug Endpoints (Optional)
# ============================================================================

@router.get("/debug/positions")
async def get_calculated_positions(
    rows: Annotated[int, Query(ge=1, le=10, description="Number of rows in the grid")] = 2,
    cols: Annotated[int, Query(ge=1, le=10, description="Number of columns in the grid")] = 2,
    box_width_mm: Annotated[float, Query(gt=0, description="Box width in mm (X direction)")] = 100.0,
    box_depth_mm: Annotated[float, Query(gt=0, description="Box depth in mm (Y direction)")] = 100.0,
    box_height_mm: Annotated[float, Query(gt=0, description="Box height in mm (Z direction)")] = 50.0,
    pallet_origin_x_mm: Annotated[float, Query(description="Pallet origin X in mm")] = 400.0,
    pallet_origin_y_mm: Annotated[float, Query(description="Pallet origin Y in mm")] = -200.0,
    pallet_origin_z_mm: Annotated[float, Query(description="Pallet origin Z in mm")] = 100.0,
    spacing_mm: Annotated[float, Query(ge=0, description="Gap between adjacent boxes in mm")] = 10.0,
):
    """
    Debug endpoint: Get all calculated place positions.
    
    Useful for verifying grid calculations without running the full sequence.
    """
    try:
        positions = calculate_place_positions(
            rows=rows,
            cols=cols,
            box_size_mm=(box_width_mm, box_depth_mm, box_height_mm),
            pallet_origin_mm=(pallet_origin_x_mm, pallet_origin_y_mm, pallet_origin_z_mm),
            spacing_mm=spacing_mm,
        )
    except ValueError as exc:
        logger.warning("Debug positions calculation failed: %s", exc)
        raise _rejected(
            "Debug positions", 400, "grid parameters are invalid",
            "Check rows, cols, box dimensions, origin and spacing, then retry.",
        ) from exc

    return {
        "rows": rows,
        "cols": cols,
        "spacing_mm": float(spacing_mm),
        "box_size_mm": {
            "width_mm": float(box_width_mm),
            "depth_mm": float(box_depth_mm),
            "height_mm": float(box_height_mm),
        },
        "pallet_origin_mm": {
            "x_mm": float(pallet_origin_x_mm),
            "y_mm": float(pallet_origin_y_mm),
            "z_mm": float(pallet_origin_z_mm),
        },
        "total_positions": len(positions),
        "positions": [
            {
                "index": idx,
                "row": idx // cols,
                "col": idx % cols,
                "x_mm": x,
                "y_mm": y,
                "z_mm": z,
            }
            for idx, (x, y, z) in enumerate(positions)
        ],
    }


@router.post("/debug/transform")
async def test_transform(detection: VisionDetection):
    """
    Debug endpoint: Test coordinate transformation.
    
    Transforms the input coordinates from camera frame to robot base frame
    and round-trips back to camera frame to verify transformation math.
    """
    action = "Debug transform"
    finite_hint = "Send finite x_mm, y_mm and z_mm values in the camera frame."
    camera_point = np.array([detection.x_mm, detection.y_mm, detection.z_mm], dtype=float)
    if not np.all(np.isfinite(camera_point)):
        raise _rejected(action, 400, "detection coordinates must be finite numbers", finite_hint)

    try:
        robot_point = camera_to_robot(camera_point)
        round_trip_camera = robot_to_camera(robot_point)
    except ValueError as exc:
        logger.warning("%s failed for camera %s mm: %s", action, _fmt_mm(camera_point), exc)
        raise _rejected(
            action, 400, "detection could not be transformed to the robot frame", finite_hint
        ) from exc

    return {
        "camera_frame_mm": {
            "x_mm": float(camera_point[0]),
            "y_mm": float(camera_point[1]),
            "z_mm": float(camera_point[2]),
        },
        "robot_frame_mm": {
            "x_mm": float(robot_point[0]),
            "y_mm": float(robot_point[1]),
            "z_mm": float(robot_point[2]),
        },
        "round_trip_camera_mm": {
            "x_mm": float(round_trip_camera[0]),
            "y_mm": float(round_trip_camera[1]),
            "z_mm": float(round_trip_camera[2]),
        },
        "round_trip_error_mm": float(np.linalg.norm(round_trip_camera - camera_point)),
    }
