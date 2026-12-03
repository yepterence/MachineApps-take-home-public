"""
Palletizer API Routes
====================

FastAPI routes for palletizer control.
"""

from fastapi import APIRouter, HTTPException, Query
import numpy as np
from pydantic import BaseModel, Field
from typing import Annotated, Optional

from palletizer.grid import calculate_place_positions
from transforms.coordinate import camera_to_robot, robot_to_camera

router = APIRouter()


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
# API Endpoints
# ============================================================================

@router.post("/configure", response_model=ConfigResponse)
async def configure_palletizer(config: PalletConfig):
    """
    Configure the palletizing operation.
    
    Sets up the grid dimensions, box size, and pallet origin.
    Can only be called when the palletizer is in IDLE state.
    """
    raise HTTPException(status_code=501, detail="Not implemented")


@router.post("/start", response_model=CommandResponse)
async def start_palletizer():
    """
    Start the palletizing sequence.
    
    Begins the pick-and-place cycle. The palletizer must be configured first.
    """
    raise HTTPException(status_code=501, detail="Not implemented")


@router.post("/stop", response_model=CommandResponse)
async def stop_palletizer():
    """
    Stop the palletizing sequence.
    
    Gracefully stops the operation and returns to IDLE state.
    """
    raise HTTPException(status_code=501, detail="Not implemented")


@router.post("/reset", response_model=CommandResponse)
async def reset_palletizer():
    """
    Reset from FAULT state.
    
    Clears the fault and returns to IDLE state.
    """
    raise HTTPException(status_code=501, detail="Not implemented")


@router.get("/status", response_model=StatusResponse)
async def get_status():
    """
    Get current palletizer status.
    
    Returns the current state, progress, and any error messages.
    """
    raise HTTPException(status_code=501, detail="Not implemented")


@router.post("/vision/detect", response_model=CommandResponse)
async def simulate_vision_detection(detection: VisionDetection):
    """
    Simulate a vision detection event.
    
    In a real system, this would come from the vision system.
    For this exercise, use this endpoint to simulate box detections.
    
    The coordinates are in the camera frame and must be transformed
    to the robot frame before use.
    """
    raise HTTPException(status_code=501, detail="Not implemented")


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
        raise HTTPException(status_code=400, detail=str(exc)) from exc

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
    camera_point = np.array([detection.x_mm, detection.y_mm, detection.z_mm], dtype=float)
    if not np.all(np.isfinite(camera_point)):
        raise HTTPException(status_code=400, detail="Detection coordinates must be finite numbers")

    try:
        robot_point = camera_to_robot(camera_point)
        round_trip_camera = robot_to_camera(robot_point)
    except ValueError as exc:
        raise HTTPException(status_code=400, detail=str(exc)) from exc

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
