"""Tests for API routes. Run with: pytest tests/test_routes.py -v"""

import asyncio
import numpy as np
import pytest
from fastapi import HTTPException

from api.routes import VisionDetection, test_transform as debug_transform_route
from transforms.coordinate import CAMERA_POSITION_MM, camera_to_robot


class TestDebugTransformRoute:
    def test_transforms_and_round_trips_detection(self):
        detection = VisionDetection(x_mm=50.0, y_mm=-30.0, z_mm=10.0, yaw_deg=15.0)
        result = asyncio.run(debug_transform_route(detection))

        expected_robot = camera_to_robot(np.array([50.0, -30.0, 10.0]))
        assert result["camera_frame_mm"] == {"x_mm": 50.0, "y_mm": -30.0, "z_mm": 10.0}
        np.testing.assert_allclose(
            [
                result["robot_frame_mm"]["x_mm"],
                result["robot_frame_mm"]["y_mm"],
                result["robot_frame_mm"]["z_mm"],
            ],
            expected_robot,
            atol=1e-12,
        )
        np.testing.assert_allclose(
            [
                result["round_trip_camera_mm"]["x_mm"],
                result["round_trip_camera_mm"]["y_mm"],
                result["round_trip_camera_mm"]["z_mm"],
            ],
            [50.0, -30.0, 10.0],
            atol=1e-12,
        )
        assert result["round_trip_error_mm"] < 1e-12

    def test_camera_origin_maps_to_mounting_position(self):
        detection = VisionDetection(x_mm=0.0, y_mm=0.0, z_mm=0.0)
        result = asyncio.run(debug_transform_route(detection))

        np.testing.assert_allclose(
            [
                result["robot_frame_mm"]["x_mm"],
                result["robot_frame_mm"]["y_mm"],
                result["robot_frame_mm"]["z_mm"],
            ],
            CAMERA_POSITION_MM,
            atol=1e-12,
        )
        assert result["round_trip_error_mm"] < 1e-12

    def test_non_finite_coordinates_return_400(self):
        detection = VisionDetection.model_construct(
            x_mm=float("nan"), y_mm=0.0, z_mm=0.0, yaw_deg=0.0
        )
        with pytest.raises(HTTPException) as exc_info:
            asyncio.run(debug_transform_route(detection))
        assert exc_info.value.status_code == 400
