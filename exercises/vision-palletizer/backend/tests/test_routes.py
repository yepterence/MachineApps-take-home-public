"""Tests for API routes. Run with: pytest tests/test_routes.py -v"""

import asyncio
import numpy as np
import pytest
from fastapi import HTTPException

from api.routes import (
    VisionDetection,
    get_calculated_positions as debug_positions_route,
    test_transform as debug_transform_route,
)
from palletizer.grid import calculate_place_positions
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


class TestDebugPositionsRoute:
    def test_default_parameters_match_grid_calculation(self):
        result = asyncio.run(debug_positions_route())

        expected = calculate_place_positions(
            rows=2,
            cols=2,
            box_size_mm=(100.0, 100.0, 50.0),
            pallet_origin_mm=(400.0, -200.0, 100.0),
            spacing_mm=10.0,
        )
        assert result["rows"] == 2
        assert result["cols"] == 2
        assert result["spacing_mm"] == 10.0
        assert result["total_positions"] == 4
        assert [
            (p["x_mm"], p["y_mm"], p["z_mm"]) for p in result["positions"]
        ] == expected
        assert [
            (p["index"], p["row"], p["col"]) for p in result["positions"]
        ] == [(0, 0, 0), (1, 0, 1), (2, 1, 0), (3, 1, 1)]

    def test_custom_grid_parameters_compute_asymmetric_positions(self):
        result = asyncio.run(
            debug_positions_route(
                rows=2,
                cols=3,
                box_width_mm=80.0,
                box_depth_mm=120.0,
                box_height_mm=40.0,
                pallet_origin_x_mm=10.0,
                pallet_origin_y_mm=20.0,
                pallet_origin_z_mm=30.0,
                spacing_mm=5.0,
            )
        )

        expected = calculate_place_positions(
            rows=2,
            cols=3,
            box_size_mm=(80.0, 120.0, 40.0),
            pallet_origin_mm=(10.0, 20.0, 30.0),
            spacing_mm=5.0,
        )
        assert result["total_positions"] == 6
        assert [
            (p["x_mm"], p["y_mm"], p["z_mm"]) for p in result["positions"]
        ] == expected

    def test_invalid_grid_input_returns_400(self):
        with pytest.raises(HTTPException) as exc_info:
            asyncio.run(debug_positions_route(rows=0))
        assert exc_info.value.status_code == 400

