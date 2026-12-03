"""Tests for palletizing grid calculations. Run with: pytest tests/test_grid.py -v"""

import math
import pytest

from palletizer.grid import calculate_place_positions


class TestCalculatePlacePositions:
    def test_2x2_reference_grid_row_by_row(self):
        positions = calculate_place_positions(
            rows=2,
            cols=2,
            box_size_mm=(100.0, 100.0, 50.0),
            pallet_origin_mm=(400.0, -200.0, 100.0),
            spacing_mm=10.0,
        )

        assert positions == [
            (400.0, -200.0, 100.0),
            (510.0, -200.0, 100.0),
            (400.0, -90.0, 100.0),
            (510.0, -90.0, 100.0),
        ]

    def test_asymmetric_grid_maps_cols_to_x_width_and_rows_to_y_depth(self):
        positions = calculate_place_positions(
            rows=2,
            cols=3,
            box_size_mm=(100.0, 200.0, 50.0),
            pallet_origin_mm=(10.0, 20.0, 50.0),
            spacing_mm=10.0,
        )

        # step_x = 100 + 10 = 110 (columns), step_y = 200 + 10 = 210 (rows)
        assert positions == [
            (10.0, 20.0, 50.0),
            (120.0, 20.0, 50.0),
            (230.0, 20.0, 50.0),
            (10.0, 230.0, 50.0),
            (120.0, 230.0, 50.0),
            (230.0, 230.0, 50.0),
        ]

    def test_single_slot_returns_pallet_origin(self):
        origin = (400.0, -200.0, 100.0)
        positions = calculate_place_positions(
            rows=1,
            cols=1,
            box_size_mm=(100.0, 100.0, 50.0),
            pallet_origin_mm=origin,
            spacing_mm=10.0,
        )

        assert positions == [origin]

    def test_zero_spacing_packs_boxes_edge_to_edge(self):
        positions = calculate_place_positions(
            rows=2,
            cols=2,
            box_size_mm=(80.0, 120.0, 40.0),
            pallet_origin_mm=(0.0, 0.0, 25.0),
            spacing_mm=0.0,
        )

        assert positions == [
            (0.0, 0.0, 25.0),
            (80.0, 0.0, 25.0),
            (0.0, 120.0, 25.0),
            (80.0, 120.0, 25.0),
        ]

    def test_default_spacing_is_10mm(self):
        positions = calculate_place_positions(
            rows=1,
            cols=2,
            box_size_mm=(100.0, 100.0, 50.0),
            pallet_origin_mm=(0.0, 0.0, 0.0),
        )

        assert positions == [(0.0, 0.0, 0.0), (110.0, 0.0, 0.0)]

    def test_returns_float_tuples_and_does_not_mutate_inputs(self):
        box_size = [100, 120, 50]
        origin = [400, -200, 100]

        positions = calculate_place_positions(
            rows=1,
            cols=2,
            box_size_mm=box_size,
            pallet_origin_mm=origin,
            spacing_mm=10,
        )

        assert box_size == [100, 120, 50]
        assert origin == [400, -200, 100]
        assert all(isinstance(p, tuple) and len(p) == 3 for p in positions)
        assert all(isinstance(coord, float) for p in positions for coord in p)

    @pytest.mark.parametrize(
        "rows,cols",
        [
            (0, 2),
            (2, 0),
            (0, 0),
            (-1, 2),
            (2, -3),
            (True, 2),
            (2, False),
            (1.5, 2),
            (2, 1.5),
        ],
    )
    def test_invalid_rows_or_cols_raises(self, rows, cols):
        with pytest.raises(ValueError):
            calculate_place_positions(
                rows=rows,
                cols=cols,
                box_size_mm=(100.0, 100.0, 50.0),
                pallet_origin_mm=(400.0, -200.0, 100.0),
            )

    @pytest.mark.parametrize(
        "bad_box_size",
        [
            (0.0, 100.0, 50.0),
            (100.0, 0.0, 50.0),
            (100.0, 100.0, 0.0),
            (-10.0, 100.0, 50.0),
            (100.0, -10.0, 50.0),
            (100.0, 100.0, -5.0),
            (math.nan, 100.0, 50.0),
            (100.0, math.inf, 50.0),
            (100.0, 100.0),
            (100.0, 100.0, 50.0, 10.0),
        ],
    )
    def test_invalid_box_size_raises(self, bad_box_size):
        with pytest.raises(ValueError, match="box_size_mm"):
            calculate_place_positions(
                rows=2,
                cols=2,
                box_size_mm=bad_box_size,
                pallet_origin_mm=(400.0, -200.0, 100.0),
            )

    @pytest.mark.parametrize(
        "bad_origin",
        [
            (math.nan, -200.0, 100.0),
            (400.0, math.inf, 100.0),
            (400.0, -200.0, -math.inf),
            (400.0, -200.0),
            (400.0, -200.0, 100.0, 0.0),
        ],
    )
    def test_invalid_pallet_origin_raises(self, bad_origin):
        with pytest.raises(ValueError, match="pallet_origin_mm"):
            calculate_place_positions(
                rows=2,
                cols=2,
                box_size_mm=(100.0, 100.0, 50.0),
                pallet_origin_mm=bad_origin,
            )

    @pytest.mark.parametrize("bad_spacing", [-0.1, -10.0, math.nan, math.inf, -math.inf])
    def test_invalid_spacing_raises(self, bad_spacing):
        with pytest.raises(ValueError, match="spacing_mm"):
            calculate_place_positions(
                rows=2,
                cols=2,
                box_size_mm=(100.0, 100.0, 50.0),
                pallet_origin_mm=(400.0, -200.0, 100.0),
                spacing_mm=bad_spacing,
            )
