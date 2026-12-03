"""
Palletizing Grid Calculations
============================

Calculate place positions for boxes in an N×M grid pattern.
"""

import math
from typing import List, Tuple


def _validate_positive_int(value: int, name: str) -> int:
    """Validate that a grid dimension is an integer >= 1."""
    if isinstance(value, bool) or not isinstance(value, int) or value < 1:
        raise ValueError(f"{name} must be an integer >= 1, got {value!r}")
    return value


def _validate_triplet(
    values: Tuple[float, float, float],
    name: str,
    *,
    require_positive: bool = False,
) -> Tuple[float, float, float]:
    """Validate a 3-element numeric sequence and coerce elements to finite floats."""
    try:
        items = tuple(values)
    except TypeError as exc:
        raise ValueError(f"{name} must be a 3-element sequence") from exc

    if len(items) != 3:
        raise ValueError(f"{name} must have length 3, got {len(items)}")

    coerced: List[float] = []
    for item in items:
        if isinstance(item, bool):
            raise ValueError(f"{name} elements must be numeric, got {item!r}")
        try:
            val = float(item)
        except (TypeError, ValueError) as exc:
            raise ValueError(f"{name} elements must be numeric, got {item!r}") from exc
        if not math.isfinite(val):
            raise ValueError(f"{name} elements must be finite, got {item!r}")
        if require_positive and val <= 0.0:
            raise ValueError(f"{name} elements must be > 0, got {item!r}")
        coerced.append(val)

    return (coerced[0], coerced[1], coerced[2])


def _validate_spacing(spacing_mm: float) -> float:
    """Validate that box spacing is a finite number >= 0."""
    if isinstance(spacing_mm, bool):
        raise ValueError(f"spacing_mm must be numeric, got {spacing_mm!r}")
    try:
        spacing = float(spacing_mm)
    except (TypeError, ValueError) as exc:
        raise ValueError(f"spacing_mm must be numeric, got {spacing_mm!r}") from exc
    if not math.isfinite(spacing) or spacing < 0.0:
        raise ValueError(f"spacing_mm must be finite and >= 0, got {spacing_mm!r}")
    return spacing


def calculate_place_positions(
    rows: int,
    cols: int,
    box_size_mm: Tuple[float, float, float],
    pallet_origin_mm: Tuple[float, float, float],
    spacing_mm: float = 10.0,
) -> List[Tuple[float, float, float]]:
    """
    Calculate TCP positions for placing boxes in a grid pattern.
    
    Args:
        rows: Number of rows (N)
        cols: Number of columns (M)
        box_size_mm: (width, depth, height) of each box in mm
        pallet_origin_mm: (x, y, z) position of the first box placement
        spacing_mm: Gap between adjacent boxes (default 10mm)
    
    Returns:
        List of (x, y, z) TCP target positions, ordered for row-by-row filling.
    """
    n_rows = _validate_positive_int(rows, "rows")
    n_cols = _validate_positive_int(cols, "cols")
    box_width_mm, box_depth_mm, _box_height_mm = _validate_triplet(
        box_size_mm, "box_size_mm", require_positive=True
    )
    origin_x, origin_y, origin_z = _validate_triplet(
        pallet_origin_mm, "pallet_origin_mm"
    )
    gap_mm = _validate_spacing(spacing_mm)

    # Adjacent centers are separated by one box extent plus one gap;
    # pallet_origin_mm directly anchors slot (0, 0).
    step_x = box_width_mm + gap_mm
    step_y = box_depth_mm + gap_mm

    # Columns advance along +X (width) within each row; rows advance along +Y (depth).
    return [
        (origin_x + col * step_x, origin_y + row * step_y, origin_z)
        for row in range(n_rows)
        for col in range(n_cols)
    ]
