"""Tests for API routes. Run with: pytest tests/test_routes.py -v"""

import asyncio
import json
import logging
import threading
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest
from fastapi import HTTPException, Request
from fastapi.exceptions import RequestValidationError
from pydantic import ValidationError

from api.routes import (
    PalletConfig,
    StatusResponse,
    VisionDetection,
    configure_palletizer,
    get_calculated_positions as debug_positions_route,
    get_state_machine,
    get_status,
    request_validation_handler,
    reset_palletizer,
    simulate_vision_detection,
    start_palletizer,
    stop_palletizer,
    test_transform as debug_transform_route,
)
from palletizer.grid import calculate_place_positions
from palletizer.state_machine import PalletizerState, PalletizerStateMachine
from tests.test_state_machine import FakeMotion, _camera_detections, _in_state, _wait_until
from transforms.coordinate import CAMERA_POSITION_MM, camera_to_robot

ROUTES_LOGGER = "api.routes"

CONFIG = {
    "rows": 2,
    "cols": 2,
    "box_width_mm": 100.0,
    "box_depth_mm": 100.0,
    "box_height_mm": 50.0,
    "pallet_origin_x_mm": 400.0,
    "pallet_origin_y_mm": -200.0,
    "pallet_origin_z_mm": 100.0,
}


def _machine(motion=None, *, configured=False) -> PalletizerStateMachine:
    machine = PalletizerStateMachine(motion=motion or FakeMotion())
    machine.HOMING_TIMEOUT_S = 2.0
    machine.PICK_TIMEOUT_S = 2.0
    machine.PLACE_TIMEOUT_S = 2.0
    machine.DETECTION_WAIT_S = 2.0
    machine.DETECTION_POLL_S = 0.005
    if configured:
        asyncio.run(configure_palletizer(machine, CONFIG))
    return machine


def _faulted(motion=None) -> PalletizerStateMachine:
    machine = _machine(motion, configured=True)
    machine.fault("Homing failed: RuntimeError: controller socket closed")
    return machine


def _call_rejected(coro) -> HTTPException:
    with pytest.raises(HTTPException) as exc_info:
        asyncio.run(coro)
    return exc_info.value


def _detection(index: int = 0) -> VisionDetection:
    x, y, z, yaw = _camera_detections(index + 1)[index]
    return VisionDetection(x_mm=x, y_mm=y, z_mm=z, yaw_deg=yaw)


def _detection_item(index: int = 0, **overrides) -> dict:
    detection = _detection(index)
    item = {
        "x_mm": detection.x_mm,
        "y_mm": detection.y_mm,
        "z_mm": detection.z_mm,
        "yaw_deg": detection.yaw_deg,
    }
    item.update(overrides)
    return item


def _detections_payload(*items: dict) -> dict:
    return {"detections": list(items)}


class TestStateMachineDependency:
    def test_returns_machine_from_app_state(self):
        machine = _machine()
        request = Request({"type": "http", "app": SimpleNamespace(state=SimpleNamespace(palletizer=machine))})
        assert get_state_machine(request) is machine

    def test_missing_machine_returns_503(self):
        request = Request({"type": "http", "app": SimpleNamespace(state=SimpleNamespace())})
        with pytest.raises(HTTPException) as exc_info:
            get_state_machine(request)
        assert exc_info.value.status_code == 503


class TestConfigureRoute:
    def test_configure_in_idle_computes_place_positions(self):
        machine = _machine()
        response = asyncio.run(configure_palletizer(machine, CONFIG))

        assert response.success is True
        assert response.grid_size == "2x2"
        assert machine.context.total_boxes == 4
        assert machine.context.place_positions == calculate_place_positions(
            2, 2, (100.0, 100.0, 50.0), (400.0, -200.0, 100.0), spacing_mm=10.0
        )

    def test_configure_logs_initiation(self, caplog):
        caplog.set_level(logging.INFO, logger=ROUTES_LOGGER)
        asyncio.run(configure_palletizer(_machine(), CONFIG))
        assert any("API configure requested in state IDLE" in r.getMessage() for r in caplog.records)

    def test_configure_while_running_returns_409_with_stop_hint(self):
        release = threading.Event()
        machine = _machine(FakeMotion(home=release), configured=True)

        async def scenario():
            machine.begin()
            try:
                with pytest.raises(HTTPException) as exc_info:
                    await configure_palletizer(machine, CONFIG)
                return exc_info.value
            finally:
                machine.stop()
                release.set()

        exc = asyncio.run(scenario())
        assert exc.status_code == 409
        assert exc.detail.startswith("Configure rejected: palletizer is running (HOMING)")

    def test_configure_in_fault_returns_409_with_reset_hint(self):
        exc = _call_rejected(configure_palletizer(_faulted(), CONFIG))
        assert exc.status_code == 409
        assert exc.detail.startswith("Configure rejected: palletizer is in FAULT")

    def test_non_finite_origin_is_rejected_by_model(self):
        with pytest.raises(ValidationError):
            PalletConfig(**{**CONFIG, "pallet_origin_x_mm": float("inf")})

    @pytest.mark.parametrize("field", list(CONFIG))
    def test_missing_field_returns_422_before_touching_machine(self, field):
        machine = _machine()
        payload = {k: v for k, v in CONFIG.items() if k != field}

        exc = _call_rejected(configure_palletizer(machine, payload))

        assert exc.status_code == 422
        assert exc.detail == "Missing field required for palletizing operation"
        assert machine.context.place_positions == []

    def test_missing_body_returns_missing_field_error(self):
        exc = _call_rejected(configure_palletizer(_machine(), None))
        assert exc.status_code == 422
        assert exc.detail == "Missing field required for palletizing operation"

    def test_missing_field_is_checked_before_state(self):
        exc = _call_rejected(configure_palletizer(_faulted(), {"rows": 2}))
        assert exc.status_code == 422
        assert exc.detail == "Missing field required for palletizing operation"

    def test_invalid_value_raises_request_validation_error(self):
        machine = _machine()
        with pytest.raises(RequestValidationError) as exc_info:
            asyncio.run(configure_palletizer(machine, {**CONFIG, "rows": 0}))

        assert [e["loc"] for e in exc_info.value.errors()] == [("rows",)]
        assert machine.context.place_positions == []


class TestStartRoute:
    def test_start_when_unconfigured_returns_409_with_configure_hint(self):
        machine = _machine()
        exc = _call_rejected(start_palletizer(machine))

        assert exc.status_code == 409
        assert exc.detail.startswith("Start rejected: palletizer is not configured")
        assert machine.current_state == PalletizerState.IDLE

    def test_start_when_configured_runs_full_cycle(self):
        motion = FakeMotion()
        machine = _machine(motion, configured=True)
        asyncio.run(
            simulate_vision_detection(
                machine,
                _detections_payload(*(_detection_item(i) for i in range(4))),
            )
        )

        async def scenario():
            response = await start_palletizer(machine)
            assert machine.current_state == PalletizerState.HOMING
            await _wait_until(lambda: machine.context.current_box_index == 4)
            await _wait_until(_in_state(machine, PalletizerState.IDLE))
            return response

        response = asyncio.run(scenario())
        assert response.success is True
        assert "4 detections queued" in response.message
        assert len(motion.calls_named("place")) == 4

    def test_start_without_detections_hints_detect_endpoint(self):
        release = threading.Event()
        machine = _machine(FakeMotion(home=release), configured=True)

        async def scenario():
            try:
                return await start_palletizer(machine)
            finally:
                machine.stop()
                release.set()

        response = asyncio.run(scenario())
        assert "0 detections queued" in response.message

    def test_start_in_fault_returns_409_with_reset_hint(self):
        exc = _call_rejected(start_palletizer(_faulted()))
        assert exc.status_code == 409
        assert exc.detail.startswith("Start rejected: palletizer is in FAULT")

    def test_start_while_running_returns_409_with_stop_hint(self):
        release = threading.Event()
        machine = _machine(FakeMotion(home=release), configured=True)

        async def scenario():
            await start_palletizer(machine)
            try:
                with pytest.raises(HTTPException) as exc_info:
                    await start_palletizer(machine)
                return exc_info.value
            finally:
                machine.stop()
                release.set()

        exc = asyncio.run(scenario())
        assert exc.status_code == 409

    def test_internal_failure_returns_generic_500_and_logs_cause(self, caplog):
        caplog.set_level(logging.INFO, logger=ROUTES_LOGGER)
        machine = _machine(configured=True)

        def broken_begin():
            raise RuntimeError("transition table corrupted")

        machine.begin = broken_begin
        exc = _call_rejected(start_palletizer(machine))

        assert exc.status_code == 500
        assert exc.detail == "Start failed due to an internal error. Check the backend logs."
        assert "transition table corrupted" not in exc.detail
        assert any(
            r.exc_info and "transition table corrupted" in str(r.exc_info[1]) for r in caplog.records
        )


class TestStopRoute:
    def test_stop_while_idle_is_noop(self):
        response = asyncio.run(stop_palletizer(_machine()))
        assert response.success is True
        assert "already idle" in response.message

    def test_stop_mid_cycle_halts_and_returns_idle(self):
        release = threading.Event()
        motion = FakeMotion(home=release)
        machine = _machine(motion, configured=True)

        async def scenario():
            machine.begin()
            try:
                return await stop_palletizer(machine)
            finally:
                release.set()

        response = asyncio.run(scenario())
        assert response.success is True
        assert machine.current_state == PalletizerState.IDLE
        assert motion.stop_calls >= 1

    def test_stop_in_fault_returns_409_with_reset_hint(self):
        exc = _call_rejected(stop_palletizer(_faulted()))
        assert exc.status_code == 409
        assert exc.detail.startswith("Stop rejected: palletizer is in FAULT")


class TestResetRoute:
    def test_reset_from_fault_clears_error_and_homes_to_idle(self):
        motion = FakeMotion()
        machine = _faulted(motion)

        async def scenario():
            response = await reset_palletizer(machine)
            await _wait_until(_in_state(machine, PalletizerState.IDLE))
            return response

        response = asyncio.run(scenario())
        assert response.success is True
        assert response.message.startswith("Fault cleared; homing.")
        assert machine.context.error_message == ""
        assert len(motion.calls_named("home")) == 1

    def test_reset_while_running_returns_409_with_stop_hint(self):
        release = threading.Event()
        machine = _machine(FakeMotion(home=release), configured=True)

        async def scenario():
            machine.begin()
            try:
                with pytest.raises(HTTPException) as exc_info:
                    await reset_palletizer(machine)
                return exc_info.value
            finally:
                machine.stop()
                release.set()

        exc = asyncio.run(scenario())
        assert exc.status_code == 409
        assert exc.detail.startswith("Reset rejected: palletizer is running (HOMING)")


class TestStatusRoute:
    def test_status_matches_progress(self):
        machine = _machine(configured=True)
        response = asyncio.run(get_status(machine))

        assert isinstance(response, StatusResponse)
        assert response.model_dump() == machine.progress
        assert response.state == "IDLE"
        assert response.total_boxes == 4

    def test_status_reports_fault_error(self):
        response = asyncio.run(get_status(_faulted()))
        assert response.state == "FAULT"
        assert response.error is not None


class TestVisionDetectRoute:
    def test_detection_is_queued_in_camera_frame(self, caplog):
        caplog.set_level(logging.INFO, logger=ROUTES_LOGGER)
        machine = _machine()
        payload = _detections_payload(
            {"x_mm": 50.0, "y_mm": -30.0, "z_mm": 10.0, "yaw_deg": 15.0}
        )

        response = asyncio.run(simulate_vision_detection(machine, payload))

        assert response.success is True
        assert list(machine.context.pending_detections_mm) == [(50.0, -30.0, 10.0, 15.0)]
        assert response.message == "Poses queued for pick (1 added)"
        assert any("API vision detect requested" in r.getMessage() for r in caplog.records)

    def test_missing_yaw_is_queued_as_zero(self):
        machine = _machine()
        payload = _detections_payload(
            {"x_mm": 50.0, "y_mm": -30.0, "z_mm": 10.0, "yaw_deg": None}
        )

        asyncio.run(simulate_vision_detection(machine, payload))

        assert list(machine.context.pending_detections_mm) == [(50.0, -30.0, 10.0, 0.0)]

    def test_detections_list_extends_queue_only_after_every_entry_validates(self):
        machine = _machine()
        machine.context.pending_detections_mm.append((1.0, 2.0, 3.0, 4.0))
        payload = json.loads(
            (Path(__file__).resolve().parent.parent / "data" / "camera_detections.json").read_text()
        )

        response = asyncio.run(simulate_vision_detection(machine, payload))

        queued = [
            (item["x_mm"], item["y_mm"], item["z_mm"], item["yaw_deg"])
            for item in payload["detections"]
        ]
        assert response.success is True
        assert list(machine.context.pending_detections_mm) == [(1.0, 2.0, 3.0, 4.0), *queued]
        assert response.message == f"Poses queued for pick ({len(queued)} added)"

    def test_invalid_entry_does_not_extend_the_queue(self):
        machine = _machine()
        machine.context.pending_detections_mm.append((1.0, 2.0, 3.0, 4.0))
        payload = _detections_payload(
            _detection_item(0),
            {"y_mm": 1.0, "z_mm": 2.0, "yaw_deg": 0.0},
        )

        exc = _call_rejected(simulate_vision_detection(machine, payload))

        assert exc.status_code == 422
        assert exc.detail == "Missing field required for vision detection"
        assert list(machine.context.pending_detections_mm) == [(1.0, 2.0, 3.0, 4.0)]

    def test_detections_must_be_a_list(self):
        machine = _machine()
        with pytest.raises(RequestValidationError):
            asyncio.run(
                simulate_vision_detection(
                    machine,
                    {"detections": {"x_mm": 1.0, "y_mm": 2.0, "z_mm": 3.0}},
                )
            )
        assert list(machine.context.pending_detections_mm) == []

    def test_missing_detections_key_returns_422(self):
        machine = _machine()
        machine.context.pending_detections_mm.append((1.0, 2.0, 3.0, 4.0))
        exc = _call_rejected(
            simulate_vision_detection(machine, {"description": "no detections here"})
        )

        assert exc.status_code == 422
        assert exc.detail == "detections key missing"
        assert list(machine.context.pending_detections_mm) == [(1.0, 2.0, 3.0, 4.0)]

    def test_non_object_entry_is_rejected_with_its_index(self):
        machine = _machine()
        payload = _detections_payload(_detection_item(0), 5)

        with pytest.raises(RequestValidationError) as exc_info:
            asyncio.run(simulate_vision_detection(machine, payload))

        locs = [error["loc"] for error in exc_info.value.errors()]
        assert locs == [("body", "detections", 1)]
        assert list(machine.context.pending_detections_mm) == []

    def test_every_invalid_entry_is_reported_by_index(self):
        machine = _machine()
        payload = _detections_payload(
            _detection_item(0, x_mm="not a number"),
            _detection_item(1),
            _detection_item(2, z_mm="also bad"),
        )

        with pytest.raises(RequestValidationError) as exc_info:
            asyncio.run(simulate_vision_detection(machine, payload))

        locs = [error["loc"] for error in exc_info.value.errors()]
        assert locs == [("body", "detections", 0, "x_mm"), ("body", "detections", 2, "z_mm")]
        assert list(machine.context.pending_detections_mm) == []

    def test_non_json_object_is_rejected(self):
        machine = _machine()
        exc = _call_rejected(
            simulate_vision_detection(
                machine,
                [{"x_mm": 1.0, "y_mm": 2.0, "z_mm": 3.0, "yaw_deg": 0.0}],
            )
        )

        assert exc.status_code == 422
        assert exc.detail.startswith("Vision detect rejected: request body must be a JSON object")
        assert list(machine.context.pending_detections_mm) == []

    def test_queued_detection_is_picked_at_transformed_position(self):
        motion = FakeMotion()
        machine = _machine(motion)
        asyncio.run(
            configure_palletizer(machine, {**CONFIG, "rows": 1, "cols": 1})
        )
        detection = _detection()
        asyncio.run(simulate_vision_detection(machine, _detections_payload(_detection_item())))

        async def scenario():
            await start_palletizer(machine)
            await _wait_until(lambda: motion.calls_named("place"))
            await _wait_until(_in_state(machine, PalletizerState.IDLE))

        asyncio.run(scenario())
        expected_m = camera_to_robot(np.array([detection.x_mm, detection.y_mm, detection.z_mm])) / 1000.0
        np.testing.assert_allclose(motion.calls_named("pick")[0][0], expected_m, atol=1e-12)

    def test_detection_in_fault_returns_409_and_is_not_queued(self):
        machine = _faulted()
        exc = _call_rejected(simulate_vision_detection(machine, _detections_payload(_detection_item())))

        assert exc.status_code == 409
        assert exc.detail.startswith("Vision detect rejected: palletizer is in FAULT")
        assert len(machine.context.pending_detections_mm) == 0

    def test_non_finite_detection_is_rejected_by_model(self):
        with pytest.raises(ValidationError):
            VisionDetection(x_mm=float("nan"), y_mm=0.0, z_mm=0.0)

    def test_transform_failure_returns_400_without_internal_detail(self, monkeypatch):
        calls = {"n": 0}

        def broken_transform(point):
            calls["n"] += 1
            if calls["n"] == 2:
                raise ValueError("point must have shape (3,)")
            return camera_to_robot(point)

        monkeypatch.setattr("api.routes.camera_to_robot", broken_transform)
        machine = _machine()
        machine.context.pending_detections_mm.append((1.0, 2.0, 3.0, 4.0))
        payload = _detections_payload(_detection_item(0), _detection_item(1))
        exc = _call_rejected(simulate_vision_detection(machine, payload))

        assert calls["n"] == 2

        assert exc.status_code == 400
        assert exc.detail.startswith("Vision detect rejected: detection could not be transformed")
        assert "shape" not in exc.detail
        assert list(machine.context.pending_detections_mm) == [(1.0, 2.0, 3.0, 4.0)]


class TestRequestValidationHandler:
    def test_422_names_action_and_fields_without_echoing_input(self):
        request = Request({
            "type": "http",
            "method": "POST",
            "path": "/palletizer/configure",
            "headers": [],
            "query_string": b"",
        })
        exc = RequestValidationError([
            {
                "type": "greater_than_equal",
                "loc": ("body", "rows"),
                "msg": "Input should be greater than or equal to 1",
                "input": -999,
                "ctx": {"ge": 1},
            }
        ])

        response = asyncio.run(request_validation_handler(request, exc))
        body = json.loads(response.body)

        assert response.status_code == 422
        assert body["detail"].startswith("POST /palletizer/configure rejected")
        assert body["errors"] == [
            {"field": "rows", "message": "Input should be greater than or equal to 1"}
        ]
        assert "-999" not in response.body.decode()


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

