# Vision Palletizer — Tickets

## 1. Hard part

The camera-to-robot coordinate transform (`T1`) carries the most judgment: it fixes the intrinsic Z→Y→X rotation composition and the camera-mounting-to-base-frame assumption that every later ticket (grid placement, motion targets, gripper yaw, workspace checks) builds on. Get this wrong and every downstream position is silently off.

## 2. Contract

```python
# transforms/coordinate.py
def build_rotation_matrix(roll: float, pitch: float, yaw: float) -> np.ndarray  # radians -> 3x3
def camera_to_robot(point_camera: np.ndarray) -> np.ndarray                     # [x,y,z] mm -> [x,y,z] mm
def robot_to_camera(point_robot: np.ndarray) -> np.ndarray
def build_homogeneous_transform(rotation: np.ndarray, translation: np.ndarray) -> np.ndarray  # 4x4

# palletizer/grid.py
def calculate_place_positions(
    rows: int, cols: int,
    box_size_mm: Tuple[float, float, float],
    pallet_origin_mm: Tuple[float, float, float],
    spacing_mm: float = 10.0,
) -> List[Tuple[float, float, float]]

# robot/motion.py (MotionController, meters/radians)
def move_to_home(self) -> bool
def move_to_pick(self, position: list[float], orientation: Optional[list[float]] = None) -> bool
def move_to_place(self, position: list[float], orientation: Optional[list[float]] = None) -> bool

# palletizer/state_machine.py (PalletizerStateMachine)
on_enter_homing(self, _)    # drives move_to_home -> trigger('finished_homing')
on_enter_picking(self, _)  # drives move_to_pick  -> trigger('finished_picking')
on_enter_placing(self, _)  # drives move_to_place -> trigger('finished_placing' | 'cycle_complete')
def resume(self) -> bool    # IDLE -> PLACING from persisted progress (T15)

# palletizer/place_tracker.py (T14) — local JSON file of filled slots on the current pallet
class PlaceTracker:
    def load(self) -> Optional[PalletProgress]   # None if no file / empty
    def record_place(self, index: int, position_mm: tuple[float, float, float]) -> None
    def clear(self) -> None
# PalletProgress: grid config (rows, cols, box_size_mm, pallet_origin_mm, spacing_mm) + filled slot indices

# api/routes.py (FastAPI, already stubbed with request/response models)
POST /palletizer/configure  (PalletConfig)      -> ConfigResponse
POST /palletizer/start                          -> CommandResponse
POST /palletizer/stop                           -> CommandResponse
POST /palletizer/reset                          -> CommandResponse
GET  /palletizer/status                         -> StatusResponse
POST /palletizer/vision/detect (VisionDetection)-> CommandResponse
POST /palletizer/resume                         -> CommandResponse   (T15)
GET  /palletizer/debug/positions
POST /palletizer/debug/transform (VisionDetection)
```

## 3. Tickets

### T1 — Implement camera→robot rotation and translation
Depends on: none
Problem: `build_rotation_matrix` and `camera_to_robot` raise `NotImplementedError`. Need the intrinsic Z→Y→X rotation from the camera mounting RPY (15°, -10°, 45°) composed with the mounting translation (500, 300, 800 mm).
- Given roll=15°, pitch=-10°, yaw=45°, when `build_rotation_matrix` is called, then it returns an orthonormal 3x3 matrix (R·Rᵀ ≈ I, det ≈ 1).
- Given a detection point in camera frame, when `camera_to_robot` is called, then it returns `R @ point + translation` using the mounting spec constants.
- Given a point that is not length-3, when `camera_to_robot` is called, then it raises `ValueError`.
Files: `backend/transforms/coordinate.py`
Size: M

### T2 — Implement inverse transform and homogeneous-matrix helper
Depends on: T1
Problem: `robot_to_camera` and `build_homogeneous_transform` are stubs needed for round-tripping and for later debug tooling.
- Given rotation `R` and translation `t`, when `build_homogeneous_transform` is called, then it returns a 4x4 matrix with `R` in the top-left 3x3, `t` as the last column, and `[0,0,0,1]` as the last row.
- Given a robot-frame point `p`, when `robot_to_camera(camera_to_robot(p))` is called, then the result is within floating-point tolerance of `p`.
Files: `backend/transforms/coordinate.py`
Size: S
→ Leads into **Bonus #13** (unit tests), see T10.

### T3 — Calculate N×M grid place positions
Depends on: none
Problem: `calculate_place_positions` raises `NotImplementedError`. Need row-by-row fill from the pallet origin, spaced by box size + gap.
- Given rows=2, cols=2, box_size=(100,100,50)mm, origin=(400,-200,100)mm, spacing=10mm, when called, then it returns 4 positions filling row-by-row starting at the origin, each offset by `box_size + spacing` along the appropriate axis.
- Given rows=1, cols=1, when called, then it returns exactly one position equal to `pallet_origin_mm`.
- Given rows=0 or cols=0, when called, then it raises `ValueError`.
Files: `backend/palletizer/grid.py`
Size: S
→ Leads into **Bonus #14** (logging/visualizing calculated positions), see T13.

### T4 — Implement pick/place/home motion sequences
Depends on: none (ordered after T1–T3 per sequencing rule)
Problem: `move_to_home`, `move_to_pick`, `move_to_place` raise `NotImplementedError`. Each must respect the >=50mm approach-height safety rule.
- Given a pick position, when `move_to_pick` is called, then the mock move log shows, in order: approach (position + `APPROACH_HEIGHT_OFFSET`) → descend to position → `close_gripper` → retract to approach height.
- Given a place position, when `move_to_place` is called, then the mock move log shows: approach → descend → `open_gripper` → retract.
- Given `move_to_home` is called, when the robot is in mock mode, then it issues a joint/linear move to a defined home pose and returns `True`.
Files: `backend/robot/motion.py`
Size: M

### T5 — Wire HOMING/PICKING state callbacks
Depends on: T1, T3, T4
Problem: `on_enter_homing` and `on_enter_picking` raise `NotImplementedError`. They must call into `MotionController`/transform and advance the state machine on success, or fault on failure.
- Given the machine enters `HOMING`, when `move_to_home` succeeds, then `finished_homing` is triggered and state becomes `PICKING`.
- Given the machine enters `PICKING`, when a camera-frame detection is loaded and transformed via `camera_to_robot`, then `move_to_pick` is called with the transformed position and `finished_picking` is triggered on success.
- Given `move_to_pick` returns `False` or raises, when picking runs, then `fault(message)` is called and state becomes `FAULT` instead of raising uncaught.
Files: `backend/palletizer/state_machine.py`
Size: M

### T6 — Wire PLACING callback and cycle completion
Depends on: T3, T4, T5
Problem: `on_enter_placing` raises `NotImplementedError`. Must consume the next grid position, place it, advance `current_box_index`, and either loop or complete the cycle.
- Given the machine enters `PLACING` with boxes remaining, when `move_to_place` succeeds, then `current_box_index` increments and `finished_placing` is triggered (back to `PICKING`).
- Given the machine enters `PLACING` on the last box, when `move_to_place` succeeds, then `cycle_complete` is triggered and state returns to `IDLE`.
- Given `move_to_place` fails, when placing runs, then `fault(message)` is called instead of raising uncaught.
Files: `backend/palletizer/state_machine.py`
Size: S

### T7 — FAULT recovery and graceful stop
Depends on: T5, T6
Problem: Confirm `reset()` and `stop()` behave correctly once real transitions (T5/T6) can actually enter `FAULT` and running states.
- Given the machine is in `FAULT`, when `reset()` is called, then `error_message` is cleared, the arm homes via `HOMING`, and state ends in `IDLE` without starting a cycle (a failed home faults again). Same from `IDLE` after a stop. (decision: user, 2026-12-05)
- Given the machine is mid-cycle (`HOMING`/`PICKING`/`PLACING`), when `stop()` is called, then the in-flight move is halted (async ur_rtde move + `stopJ`/`stopL`), the arm does not reach its target, and state is `IDLE` without raising. (decision: user, 2026-12-05)
- Given `stop()` is called while already `IDLE`, when invoked, then it returns `True` as a no-op.
Files: `backend/palletizer/state_machine.py`, `backend/robot/motion.py`
Size: M

### T8 — REST API: configure / start / stop / reset / status
Depends on: T3, T7
Problem: These five routes currently return `501`. Wire them to `PalletizerStateMachine` and `calculate_place_positions`.
- Given a valid `PalletConfig` while `IDLE`, when `POST /configure` is called, then `state_machine.configure(...)` runs, place positions are computed, and `ConfigResponse(success=True)` is returned.
- Given the palletizer is configured, when `POST /start` is called, then `begin()` is invoked and `CommandResponse(success=True)` is returned; if not yet configured, a 4xx/`success=False` response is returned instead (error path).
- Given any state, when `GET /status` is called, then it returns `state_machine.progress` as a `StatusResponse`.
Files: `backend/api/routes.py`
Size: M
→ Covers **Bonus #10** (part 1 of 2, see T9).

### T9 — REST API: vision detect + debug endpoints
Depends on: T1, T8
Problem: `/vision/detect` and `/debug/transform` must exercise the camera→robot transform end-to-end; `/debug/positions` exposes the computed grid.
- Given a `VisionDetection` posted to `/vision/detect`, when the camera-frame point is transformed via `camera_to_robot`, then the robot-frame pick position is stored on the context and `CommandResponse(success=True)` is returned.
- Given a `VisionDetection` posted to `/debug/transform`, when processed, then the response includes both the original camera-frame values and the transformed robot-frame values.
- Given a detection that fails to transform (e.g. malformed point), when posted, then the endpoint returns a 4xx/5xx with an error detail instead of a bare 500 traceback (error path).
Files: `backend/api/routes.py`
Size: S
→ Completes **Bonus #10**; also the integration point for **Bonus #11** (T11).

### T10 — Unit tests for transformation math
Depends on: T1, T2
Problem: No tests cover `coordinate.py`. Need known input/output pairs to lock in the rotation convention.
- Given the camera mounting RPY (15°, -10°, 45°) and a known camera-frame point, when `camera_to_robot` is called, then the result matches a hand-computed expected value within a small tolerance (e.g. 1e-6 mm).
- Given roll=pitch=yaw=0 and zero translation, when `camera_to_robot` is called, then the output equals the input exactly.
Files: `backend/tests/test_coordinate.py` (new)
Size: S
→ Satisfies **Bonus #13** (links back to T1/T2).

### T11 — Gripper yaw adjustment for rotated boxes
Depends on: T1, T4, T9
Problem: `move_to_pick`/`move_to_place` accept an `orientation` override but nothing currently derives it from detection `yaw_deg`. Need the detected box yaw to rotate the tool about its downward Z axis.
- Given a detection with `yaw_deg=15` in camera frame, when the pick position is computed, then the resulting TCP orientation's Z-rotation component reflects the detection yaw combined with the camera mounting yaw (not just the default downward orientation).
- Given `yaw_deg=0`, when the pick position is computed, then the orientation equals `get_default_orientation()` unchanged.
Files: `backend/transforms/coordinate.py`, `backend/robot/motion.py`, `backend/palletizer/state_machine.py`
Size: S
→ Satisfies **Bonus #11** (links back to T1 and T9).

### T12 — Workspace validation before motion
Depends on: T3, T4
Problem: No check currently prevents commanding the robot to an unreachable target.
- Given a target position inside the configured workspace bounds, when `move_to_pick`/`move_to_place` is called, then the motion proceeds normally.
- Given a target position outside the configured workspace bounds, when `move_to_pick`/`move_to_place` is called, then it raises `ValueError` (or returns `False`) and no move is issued to the connection (error path).
Files: `backend/robot/motion.py` (or new `backend/transforms/workspace.py`)
Size: S
→ Satisfies **Bonus #12**.

### T13 — Log/expose calculated positions for debugging
Depends on: T3, T8
Problem: Grid positions aren't logged anywhere, and `/debug/positions` is still a 501 stub.
- Given `calculate_place_positions` runs, when positions are computed, then each is logged at INFO level with its grid index and (x,y,z).
- Given `GET /debug/positions` is called after configuration, then it returns the full list of currently calculated place positions.
Files: `backend/palletizer/grid.py`, `backend/api/routes.py`
Size: S
→ Satisfies **Bonus #14** (links back to T3).

### T14 — Persist successful place operations to a pallet tracker file
Depends on: T6
Problem: `current_box_index` lives only in memory, so a stop, fault or restart mid-pallet loses which slots are already filled. Record each successful place in a local file for the current pallet, and clear it when the pallet is full.
- Given `move_to_place` succeeds for slot `i`, when PLACING advances, then the tracker file records slot `i` with its position and grid config, and an INFO log line names the slot.
- Given the last slot is placed, when `cycle_complete` fires, then the tracker file is cleared.
- Given `move_to_place` fails or the result is dropped as stale, when PLACING ends, then the tracker file is unchanged (error path).
Files: `backend/palletizer/place_tracker.py` (new), `backend/palletizer/state_machine.py`, `backend/tests/test_place_tracker.py` (new)
Size: S
→ Covers **Bonus #15 (user-added)**, part 1 of 2, see T15.

### T15 — Resume a pallet from IDLE straight into PLACING
Depends on: T7, T14
Problem: After an interrupted cycle where the gripper still holds a box, the operator has made the cell safe and reset the fault, and the machine is in `IDLE`. `resume()` should load the tracker file and place the held box into the next unfilled slot without re-homing or re-picking.
- Given `IDLE` and a tracker file with filled slots `0..k-1` that matches the current grid config, when `resume()` is called, then the machine enters `PLACING` with `current_box_index = k`, places into slot `k`, and continues the normal cycle.
- Given no tracker file, or one whose grid config doesn't match, when `resume()` is called, then it returns `False`, the state stays `IDLE`, and no motion is sent (error path).
- Given state is not `IDLE` (e.g. still `FAULT`), when `resume()` is called, then it returns `False` without a transition.
Files: `backend/palletizer/state_machine.py`, `backend/api/routes.py`, `backend/tests/test_state_machine.py`
Size: M
→ Completes **Bonus #15 (user-added)**.

## 4. Coverage check

| README requirement | Ticket(s) |
|---|---|
| Mandatory #1 Camera→robot transform applies rotation + translation | T1 |
| Mandatory #2 Grid positions from rows/cols/box size/origin/spacing | T3 |
| Mandatory #3 Grid fills row-by-row from origin, accounting for box size | T3 |
| Mandatory #4 Robot moves to home on startup/reset | T4, T5 |
| Mandatory #5 Pick sequence: approach→descend→grip→retract | T4 |
| Mandatory #6 Place sequence: approach→descend→release→retract | T4 |
| Mandatory #7 Approach heights >= 50mm | T4, T12 |
| Mandatory #8 State machine IDLE→HOMING→PICKING→PLACING→IDLE | T5, T6 |
| Mandatory #9 FAULT state with recovery and graceful stop | T7 |
| Bonus #10 REST API (configure/start/stop/status/vision detect) | T8, T9 |
| Bonus #11 Gripper rotation adjusts for rotated boxes | T11 |
| Bonus #12 Target positions validated against workspace | T12 |
| Bonus #13 Unit tests verify transformation math | T10 |
| Bonus #14 Calculated positions logged/visualized | T13 |
| Bonus #15 (user-added, not in README) Place tracker file + resume into PLACING | T14, T15 |

## 5. Open questions

```text
CONFIRM (product intent/authority): The README's camera mounting spec (position 500,300,800mm; RPY 15°/-10°/45°) — is this meant to directly express the camera frame's pose as seen *from* the robot base frame (i.e. T_base_to_camera = [R(roll,pitch,yaw) | translation], built straight from these numbers), or is there an additional known offset (e.g. a flange/tool-frame mount point) not stated in the README that sits between the base and the camera?
Default if unconfirmed: Treat the given position/RPY as T_base_to_camera directly — no intermediate offset.
Blocks: T1
Answer: ___ (from: ___)
```

```text
CONFIRM (product intent/authority): What TCP pose (or joint configuration) counts as "home" for move_to_home (Mandatory #4)? Nothing in the README or state machine defines it. The only hint in the codebase is RobotConnection's mock-mode fallback data (not currently wired to move_to_home, not labeled as a spec): get_tcp_pose() mock returns [0.0, -0.4, 0.4, 0.0, 3.14159, 0.0] (x,y,z in meters, rx,ry,rz axis-angle) commented "mock home position"; get_joint_positions() mock returns [0.0, -1.57, 1.57, -1.57, -1.57, 0.0] radians (uncommented, shape of a plausible home joint set).
Default if unconfirmed: Use the commented mock TCP pose [0.0, -0.4, 0.4, 0.0, 3.14159, 0.0] from connection.py as the home target for move_to_home.
Blocks: T4
Answer: ___ (from: ___)
```

```text
CONFIRM (product intent/authority): For "intrinsic rotations: Z → Y → X", should the combined rotation matrix be composed as R = Rz(yaw) · Ry(pitch) · Rx(roll) (applied to column vectors as R @ v)?
Default if unconfirmed: Use R = Rz(yaw) · Ry(pitch) · Rx(roll).
Blocks: T1, T2, T10, T11
Answer: ___ (from: ___)
```

```text
CONFIRM (product intent/authority): The README doesn't specify UR5e workspace/safety bounds for Bonus #12. What bounds should "validated against robot workspace" check against — nominal UR5e reach envelope, a configured safety box, or something else?
Default if unconfirmed: Validate against a spherical reach envelope of 850mm radius from the robot base, plus a minimum Z (e.g. 0mm, above the table).
Blocks: T12
Answer: ___ (from: ___)
```

```text
CONFIRM (product intent/authority): For Bonus #11, how should a detected box's `yaw_deg` combine with the fixed downward tool orientation to produce the final TCP orientation — simple addition to the Z-axis-angle component, or a full rotation-matrix composition with the base orientation?
Default if unconfirmed: Add the detection yaw (converted to radians, adjusted for camera mounting yaw) directly to the Z component of the default downward axis-angle orientation.
Blocks: T11
Answer: ___ (from: ___)
```

```text
CONFIRM (product intent/authority): Is the camera a stationary mount at the fixed pose given in the README (position/RPY constant, detections read once from a static file), or is it eye-in-hand — mounted on the arm/gripper/flange, with its effective pose in the base frame changing as the robot moves, and the target needing to stay in view ("optical axis toward the scene") throughout the pick motion?
Default if unconfirmed: Stationary mount — the camera pose in the README is a fixed constant used to build a single, static T_base_to_camera transform; no re-sensing or visibility constraint during arm motion.
Blocks: T1, T4, T5
Answer: Proceeding with default (stationary mount, fixed T_base_to_camera) pending proctor confirmation — unblocks T1/T4/T5 to start. (from: user, 2026-12-02, not yet confirmed by proctor — revisit if answer differs)
```

```text
CONFIRM (product intent/authority): Mandatory #4 says the robot homes on startup/reset. Should resume() go IDLE -> PLACING directly with the held box (no homing), or home first while still holding the payload and then place?
Default if unconfirmed: Go IDLE -> PLACING directly; the approach move to the slot's approach height is the first motion.
Blocks: T15
Answer: ___ (from: ___)
```

```text
CONFIRM (product intent/authority): How does the system know the gripper still holds a box and that resuming is safe? Nothing reports payload today (the gripper is mocked).
Default if unconfirmed: The operator's explicit resume() call (or POST /resume) is the confirmation that a box is held and the cell is safe; no sensor check.
Blocks: T15
Answer: ___ (from: ___)
```

```text
CONFIRM (product intent/authority): Where does the tracker file live, and what happens if it is present when the operator calls configure() with a different grid or start() for a fresh pallet?
Default if unconfirmed: JSON at backend/data/pallet_progress.json (overridable by env var); configure()/start() leave it alone, and resume() refuses when the stored grid config differs from the current one.
Blocks: T14, T15
Answer: ___ (from: ___)
```
