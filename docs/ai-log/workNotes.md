## 2026-12-02: Setup and scoping

### Setup
- Forked and cloned the repo; working in `exercises/vision-palletizer`.
- Docker Desktop was already installed (macOS). Started the stack with `docker compose up -d` following the README.

### Understanding the task
- Goal: read box detections from `backend/data/camera_detections.json`, convert each from the camera frame to the robot base frame, then pick each box and place it in an N×M grid.
- The service must handle other detection sets, not just this file. So targets can't be trusted blindly: a detection can map to a pose the arm can't reach or shouldn't move to, and that needs to be checked before any motion.
- Pick and place approach heights must be at least 50 mm above the target.

### Learnings
Working through how eye-to-hand camera transforms and kinematics fit together for a pick-and-place task: separating the robot base frame from arm/home poses and flange-to-TCP offsets, building 3x3 rotation matrices using intrinsic Z -> Y -> X angles, pairing them with a physical camera-to-base translation vector in a 4x4 homogeneous transform, and validating the math with unit tests and a 50 mm approach offset before moving in URSim.
Used URSim to define the correct joint angles and orientation for setting up an appropriate home position.
Enabled remote control on URSim to visualize movements.

## 2026-12-04 - 06: Motion and transform learnings

### Learnings
Working through how home posture, approach orientation, and yaw fit together for a pick: checking whether move_to_home() using HOME_JOINTS with _move_joint already works for URSim before changing the controller, separating joint-space angles including the wrist from the Cartesian axis-angle vector [rx, ry, rz] when an orientation input makes the wrist jump, and setting orientation at approach_pose before the vertical descent so the wrist over the target follows that approach.
Using getActualQ() to read live joint angles when diagnosing a failed approach, and using the move-success result to decide close_gripper().
For a top-down pick on a yaw-rotated item, yaw_deg turns the gripper about the vertical axis at approach_pose and then moveL descends, with test angles taken around zero.
Folding yaw by box symmetry reduces wrist rotation, and the exact detected yaw is kept when the part direction or the place orientation matters.
The same 4x4 homogeneous transform converts points from the camera frame to the robot base and back.
### Codebase survey (`backend/`)
- The backend is already split into modules: transforms, palletizer (grid and state machine), robot (connection and motion) and the API.
- To implement:
  - `transforms/coordinate.py`: camera ↔ base frame transforms
  - `palletizer/grid.py`: tool center point (TCP) targets for each grid slot
  - `robot/motion.py`: home, pick and place motions
  - `palletizer/state_machine.py`: the business logic in each state
  - `api/routes.py`: the REST endpoints (all currently return 501)

### Open questions
1. **Home position:** the spec doesn't define one, so it's my choice. I'll pick a safe joint configuration and document it.
2. **Camera mounting:** the spec gives a fixed pose relative to the robot base, but doesn't say whether the camera is fixed in the cell (eye-to-hand) or mounted on the arm (eye-in-hand).

### Assumptions
| # | Assumption | Status |
| --- | --- | --- |
| A1 | The camera is fixed in the cell (eye-to-hand) at the given pose in the robot base frame, so all transforms are camera → base. | Working assumption; pending confirmation from Vention |
| A2 | yaw_deg 0 is the camera's yaw 0. A box at 0 is squared to the default tool orientation, and any other yaw is a rotation from that. | Decided 2026-12-06 |
| A3 | The README's intrinsic Z → Y → X order is R = Rz(yaw) @ Ry(pitch) @ Rx(roll), and that rotation is what the later transform and yaw work uses. | Taken from the README |
| A4 | Home is the joint pose taken from URSim. The first assumed pose pointed the tool upward and left the arm joints pointing straight up, so it was replaced with the URSim joints. | Decided from URSim |
| A5 | Approach height is 100 mm above the target, and it stays at least 50 mm. | Kept; matches the spec |
| A6 | Motion commands are sent asynchronously so a move does not block the other processes running in the background. This should have been an ADR, and none was written. | Decided 2026-12-04 |
| A7 | Picks are taken from a queue of detection requests. | Decided 2026-12-04 |
| A8 | reset() homes the arm and then ends in IDLE, rather than leaving it IDLE at the position where it stopped. | Decided 2026-12-05 |
| A9 | stop() halts the move in flight with stopJ/stopL, rather than waiting for the current step to finish. | Decided 2026-12-05 |
| A10 | When the detection queue is empty, the wait times out after 30 seconds (DETECTION_WAIT_S). | Default in the state machine |

### Plan
1. Use the AI agent to draft tickets from the acceptance criteria:
   - **M** tickets for mandatory requirements, **B** tickets for bonus items
   - each B ticket linked to the M ticket it extends, where applicable
2. Write tests from each ticket's acceptance criteria, in three groups:
   - mandatory behaviour
   - error boundaries (invalid input, unreachable targets, faults)
   - edge cases

> agent: Filled the eye-to-hand vs eye-in-hand open question in `tickets.md` with assumption A1, which unblocks T1, T4 and T5. Marked as pending confirmation, not a final answer; revisit if Vention says the camera is on the arm.


### Lessons learned
Writing the motion tickets before one model of a cycle meant the first pick sequence had to be reworked once URSim was in the loop. Home, tool tilt, and box yaw started as one orientation: move_to_home() is a joint move to HOME_JOINTS, the downward tool pose is the Cartesian axis-angle set at approach_pose, and yaw_deg is a wrist-3 turn at approach height before a vertical moveL that holds that orientation. T11 first carried yaw inside the moveJ_IK transit, and the wrist never visibly turned, so the sequence was rewritten to transit at the default orientation, turn only wrist 3 with _move_joint, then descend.
The same gap showed up in the cycle edges. T6 returned the last box straight to IDLE; later runs needed a home before IDLE when the pallet is full, and a home that waits in PICKING when the detection queue runs out.
A detection with z_mm of 0 also reached the arm only on the first end-to-end run, landing near 800 mm with no IK solution, because the workspace check was still a later ticket.
