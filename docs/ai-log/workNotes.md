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

### Plan
1. Use the AI agent to draft tickets from the acceptance criteria:
   - **M** tickets for mandatory requirements, **B** tickets for bonus items
   - each B ticket linked to the M ticket it extends, where applicable
2. Write tests from each ticket's acceptance criteria, in three groups:
   - mandatory behaviour
   - error boundaries (invalid input, unreachable targets, faults)
   - edge cases

> agent: Filled the eye-to-hand vs eye-in-hand open question in `tickets.md` with assumption A1, which unblocks T1, T4 and T5. Marked as pending confirmation, not a final answer; revisit if Vention says the camera is on the arm.