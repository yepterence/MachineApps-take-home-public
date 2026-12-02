# Work notes

Append-only. See `skills/dev-journal/`.

## 2026-12-02 — friction (migrated from repo root)

Dec2, 2026
- Cloned repo, reading README under vision palletizer
- Found docker requirement, which was previously installed. 
- Runing the program with given instructions.
- Reading the readme tells me that the goal is to read from the camera_detections.json file and transform (move) to each position from camera frame to robot base frame before commanding the robot to pick. It should be able to handle different detection sets, which tells me that it is able to detect transformations that can lead to unwanted positions of arm or impossible positions. Judging by the structure of backend/, I can see that program is segragated with modules for detecting state, robot connection, etc and noticed that the coordinate module under transforms needs implemention of the transform, motion,  code.
- The requirements confirms previous observation along with tool control point target positions for placing boxes in the palletizer module.
- gripper/picker height caution in approach - criteria : >= 50mm above targets
- state_machine module requires extension with business logic
- unfinished rest api endpoints.
- what is home position coordinates for Robot? -> AI miss
- Noticed that Camera mounting is a bit ambiguous, is it on arm or mounted at pose from baseframe? -> AI miss
- Current plan:
    - Guide AI to create tickets to organize my tasks based on Acceptance Criteria and Mandatory requirements as 'M' tickets and bonus actions as 'B' and have it link 'B' tickets to associated 'M' tickets if applicable.
    - Add tests for acceptance criteria for each task
        - Split into:
            - Mandatory functional actions
            - Correct error boundaries
            - edge cases
-

## 2026-12-02 15:30 — assumption

Let's operate on the assumption that we're working with a statically mounted camera at pose from base frame, and all the motions are to be coordinated from that perspective until answers have been received from proctor.

agent: Filled the "stationary vs. eye-in-hand" open question in tickets.md with this default, unblocking T1/T4/T5 to proceed. Marked as pending proctor confirmation, not a final answer — revisit if the proctor says eye-in-hand instead.