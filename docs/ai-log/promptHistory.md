# Prompt history

Append-only. See `skills/dev-journal/`. See prompts.log for detailed prompts.

## Backfilled

Paste earlier prompts here as B1, B2, … with `(backfilled)` in the heading. Live log starts at 1 below.

---

## 1 — 2026-12-02

- **Tool:** AI agent
- **Model:** unknown
- **Intent:** Added a prompt to repo and had agent setup agent helpers to log (skills, AGENTS, docs)
- **Outcome:** Created skills/, docs/, AGENTS.md, CLAUDE.md, symlinks; removed root log stubs; tests not run (setup only).
- **Verified by me: *Yes*


```
- **Tool:** Cursor
- **Model:** unknown
- **Intent:** Resolve setup contradictions
- **Outcome:** dev-journal Tool=Cursor/Claude Code; WORKFLOW+AGENTS unit-tests-only; venv unchanged; tests not run.
- **Verified by me:*Yes*

```
1. keep venv, 2. unit tests for now, until explicit type check requested. 3. Ai agent is going to be cursor. 
```

- **Tool:** Cursor
- **Model:** GPT-5.6 Sol
- **Intent:** Update dev-journal note formatting to match the existing work-note style
- **Outcome:** Updated dev-journal instructions, rules, and note template to use concise nested bullets; added request logs; tests not run (documentation only).
- **Verified by me:**

- **Tool:** Cursor
- **Model:** Gemini 4 Neon
- **Intent:** Learn about rotational matrix and homogenous transforms and workflow around it.
- **Outcome:** Learned about workflow and how these matrices are calculated and why.
- **Verified by me:**

## 5 — 2026-12-03 00:36

- **Tool:** Cursor
- **Model:** Gemini 4 Neon
- **Intent:** Implement build_rotation_matrix, build_homogeneous_transform, and unit tests per Coordinate Transform Builders Plan
- **Outcome:** Implemented build_rotation_matrix and build_homogeneous_transform in backend/transforms/coordinate.py and added backend/tests/test_coordinate.py; 26/26 pytest tests pass in local venv.
- **Verified by me:**

## 6 — 2026-12-03 06:52

- **Tool:** Cursor
- **Model:** Gemini 4 Neon
- **Intent:** Implement build_inverse_transform, camera_to_robot, and robot_to_camera using homogeneous transforms, plus unit tests
- **Outcome:** Implemented build_inverse_transform, camera_to_robot, and robot_to_camera in backend/transforms/coordinate.py and added tests in backend/tests/test_coordinate.py; 43/43 pytest tests pass in local venv.
- **Verified by me:**

## 7 — 2026-12-03 09:36

- **Tool:** Cursor
- **Model:** Gemini 4 Neon
- **Intent:** Implement /debug/transform endpoint in routes.py to exercise camera_to_robot and robot_to_camera
- **Outcome:** Implemented POST /palletizer/debug/transform in backend/api/routes.py and added backend/tests/test_routes.py; 46/46 pytest tests pass in local venv.
- **Verified by me:**

## 8 — 2026-12-03

- **Tool:** Cursor
- **Model:** Gemini 4 Neon
- **Intent:** Implement calculate_place_positions (T3) and unit tests per plan
- **Outcome:** Implemented calculate_place_positions in backend/palletizer/grid.py and added backend/tests/test_grid.py; 81/81 pytest tests pass in Docker backend container (35/35 in test_grid.py).
- **Verified by me:**

## 9 — 2026-12-03

- **Tool:** Cursor
- **Model:** Gemini 4 Neon
- **Intent:** Wire GET /debug/positions in routes.py to palletizer.grid.calculate_place_positions with tests
- **Outcome:** Wired GET /palletizer/debug/positions in backend/api/routes.py to palletizer.grid.calculate_place_positions and added route tests in backend/tests/test_routes.py; 84/84 pytest tests pass in Docker backend container (6/6 in test_routes.py).
- **Verified by me:**

## 10 — 2026-12-03

- **Tool:** Cursor
- **Model:** Gemini 4 Neon
- **Intent:** Implement T4 MotionController primitives, strict vertical-only moveL guard, and home/pick/place sequences with TDD tests
- **Outcome:** Implemented MotionController primitives and home/pick/place sequences in backend/robot/motion.py and added backend/tests/test_motion.py; 126/126 pytest tests pass in Docker backend container (42/42 in test_motion.py).
- **Verified by me:**
## 11 — 2026-12-04

- **Tool:** Cursor
- **Model:** unknown
- **Intent:** Add logging module (file+console, rotating 10MB) and replace prints/log restrictions in robot/motion.py
- **Outcome:** Added backend/app_logging.py (rotating 10MB logs/app.log + console), wired in main.py, replaced prints with logging and added error logs for refusals/aborts in robot/motion.py, tests moved to caplog; 129/129 pass in Docker.
- **Verified by me:**
