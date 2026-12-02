# Conventions (vision-palletizer)

## Units at boundaries

- API and domain types: millimetres and degrees.
- `ur_rtde` calls: metres, radians, axis-angle rotation vectors.
- Convert in one place; do not mix units inside maths helpers.

## Camera → base transform

- Apply the README camera mount (position, intrinsic Z→Y→X rotation).
- Add a unit test with at least one known camera point and expected base point.

## Structure

- Transform and grid maths: pure functions on immutable data.
- Robot I/O: thin imperative shell around those functions so maths tests run without URSim.

## State machine

- Callbacks must not block; long motion on a worker so `/status` and `/stop` stay responsive.
- Every robot command has a timeout and a clear failure path to `FAULT`.

## Test doubles

- Robot and gripper behind interfaces; unit tests use fakes and should not require URSim.

## Style

- Match existing code in this repo.
- Comments explain why, not what.