# Glossary

One-line terms for this exercise (vision-palletizer).

| Term | Meaning |
|------|---------|
| Camera frame | Coordinates reported by the mock vision system (`camera_detections.json`); origin and axes as implied by detection `x_mm`, `y_mm`, `z_mm`, `yaw_deg`. |
| Base frame | UR robot base / `{base}` frame; target for transformed pick poses. |
| TCP | Tool Center Point; the controlled flange/tool pose for motion commands. |
| Detection | One vision result (position + yaw) in the camera frame. |
| Pick pose | TCP pose at the pick target (after transform from camera frame). |
| Approach offset | Extra height above pick/place before descend (spec: ≥ 50 mm). |
| Slot | One grid cell index and its computed place pose. |
| Pallet origin | Anchor point for the grid on the pallet (configurable). |
| Grid | `rows`, `cols`, spacing, box size, fill order; defines place slots. |
| Home | Safe idle pose used on startup/reset (exact pose: **open** in spec). |
| Fault | Error state (`FAULT`); no further motion until recovery path runs. |
| Recovery | Transition out of `FAULT` back toward `IDLE` (details: **open**). |