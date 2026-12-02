# Vision palletizer

Python backend for the UR5e vision palletizer exercise: camera-frame detections, transforms, grid placement, and a palletizing state machine talking to URSim via `ur_rtde`.

## Commands

Run from `exercises/vision-palletizer/` unless noted.

**Stack:** `docker compose up -d` — PolyScope http://localhost:6080/vnc.html (power on robot), API http://localhost:8000/docs, health `curl http://localhost:8000/health`.

**Tests in container (authoritative):** `docker compose exec backend pytest -q`

**Local venv (math/unit work; may fail until robot deps are faked or marked):**

```bash
python3.10 -m venv .venv
source .venv/bin/activate
pip install -r backend/requirements.txt
cd backend && pytest -q
```

Ticket done = unit tests passed. No lint or type-check until explicitly requested.

## Docs

- `tickets.md` — what to build next (after you run ticket-split).
- [docs/WORKFLOW.md](docs/WORKFLOW.md) — how we work ticket-by-ticket.
- [docs/CONVENTIONS.md](docs/CONVENTIONS.md) — before changing transforms, motion, or the state machine.
- [docs/GLOSSARY.md](docs/GLOSSARY.md) — shared names when you add types or endpoints.

## Logging

Before working on any request, apply the **dev-journal** skill (`skills/dev-journal/`).