# Workflow

## Tickets

Start writing code only when I name a ticket, for example "start T1". Editing or approving tickets.md is not a go-ahead.
Work one ticket at a time from `tickets.md`. Touch only the files that ticket lists.

## TDD

Red, green, refactor: write the failing Given/When/Then test first, make it pass, then clean up.

For error-path tests, assert state is unchanged and no motion command was sent (use fakes).

## Done means tested

Run **unit tests** before reporting a ticket done (no lint or type-check unless you explicitly ask to add them):

- In Docker: `docker compose exec backend pytest -q` (from `exercises/vision-palletizer/`).

Local `pytest -q` in a venv is optional until imports and markers are sorted.

## Handoff

Stop after each ticket. Report only: files changed, test command, result. No recap.

## Product authority

Never resolve a `CONFIRM (product intent/authority)` item yourself; stop and ask.

## Options

When asked for options, give at most three, one line each, each with a trade-off.

## Scope

Do not add dependencies, rename public APIs, or reformat untouched code without asking.

## Git

Do not commit; commit when tests pass (human).