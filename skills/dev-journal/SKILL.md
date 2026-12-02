---
name: dev-journal
description: >-
  Use at the start of every request in this repo to log the prompt, and whenever
  I say "note:" or run /note.
---

# Dev journal

Logging is append-only. Read [rules.md](rules.md) before writing.

## Every request (first)

1. Run `TZ=America/Toronto date '+%Y-%m-%d'` — never guess the timestamp.
2. Open the next numbered entry in `docs/ai-log/promptHistory.md` (live log starts at 1; backfilled items use B1, B2, …).
3. Append using [prompt-entry-template.md](prompt-entry-template.md). Set **Tool** to `Cursor` or `Claude Code` (whichever IDE is running the session). Set **Model** to the session model if known, otherwise `unknown`. Leave **Outcome** and **Verified by me** empty.
4. Paste the user’s prompt verbatim into a prompts.log.

## After the work

Fill **Outcome** only (one line): files changed and test result. Do not edit **Verified by me** (human only).

## Notes

When the user writes `note: …` or uses `/note`, append to `docs/ai-log/workNotes.md` using [note-entry-template.md](note-entry-template.md). Tag: `decision` | `assumption` | `friction` | `question-for-vention` | `idea`. Optional context on a separate `agent:` line.

If a note is a design decision with real trade-offs, **offer** an ADR in `docs/adr/` ([adr-template.md](adr-template.md)); do not write it unless asked.

## Summarize

On “summarize the log”, draft a **How I used AI** section for the README using [summary-template.md](summary-template.md). Quote the log; do not invent.