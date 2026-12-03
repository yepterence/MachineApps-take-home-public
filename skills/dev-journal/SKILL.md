---
name: dev-journal
description: >-
  Use at the start of every request in this repo to log the prompt, and whenever
  I say "note:" or run /note.
---

# Dev journal

Logging is append-only. Read [rules.md](rules.md) before writing.

## Every request (first)

1. Run `TZ=America/Toronto date '+%Y-%m-%d'` exclude time of event — never guess the timestamp.
2. Open the next numbered entry in `docs/ai-log/promptHistory.md` (live log starts at 1; backfilled items use B1, B2, …).
3. Append using [prompt-entry-template.md](prompt-entry-template.md). Set **Tool** to `Cursor` or `Claude Code` (whichever IDE is running the session). Set **Model** to the session model if known, otherwise `unknown`. Leave **Outcome** and **Verified by me** empty.
4. Paste the user’s prompt verbatim into a prompts.log. use indexes to be able to provide reference to promptHistory and associated prompt.

## After the work

Fill **Outcome** only (one line): files changed and test result. Do not edit **Verified by me** (human only).

## Notes

When the user writes `note: …` or uses `/note`, append to `docs/ai-log/workNotes.md` using [note-entry-template.md](note-entry-template.md). Match the existing work-note style:

- Write concise first-person bullet points rather than prose transcripts.
- Preserve the user's meaning and wording, correcting only obvious spelling or grammar.
- Use nested bullets for supporting observations, plans, criteria, and substeps.
- Group related notes under a dated, tagged heading; reuse today's matching section only when it is the final section and can be extended append-only.
- Add agent context only when needed to explain a consequential assumption or correction, and format it as a nested bullet rather than an `agent:` paragraph.

Tags: `decision` | `assumption` | `friction` | `question-for-vention` | `idea`.

If a note is a design decision with real trade-offs, **offer** an ADR in `docs/adr/` ([adr-template.md](adr-template.md)); do not write it unless asked.

## Summarize

On “summarize the log”, draft a **How I used AI** section for the README using [summary-template.md](summary-template.md). Quote the log; do not invent.