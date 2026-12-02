# `tickets.md` format (in order)

## 1. Hard part

One or two lines: which piece carries the most judgment and weight, and why. It's scheduled first (T1). This is a planning note, not a go-ahead.

## 2. Contract

Short interfaces between layers: function signatures, endpoints, request/response shapes, core data shapes.

## 3. Tickets

Numbered T1–Tn. Hard part first as a thin vertical slice; stub scaffolding where needed.

Each ticket:

- Title (imperative)
- `Depends on:` other tickets, or none
- Brief description of problem.
- 1–3 Given/When/Then criteria (include at least one error path where applicable)
- Likely files
- Size: **S** (under ~1 hour) or **M** (under ~half day)

## 4. Coverage check

Table mapping each README requirement (mandatory and bonus) to a ticket. Flag unmapped rows as `MISSING`.

## 5. Open questions

Per unresolved behaviour:

```text
CONFIRM (product intent/authority): <question>
Default if unconfirmed: <assumption>
Blocks: <ticket ids>
Answer: ___ (from: ___)
```