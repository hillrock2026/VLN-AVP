# Model-output contract v1 (→ `AgentIntent` v1)

**Status:** introduced by M1-05B. This document defines the interface between a
model (e.g. ZDTaichu5.0-9B) and the VLN-AVP Intelligence side. It freezes a
*project* interface for prompt and adapter development. It is **not** a
verified description of any real model's output — no model is integrated in
this phase, and future real inference must confirm compatibility (see
§6).

Adapter: `src/vln/intent/model_output.py` — `parse_model_output(raw_text) -> AgentIntent`.

---

## 1. Contract

The model output is **one compact JSON object** whose fields are exactly the
`AgentIntent` v1 payload fields:

```json
{"contract_version":"1","intent_id":"intent-0001","action":"parking.move","target":{"x":1.5,"y":-2.25,"heading":0.5}}
```

This deliberately reuses the frozen `AgentIntent` v1 contract
(`docs/decisions/M1-03B0_AGENT_INTENT_V1_DECISIONS.md`); it does not define a
second, competing schema.

## 2. Fields

| Field | Type | Rule |
|---|---|---|
| `contract_version` | string | exactly `"1"` (the number `1` is rejected) |
| `intent_id` | string | non-empty, non-blank, length ≤ 128 |
| `action` | string | exactly `"parking.move"` |
| `target` | object | exactly `x`, `y`, `heading` |
| `target.x`, `target.y` | finite JSON number | metres |
| `target.heading` | finite JSON number | radians, counter-clockwise positive; normalized to `[-π, π)` by the authoritative API |

`confidence`, `metadata` or any other field is **not** part of this contract;
an unknown field is rejected.

## 3. Parse and validation flow

`parse_model_output(raw_text)`:

1. **Parse layer** — decode `raw_text` as JSON, rejecting every non-standard
   form (see §4). The top level must be a JSON object.
2. **Shape layer** — the top-level field set must be exactly
   `{contract_version, intent_id, action, target}`.
3. **Validator layer** — the object is handed **unchanged** to
   `AgentIntent.from_payload(...)`, the single authoritative v1 validator. All
   field types, values, `target` structure, finiteness, version, action and
   `intent_id` rules are enforced there.

The adapter adds no field, defaults nothing, repairs nothing, and guesses
nothing. It owns only the *outer* contract (steps 1–2); every semantic rule is
the authoritative validator's.

## 4. Rejection policy (fail-closed)

The adapter rejects rather than repairs or interprets:

- **Parse layer** (`ModelOutputParseError`): non-string input; empty or blank
  text; malformed or truncated JSON; trailing content, including a second JSON
  object; a duplicate object key (a repeated key would otherwise be silently
  resolved to the last value); a non-standard numeric constant
  (`NaN`/`Infinity`/`-Infinity`); a top-level value that is not an object.
- **Shape layer** (`ModelOutputShapeError`): a required top-level field is
  missing, or an unknown top-level field is present.
- **Validator layer** (`ModelOutputValidationError`): the authoritative
  validator rejected the contents (unknown/absent version, wrong action, bad
  `intent_id`, malformed `target`, wrong value types, booleans used as numbers,
  non-finite or overflowing numbers).

In particular, the adapter does **not**:

- accept Markdown code fences, prose prefixes/suffixes or other wrappers;
- choose one action from several candidates;
- fill in missing fields;
- read coordinates out of free-form natural language;
- pass unvalidated model JSON to a host.

Surrounding whitespace around a single JSON object is tolerated (`json`'s
standard behaviour); anything else around the object is a parse error.

A successful parse is **only** a validated intent value. It is not
authorization, not submission and not execution, and `intent_id` says nothing
about idempotency, deduplication or exactly-once semantics.

## 5. `intent_id` and `request_id`

`intent_id` is part of the model-output contract and is validated strictly. It
identifies one semantic intent. The IPC `request_id` is a separate identifier
owned by the request builder; the two are independent and are never conflated.
The adapter performs no IPC and never sees a `request_id`.

## 6. Limits of this phase

- No real model is called; no weights, inference code, vision input or GPU are
  involved. Tests use deterministic strings.
- Whether a real model can be prompted to emit this exact JSON — including
  `contract_version` and `intent_id` — must be verified against real inference
  before this format is considered validated. If a real model cannot reliably
  emit a field (for example `intent_id`), the contract must be revisited
  deliberately, not worked around by loosening the adapter.
- The adapter does not decide whether a parking action is physically feasible;
  that is out of scope (`vln.vlm`, planning, verification belong to later
  phases).
