# M1-VLN-REAL-MODEL-06A-RESULT

Task: let `ZDTaichu5.0-9B` actually receive parking-lot images plus a natural-language
instruction, and hand its output to the existing `parse_model_output()` →
`AgentIntent.from_payload()` chain.

Status: **IMPLEMENTED_AND_TESTED**, with the real-model *navigation* output recorded
as a **negative result** (see §6/§7). The integration is proven; the model's
navigation answer is not yet usable.

---

## 1. Implementation status

| Area | Result |
|---|---|
| Multimodal request (image + instruction in one request) | implemented, verified offline and on the wire |
| Reuse of the existing client, parser and contract | unchanged chain, no second contract introduced |
| Text-only behaviour | no regression (existing tests still pass) |
| Failure handling | fails closed on bad image, bad instruction, HTTP error, timeout, malformed response |
| Real inference | 2 scenes sent, image bytes proven on the wire, real responses recorded |
| Real *navigation* quality | **FAILS**: template-echo with degenerate `target {x:0,y:0,heading:0}` |
| Real *perception* | **WORKS**: content probe answered correctly per image (C / A) |

## 2. Files changed

| Path | Purpose |
|---|---|
| `src/vln/vlm/image_input.py` (new) | local image file → validated wire image part. Magic-byte MIME sniff (`detect_media_type`, :81), size cap (`MAX_IMAGE_BYTES`, :54), SHA-256, `data:` URI; `ImageInputError`/`UnsupportedImageFormatError` (:68, :77); `load_image_part` (:148) |
| `src/vln/vlm/server_client.py` | `build_image_messages()` (:181) and `ZDTaichuServerBackend.generate_image()` (:371). Reuses the same endpoint whitelist, optional-credential rule, no-redirect opener and one-attempt transport as the text path; module docstring updated for the image path |
| `src/vln/vlm/__init__.py` | exports for the new names |
| `tests/vln/test_image_input.py` (new) | 34 cases: content-based MIME, extension ignored, exact-byte round trip, no payload in evidence, missing/directory/URL/blank/non-path/empty/oversized/unreadable file, message order, blank instruction, non-`ImagePart` |
| `tests/vln/test_server_client.py` | +19 cases: image and instruction in one request, MIME + base64 decoded back to the file bytes, confirmed contract fields, endpoint/credential/redirect rules, parse chain (clean answer, `<think>` prefix, prose, empty), missing/unsupported image, blank instruction, HTTP error, timeout, malformed response, no credential leak, text path still refuses in-memory images |
| `tests/integration/test_taichu_image_smoke.py` (new) | skip-gated real rounds: contract round, visual-grounding probe, text-only control; captures wire-level evidence incl. base64-decoded-body SHA-256 |

`pyproject.toml`, dependencies, configs, service scripts, `Agent-Kernel/`: **untouched**.

## 3. The image entry point

```python
from vln.vlm import ZDTaichuServerBackend, load_image_part

backend = ZDTaichuServerBackend(max_new_tokens=256, temperature=0.0,
                                enable_thinking=False, timeout=180.0)
raw = backend.generate_image("images/<file>.png", "<instruction>")   # raw text, verbatim
intent = parse_model_output(raw)                                     # existing chain
```

Protocol, confirmed from `taichu_server/server.py` source (not inferred from the
endpoint name): `to_openai_messages` accepts `image_url` / `input_image` / `image`
parts, and `load_image` accepts a `data:` URI, an `http(s)://` URL, or a local path.
Of those, `data:` is used, so the *server* never fetches anything. Message shape:
`{"type":"image_url","image_url":{"url":"data:image/png;base64,..."}}` followed by
`{"type":"text", ...}`, with `text` always last so the instruction stays attached to
the image. `generate()` (text path) is byte-for-byte unchanged.

## 4. The four images

| Scene | File | Content (from the pixels) | Expected observation |
|---|---|---|---|
| IMG-01 | `17931c01d3fda4038c76944a334b3aef.png` | CARLA UE4 underground level; head-on single aisle; orange `C` column markers; blue 出口/EXIT sign and a raised metal gate on the left wall; blue circular straight-ahead sign; straight/cross floor arrow + right-turn arrow; dashed bay outlines both sides; hazard chevrons on column bases | no bay identifier legible; **no P07 marking**; the left gate reads closed |
| IMG-02 | `7328a8047ee41f088cceadaa7daa9b6d.png` | same garage; teal `A` markers; much wider bay field; straight/left/right floor arrow; wheel stops; hazard bar in the foreground | rotated bay IDs legible on the near-right row, `D65` among them (confirmed on a 3x crop); **no P07** |
| IMG-03 | `7ea84b439661950fcb5ec85d81011bfd.png` | navy `B` markers; widest view; long bay rows both sides; wheel stops throughout | `D0x`-range bay IDs partly legible on the right row (3.5x crop, partially occluded); **no P07** |
| IMG-04 | `9a6908511ef1211af2ae8483c103bb63.png` | orange `C` markers; wall-mounted EV charging boxes with cables, right wall; overhead 出口/EXIT + turn-arrow sign; straight/left and straight/right deck arrows; hazard bar | rotated bay ID reading `316` legible on the near-right deck (3x crop); **no P07** |

Hashes are recorded at run time by `ImagePart.safe_description()` (e.g. IMG-01
`da9f9293…420eba`, 1 501 020 bytes). Identifying letters were read from zoomed
crops, not from file names. **No image contains a `P07` marking**, which is what
makes the instruction in §6 an honest uncertainty test.

## 5. Tests (real output)

| Command | Result |
|---|---|
| `python -m pytest tests/vln/test_image_input.py tests/vln/test_server_client.py -q` | **99 passed** (34 new + 65, of which 19 new) |
| `python -m pytest tests/vln/test_image_input.py tests/vln/test_server_client.py tests/vln/test_model_output.py tests/vln/test_intent.py tests/vln/test_vlm_model_client.py tests/vln/test_zdtaichu_client.py tests/vln/test_zdtaichu_backend.py -q` | **297 passed** |
| `python -m pytest -q` (full suite) | **428 passed, 45 skipped** |
| `python -m pytest tests/integration/test_taichu_image_smoke.py -q` (gate unset) | **5 skipped** |

53 of the 428 are new (34 + 19); the other 375 are pre-existing and unchanged.
Interpreter: `/home/gaosong/anaconda3/bin/python` (3.13, pytest 8.3.4).
Unit tests use fakes only (`_OPENER.open` replaced, throwaway loopback doubles);
no unit test loads the model or needs a GPU.

## 6. Real inference — evidence

Service state at run time (read-only checks): `GET /health` → `200`,
`{"status":"ok","model":"ZDTaichu5.0-9B","device":"cuda:0"}`, PID 3910404,
uptime 4 h 31 m; the launcher assigns `API_KEY=` empty (`start.sh:17`), and
`taichu_server/server.py:134-135` skips authentication when it is empty. The
client posts to `127.0.0.1:8100` only and sent **no** `Authorization` header
(`authorization_header_present: false`). No service setting, listener, script or
key was changed, and no service was started/stopped/restarted.
**8 requests in total, exactly one POST per round.**

Wire proof (IMG-01, `VLN_ZDTAICHU_IMAGE_SMOKE=1 pytest tests/integration/test_taichu_image_smoke.py -s`):

```
body_bytes 2002198, body_sha256 8a8015b5…f44e
payload_keys ["enable_thinking","max_tokens","messages","stream","temperature"]
content_part_types ["image_url","text"]
image_data_uri_prefix "data:image/png;base64,"   image_base64_chars 2001360
image_decoded_bytes 1501020
image_decoded_sha256 da9f9293…420eba  ==  the file's SHA-256   -> true
```

The base64 payload was decoded back out of the recorded request body and hashed:
it equals the file on disk. That, not the file name, is the proof that the image
entered the request. The same held for IMG-02 (`209fb20d…4dabd7`, true).

Raw response and chain result, both scenes:

| | IMG-01 | IMG-02 |
|---|---|---|
| prompt / completion tokens | 1939 / 34 | 2451 / 34 |
| raw assistant text | `{"contract_version":"1","intent_id":"<字符串>","action":"parking.move","target":{"x":0,"y":0,"heading":0}}` | `{"contract_version":"1","intent_id":"P07","action":"parking.move","target":{"x":0,"y":0,"heading":0}}` |
| `parse_model_output` | **ok** → contract-valid object | **ok** → contract-valid object |
| `AgentIntent.from_payload` | **ok**, `equals_the_parsed_intent: true` | **ok**, `equals_the_parsed_intent: true` |
| target | `x=0, y=0, heading=0` | `x=0, y=0, heading=0` |

**This is a genuine model failure for the navigation task, not an integration
failure.** IMG-01 returned my own placeholder token `<字符串>` verbatim: the model
copied the JSON skeleton out of the instruction. Both scenes returned the
degenerate coordinate triple `(0, 0, 0)`, which is not a location in either image
and must not be treated as a target. The contract gate behaved correctly — it
accepted syntactically valid JSON and rejected nothing — which is exactly why the
semantic failure has to be reported here rather than caught by the validator.

Diagnostic (not part of the deliverables, 1 extra request): the same IMG-01 round
with `enable_thinking=True` returned content `""` — i.e. the model abstained
instead of fabricating a target. `parse_model_output("")` raises
`ModelOutputParseError` (fail closed, no intent). Thinking-enabled prompting is
therefore the more promising direction (§9).

## 7. Difference test

Two visually distinct frames (IMG-01 vs IMG-02: different section letter, aisle
width, gate, arrow set), **identical** instruction, one POST each.

| Probe | IMG-01 | IMG-02 | Verdict |
|---|---|---|---|
| Contract round (target request) | template echo, `(0,0,0)` | template echo, `(0,0,0)` | **does not reflect the image difference** |
| Grounding probe: “这张图中的立柱上重复出现了什么字母标识？” | `C` | `A` | **correct for both; reflects the difference** |
| Text-only control, same grounding question, no image | — | — | `A` |

Interpretation:

* The navigation output was **not** image-conditioned: two very different frames
  produced the same `(0,0,0)` target, so the difference test **fails** for the
  navigation task. Legitimate JSON was returned in both cases, which is precisely
  why "valid JSON" must not be read as "understood the image".
* Perception itself **does** work: the letter probe is answered correctly for both
  frames, and the imageless control answers `A` for a question whose correct answer
  for IMG-01 is `C`. The image is therefore what produced the correct `C`.
* A text-only control of the contract prompt returned `{}` (not the template), so
  the image does change the answer — but only into the same degenerate target.
* Consequence: the failures are in (a) instruction-following for the JSON answer and
  (b) any notion of metric coordinates. Neither is fixed by the client code.

## 8. Remaining issues

1. **Navigation output is unusable.** `(0,0,0)` must never reach `build_request`.
   Nothing in the 06A scope fixes this; it is a model/prompting problem.
2. **No uncertainty channel in the contract.** `AgentIntent` v1 has no field for
   "uncertain / target not visible", so an abstention can only be expressed as empty
   text (`LoopStopReason.MODEL_STOP`) — but with thinking enabled the model emits
   `""`, which is non-empty text and lands in `INVALID_OUTPUT`. The two outcomes are
   both fail-closed, but the distinction is invisible to the current contract. No
   contract change was made (out of scope).
3. **No metric frame.** The images carry no real-world coordinates, and no camera
   calibration or map exists, so any non-degenerate `x/y` from the model would still
   be unverifiable. `heading` likewise.
4. **`start.sh:16` holds a literal API key in a comment** (the pre-R5 recovery line).
   The active line 17 is empty, so the service is keyless today, but the key is
   sitting in plaintext in a file on disk together with a cron `@reboot` start. It was
   **not** touched, and its value is not reproduced anywhere in this repository. This
   is the owner's call to rotate/remove.
5. `taichu_server` still listens on `0.0.0.0:8100` (its own default) and is
   unauthenticated; the client side is loopback-only, but the endpoint is reachable
   beyond loopback from elsewhere on the network.
6. One frame's round is not repeatable evidence of behaviour: 8 requests total, one
   sample per prompt, greedy decoding (`temperature=0`).

## 9. Next steps (shortest path to the Kernel execution loop)

1. **Prompt/decoding work on the navigation answer** (owner decision, no code
   change in `src/vln`): try `enable_thinking=True` with an explicit "if the target
   is not visible, return nothing" rule, since that path abstains instead of
   emitting `(0,0,0)`; and ask for `intent_id` to be a fixed literal rather than a
   placeholder, to stop the `<字符串>` echo.
2. **Add a real uncertainty/abstention contract** (a decision for AgentIntent v1,
   e.g. an explicit no-target variant) so "cannot determine" is distinguishable from
   malformed output. Until then the loop's `MODEL_STOP` / `INVALID_OUTPUT` split is
   the only signal.
3. **Keep images out of the execution path** until a target can be tied to a
   verified frame or map: `(0,0,0)` is a valid intent to `build_request`, so a
   planner-side sanity check (or a contract-level rule) is needed before any real
   `parking.move` submission.
4. Only then run the Kernel loop end to end with a real image, with the same
   single-POST, no-service-change discipline used here.

## 10. Safety boundary (as executed)

* No Kernel capability, no `parking.move` submission, no Runtime start, no Host call,
  no real vehicle action.
* `Agent-Kernel/` not touched; the independent upstream was not modified or pushed.
* Nothing committed or pushed; no `git add .`/`-A`; no history rewrite.
* No dependency installed, no model or dataset downloaded.
* Service not started, stopped, restarted or reconfigured; listener, auth and startup
  scripts unchanged.
* No credential written to code, tests, logs or this record; the recorded request
  evidence contains no `Authorization` header and no base64 payload.
