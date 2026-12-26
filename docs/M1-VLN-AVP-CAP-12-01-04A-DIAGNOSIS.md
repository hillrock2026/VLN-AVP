# M1-VLN-AVP-CAP-12-01-04A — Target Verification Failure Diagnosis

Status: **READ-ONLY diagnosis complete.** No production code, tests, configuration
or evidence were modified. Only this report was added.

Diagnosis object: CAP-12-01-03 r3, `S4_w7_short_aisle`, session
`cap12-01-02-S4_w7_short_aisle-1793947957`.

---

## 1. Repository baseline and scope

| Item | Value |
|---|---|
| Repository | `/home/gaosong/workspace/Agentic_Program/VLN-AVP` |
| Branch | `cap-07b-06-final-parking` |
| HEAD | `74036d0c1fdbff5224d4ccabf538b5c47fffe0c7` |
| r3 evidence | `docs/evidence/vln-avp-cap-12-01-03/S4_w7_endpoint_execution_r3/` |

Relevant files already carried uncommitted changes before this diagnosis
(`scripts/carla_cap08c02_live_parking.py`, `scripts/carla_vln_navigate.py`,
`src/vln/carla/route_control.py`, `src/vln/vlm/server_client.py`, plus the
CAP-12-01-03 additions). No `git reset`, `git clean`, `git stash`, commit or
push was performed. The sibling Agent-Kernel clone and `pyproject.toml` were not
touched. CARLA and the Taichu service were not started, stopped or queried with
new vehicle control.

The report separates three pose sources explicitly:

* **selected/planned endpoint** — from `approach/approach_endpoint_plan.json`;
* **commanded target** — the `GoalSpec` / `parking.move` AgentIntent;
* **actual pose** — the real CARLA `final_state`.

Target Verification starts from the actual Approach stop:
`(-3.9847, -17.1479, yaw -91.2341°)`, speed `0.0`.

---

## 2. Raw evidence index

| Evidence | Path | Purpose |
|---|---|---|
| Final verification + attempts | `target_verification/result.json` | final `REJECTED`, per-attempt observations/requests |
| Attempt 1 metadata | `target_verification/attempt_01/verification.json` | attempt-level observations, requests, actions |
| View A record | `target_verification/attempt_01/attempt01_01_view_a.json` | prompt, model text, projection, hashes |
| View B record | `target_verification/attempt_01/attempt01_02_view_b.json` | projection, no model call |
| Attempt 2 metadata | `target_verification/attempt_02/verification.json` | attempt-level observations, requests, actions |
| View C record | `target_verification/attempt_02/attempt02_01_view_c.json` | projection, no model call |
| View D record | `target_verification/attempt_02/attempt02_02_view_d.json` | prompt, raw model text, parse, projection |
| Images | `attempt_01/*` and `attempt_02/*` PNGs | raw frames; overlays only where `all_in_frame=True` |
| Trace | `trace.jsonl` | HTTP/model spans, latency, token usage, context revisions |
| Bridge log | `planner_bridge_stderr.log` | planner-bridge model call count and latency |
| Session result | `result.json` | stage results, final verification object, session close |
| Binding | `target_binding/binding.json` | bay03 vacant; bay11 occupied; 2 accepted views |
| Scenario | `result.json.scenario_config` | `parked_obstacle_bay=bay11`, target bay03 |

`target_verification/verification.json` and
`target_verification/entry_authorization.json` at the attempt root are
**NOT_AVAILABLE**: the session returns before writing them when verification is
not `TARGET_CONFIRMED`. The per-attempt `verification.json`, the attempt
`result.json`, and `target_verification/result.json` contain the evidence.

No Taichu server-internal log, GPU telemetry or full HTTP response body was
saved. The planner bridge log and trace contain latency/usage/status, not the
server's internal reasoning.

---

## 3. Timeline of the r3 verification

| UTC | Event | Source |
|---|---|---|
| 06:54:17.902 | Approach completed at `(-3.9847,-17.1479,-91.2341°)` | `result.json` connection |
| 06:54:19.954 | attempt 1 / view_a capture request record | `attempt_01/verification.json` |
| 06:54:44.513 | view_a model returned; observation recorded | attempt 1 observations; trace |
| 06:54:46.015 | attempt 1 / view_b recorded; **no model call** | attempt 1 request record; trace |
| 06:54:46.x | attempt 1 verdict: `UNVERIFIED`, reason `model_request_failed:attempt01_02_view_b` | target_verification/result.json |
| 06:54:47.506 | attempt 2 / view_c recorded; **no model call** | attempt 2 request record |
| 06:54:49.243 | attempt 2 / view_d capture request record | attempt 2 request record |
| 06:55:52.176 | view_d model returned; observation recorded | attempt 2 observations; trace |
| 06:55:52.x | attempt 2 verdict: `REJECTED`, reason `target_occupied:attempt02_02_view_d` | target_verification/result.json |
| after 06:55:52 | session `SAFE_STOP`; Kernel context revision 7→8; session destroyed | `result.json`, trace |

Context revisions: view_a expected revision 5, updated to 6; view_b was never
requested (no revision); view_c was never requested; view_d expected revision 6,
updated to 7; the failed-stage context update moved 7→8. All four model calls
that did occur returned `session_state=READY`; the final close was
`DESTROYED`.

---

## 4. Per-view evidence table

| View | Attempt | Image available | Request status | HTTP status | Raw model output | Parsed occupancy | Decision / use | Failure reason |
|---|---|---|---|---|---|---|---|---|
| view_a | 1 | raw + overlay, `frame 31599513` | requested, `cap08c-verify-a1-o1-001` | 200 | `A: 空闲 / 边界: 清晰 / 遮挡: 无 / 证据: 充分 / Selected: A` | vacant | valid vacant observation; attempt 1 could not confirm because view_b was excluded | none (attempt-level `UNVERIFIED`) |
| view_b | 1 | raw only, `frame 31599538` | **not requested** | N/A | empty | unknown | excluded before model | `target_not_fully_visible`; final attempt reason incorrectly says `model_request_failed` |
| view_c | 2 | raw only, `frame 31599563` | **not requested** | N/A | empty | unknown | excluded before model | `target_not_fully_visible` |
| view_d | 2 | raw + overlay, `frame 31599588` | requested, `cap08c-verify-a2-o2-001` | 200 | `Decision: PROPOSE_REPLAN`<br>`A: 占用`<br>`边界: 清晰`<br>`遮挡: 无`<br>`证据: 充分`<br>`Selected: A` | occupied | decisive positive rejection | `target_occupied:attempt02_02_view_d` |

Key raw fields:

* view_a: HTTP 200, `http_roundtrip=24.499 s`, `prompt_tokens=1941`,
  `completion_tokens=461`, `finish_reason=stop`,
  `server_response_id=chatcmpl-6ee98c67617a403fa7315c5a`.
* view_d: HTTP 200, `http_roundtrip=62.851 s`, `prompt_tokens=2381`,
  `completion_tokens=1227`, `finish_reason=stop`,
  `server_response_id=chatcmpl-129df55398bf45e388cd4ad8`.
* view_b / view_c: no request span; no `request_id`, no `context_revision`, no
  `prompt`; `server_response_id=null`; `model_text=""`; `request_ok=false`;
  `parse_ok=false`. This is a **skip**, not a failed request.

The planner bridge log confirms exactly three model calls in the whole run:

```
request 1 (goal understanding) 56071.378 ms
request 2 (view_a)             24541.670 ms
request 3 (view_d)             62909.074 ms
```

No request exists for view_b or view_c. No HTTP 4xx/5xx, timeout, connection
error, empty successful response or parser exception was reported for view_a or
view_d.

---

## 5. Why view_b was not requested

### 5.1 Exact gate

`scripts/carla_cap08c01_session_parking.py::_capture_view` (lines ~250–369)
projects the bay floor polygon with `project_bay`. If
`projected.all_in_frame` is false, it returns the raw frame with
`overlay_image=None` and `reasons=["target_not_fully_visible"]` **before**
`annotate_candidates` or any model client call. `_run_verification_attempts`
(lines ~850–980) only enters the model branch when
`record["overlay_image"] is not None`; otherwise it appends
`target_not_fully_visible` again.

View_b projection (`attempt01_02_view_b.json`):

```json
"all_in_frame": false,
"visible_corners": 3,
"corners": [
  [1261.354, 398.314],
  [663.859, 272.052],
  [727.531, 264.934],
  [1280.741, 353.918]
]
```

The frame is 1280 px wide. The fourth corner is **0.741 px outside** the right
edge (`1280.741 > 1280`). The other three corners are inside. No pixel margin,
rounding tolerance or edge-clipping allowance exists; `project_bay` counts a
corner as visible only for `0.0 <= u < width`.

### 5.2 Historical comparison

The historical CAP-10A-01 S4 run used the same view_b camera offset
`[-5.0,-0.2,2.0]`, pitch `-20°`, yaw `-55°`, fov `110°`, at the old Approach
stop `(-3.8818,-17.1807,-89.0895°)`. Its saved projection was:

```json
"all_in_frame": true,
"visible_corners": 4,
"corners": [
  [1229.710, 392.529],
  [647.572, 272.890],
  [710.979, 265.358],
  [1244.291, 348.700]
]
```

The model was called and returned `A: 空闲` (vacant). The r3 endpoint pose is
`(-3.9847,-17.1479,-91.2341°)`: about `0.103 m` west, `0.033 m` north and
`2.145°` more negative in yaw than the historical stop. That change moves the
east bay corner from `1244.291` to `1280.741` px in the evidence. The
visibility gate therefore changed from pass to fail solely because of a
sub-pixel/one-pixel edge clip at the new endpoint pose.

**Conclusion:** view_b is an **application-level visibility skip**, not an
HTTP, model-service, timeout, response-format or parser failure. Confidence:
**CONFIRMED** for “no request / visibility gate”; **LIKELY** for “the new
endpoint pose + zero pixel margin caused the specific 0.741 px clip”.

Missing evidence: the exact floating-point camera/projection reproduction is
not stored in the evidence beyond the projection corners; there is no
per-corner clipping margin field and no retry of view_b at a slightly adjusted
camera pose.

---

## 6. Why view_c was not requested

View_c is a recovery view (`RECOVERY_VIEWS`), used only because attempt 1 was
not confirmed. Its camera is offset `[-4.5,-1.8,1.9]`, pitch `-15°`, yaw `-70°`,
fov `110°`. Its saved projection is:

```json
"all_in_frame": false,
"visible_corners": 2,
"corners": [
  [3384.067, 949.543],
  [810.517, 321.592],
  [891.072, 315.707],
  [2843.293, 670.359]
]
```

Two corners are far outside the 1280×720 frame. `_capture_view` returns
`overlay_image=None` and the model is not called. This is a **view-geometry /
camera-selection** failure, not an HTTP or model failure. The fixed recovery
camera is not adapted to the actual ego pose or the bay projection; it is
correctly excluded by the visibility gate.

**Conclusion:** **CONFIRMED** that view_c was skipped before the model because
its projected bay polygon is not fully visible. The view selection itself is a
P1 problem; the visibility gate did not misclassify a usable view here.

---

## 7. Why view_d was classified OCCUPIED

### 7.1 Request and parser

`view_d` passed the `all_in_frame` gate (`4/4` corners) and was sent to Taichu.
The model returned HTTP 200, `finish_reason=stop`, with the exact assistant
text:

```
Decision: PROPOSE_REPLAN
A: 占用
边界: 清晰
遮挡: 无
证据: 充分
Selected: A
```

`parse_session_decision` parsed all six fields successfully:
`occupancy=occupied`, `boundary_clear=true`, `occluded=false`,
`evidence_sufficient=true`, `selected=A`, `action=PROPOSE_REPLAN`.
`request_ok=true`, `parse_ok=true`, `identity_verified=true`.
This is **not** an UNKNOWN/UNCERTAIN-to-OCCUPIED mapping and not a parser
default. The model explicitly and confidently said the highlighted region is
occupied.

### 7.2 Image quality

Offline diagnostic on the saved PNGs with the production
`vln.nav.image_quality` functions (the verification path itself does not compute
quality metrics):

| Image / ROI | Mean luma | Std | p95 | Dynamic range | Valid px | Gradient | Quality gate |
|---|---:|---:|---:|---:|---:|---:|---|
| view_d raw, bay bbox | 60.27 | 54.49 | 177 | 174 | 0.813 | 4.39 | PASS |
| view_d overlay, bay bbox | 78.62 | 56.70 | 171 | 167 | 0.916 | 8.00 | PASS |
| view_a raw, bay bbox | 69.92 | 40.18 | 140 | 137 | 0.908 | 4.06 | PASS |

The frame is a dim underground garage but not near-black, overexposed, blurred
or lacking structure under the project's hard gates. Image quality is not the
cause of the OCCUPIED answer. (These metrics are an offline diagnostic; no
runtime quality gate currently runs in Target Verification.)

### 7.3 What the model actually saw

The model input is the **overlay**, not the raw frame:
`attempt02_02_view_d_overlay_31599588.png`. The overlay draws the bay03 floor
polygon in cyan with a filled tint and a badge `A`. The image contains:

* the black ego vehicle in the center foreground (the camera is mounted
  `-6.0 m` behind the ego, so the ego is directly between the camera and the
  bay);
* the gray vehicle parked in **bay11** on the left;
* the empty bay03 floor between/behind them.

The cyan polygon is drawn over both vehicles' rear/side bodies. Visual
inspection of the overlay shows the highlighted strip crossing the black ego
car and the gray bay11 car. The annotation does not clip the floor polygon
against the ego or the neighboring vehicle.

Offline projection of the exact evidence geometry (production `project_point`
and `convex_hull`, bay floor at `z=5.801`, view_d camera/fov from the record)
gives:

| Projected item | Coverage of projected bay03 floor polygon |
|---|---:|
| bay03 floor polygon area | `12,849.3 px²` |
| ego vehicle projected hull | **27.92%** of bay03 polygon |
| bay11 parked vehicle projected hull | **42.17%** of bay03 polygon |

The ego and bay11 vehicle are physically outside bay03, but their 3D bodies
project over the bay03 floor region from this elevated, behind-the-ego camera.
The overlay uses `project_bay` (floor polygon) and `annotate_candidates` →
`draw_polygon` (2D tint + lines); it does not use `project_bay_volume`, depth
testing, ego mask or spatial occlusion. The model therefore sees vehicles
inside the highlighted region and answers OCCUPIED. This is a consistent
reading of the **provided evidence**, not a random hallucination.

The model also reports `边界: 清晰` and `遮挡: 无`; it is not reporting an
occlusion or uncertainty. It considers the vehicles part of the target region.

### 7.4 Ground truth comparison (diagnostic only)

| Fact | Evidence |
|---|---|
| Scenario target | `target_bay=bay03`; `parked_obstacle_bay=bay11` (`scenario_config`) |
| Binding result | bay03 `vacant`, bay11 `occupied`; 2 accepted views; `VACANT_SUFFICIENT` |
| Ego pose at verification | `(-3.9847, -17.1479, -91.2341°)` |
| Ego front bumper | ~`y=-19.650 m`, about `0.240 m` north of bay03 near edge `y=-19.89 m` |
| Bay03 polygon | `[(-4,-19.89),(-14.4,-19.89),(-14.4,-22.39),(-4,-22.39)]` |
| Bay11 parked vehicle | spawned at bay11 centre `(-9.5,-16.14)`, yaw `180°` |
| Bay03 actual occupancy | **vacant** |

Ground truth is used only for diagnosis; it is not injected into the runtime
verification path. The gray car in view_d is the bay11 parked obstacle; the
black car is the ego. Neither is inside bay03. The model's OCCUPIED answer is
therefore a **false positive induced by the overlay/viewpoint**, not evidence
that bay03 is occupied.

**View_d classification: `LIKELY_FALSE_POSITIVE`.** Confidence:
**CONFIRMED** that the parser/mapping is correct and the image is of usable
quality; **LIKELY** that the model followed the misleading annotation
(confirmed by geometric projection and visual inspection); the exact internal
model reasoning is **NOT_AVAILABLE** because the response body/reasoning
content was not persisted.

---

## 8. Ground truth vs model: causal chain

1. The new Entry-feasible endpoint is ~`0.10 m` west and `2.15°` more
   southbound than the historical S4 stop.
2. That pose change moved the east bay corner of view_b from
   `u=1244.291 px` to `u=1280.741 px`. The strict `all_in_frame` gate has no
   margin, so view_b was skipped.
3. Attempt 1 therefore had only one valid view (view_a, vacant) and one
   skipped view; the two-view confirmation failed as `UNVERIFIED`.
4. The fixed recovery views were used. view_c is badly framed from this pose
   (`2/4` corners, two far outside) and was skipped.
5. The only remaining view was view_d, whose camera is directly behind the ego
   and whose overlay draws the bay03 floor polygon over the ego and the bay11
   car. The model answered OCCUPIED.
6. `verify_target` treats any `occupancy=occupied` observation as decisive
   before checking the validity/quality gate, so attempt 2 was `REJECTED` with
   `target_occupied:attempt02_02_view_d`.
7. The session stopped before Alignment/Entry. The endpoint execution itself
   (Approach PASS, Entry feasibility 40.121°) was not the cause.

---

## 9. Current evidence aggregation: correctness and gaps

### 9.1 What is correct

* Every captured view is stored separately with its own image path/hash,
  camera pose, frame id, view signature, prompt, model text and parse result.
* `request_ok=false`/`parse_ok=false` observations have occupancy `unknown`;
  they are not converted to VACANT or OCCUPIED.
* A confirmed occupied observation is not overwritten by a later vacant
  observation; `verify_target` checks occupied before the final VACANT loop.
* The two-attempt limit is bounded (`MAX_VERIFICATION_ATTEMPTS=2`); there is no
  unbounded retry.
* Duplicate image hashes and duplicate view signatures are rejected.
* The final session outcome is `SAFE_STOP`; no Alignment/Entry motion follows a
  rejected verification.

### 9.2 Concrete gaps

1. **Skip vs request failure is conflated.** `request_ok` is used for both
   “request attempted and failed” and “no request because the view was
   excluded”. The per-view records for view_b/c have no request id, no prompt,
   no HTTP status and no model text, yet `verify_target` reports
   `model_request_failed:attempt01_02_view_b`. The actual reason
   `target_not_fully_visible` exists in the observation but is lost from the
   attempt-level final reason.
2. **No explicit `model_called` / `request_attempted` flag on skipped views.**
   The view_b/c JSON has no `model_called` field (view_a/view_d have it), so a
   reader cannot tell skip from failure without reading the request list/trace.
3. **Positive rejection precedes validity/quality checks.**
   `verify_target` lines ~597–628 reject on any `occupancy=="occupied"` before
   checking `request_ok`, `parse_ok`, `identity_verified`, `boundary_clear`,
   `occluded`, `evidence_sufficient` or any image-quality/visibility metric. In
   this run view_d passes all current flags, so the rejection is internally
   consistent; however, an occupied answer from an invalid/quality-failed view
   would also be decisive.
4. **No image-quality or occlusion gate in verification.**
   The observation schema has no image-quality status, no projected-total /
   visible coverage, and no `assess_local_occlusion` result. Binding has the
   CAP-10B unified evidence/occlusion path; Target Verification does not.
5. **The annotation is not occlusion-aware.** `project_bay` uses the floor
   polygon; `annotate_candidates` draws it with `fill_alpha=36` and 2D lines.
   `project_bay_volume` exists but is not used. The ego and bay11 vehicle are
   drawn under/through the cyan target outline.
6. **Fixed recovery views are not selected from the actual pose/geometry.**
   `RECOVERY_VIEWS` is a constant set. view_c is badly framed and view_d is
   self-occluded from the new endpoint pose; neither is rejected before capture
   based on target coverage/occlusion.
7. **`identity_verified` does not require the model's selected label.** It
   checks `request_ok`, `parse_ok`, projected entity identity and
   `all_in_frame`, but not `decision.selected == "A"`. view_d selected A, so
   this did not affect r3; it is still an evidence-correctness gap.
8. **Skipped views are counted as observations.** `len(obs) >= 2` is satisfied
   by one valid and one skipped view; the reasons then say
   `model_request_failed` instead of “one usable view / insufficient valid
   views”.
9. **Final result/context loses the full conflict history.**
   `TargetVerificationResult` carries only the final attempt’s observation ids/
   hashes and `target_occupied`; view_a’s vacant observation and the view_b/c
   exclusion reasons are not in the final object or Kernel Context. The
   per-attempt artifacts preserve them, but the Session Context summary does
   not.
10. **Skipped views are marked `occluded=false`.** A view that is not fully
    visible is not the same as “no occlusion”; the boolean semantics conflate
    visibility with occlusion. The separate `reasons` field is correct, but the
    booleans are not.
11. **Minor evidence duplication.** `target_not_fully_visible` appears twice in
    view_b/c reasons (once from `_capture_view`, once appended by
    `_run_verification_attempts`).

### 9.3 Conflict/retry behavior

* No last-write-wins: VACANT cannot overwrite a confirmed OCCUPIED; the positive
  occupied check is decisive.
* Attempt 1’s valid VACANT observation is not reused to override attempt 2’s
  OCCUPIED; each attempt is evaluated separately and the final result is the
  rejected attempt 2. This is conservative.
* The retry is bounded to two attempts. It is not adapted to the actual skip
  cause: it does not re-capture view_b with a 1-px margin or a slightly adjusted
  camera; it switches to fixed recovery views.
* `view_d`’s `session_action=PROPOSE_REPLAN` is stored in `actions`, but
  `verify_target` does not consume it; the final rejection is driven by the
  parsed occupancy, not the action.

---

## 10. Root causes and confidence

| Issue | Root cause | Confidence | Required fix | Priority |
|---|---|---|---|---|
| view_b skipped | `project_bay.all_in_frame=false`; only `0.741 px` of the east corner outside the 1280 px frame; no edge margin | **CONFIRMED** skip; **LIKELY** endpoint-pose/margin cause | bounded edge margin or re-capture | P0 |
| view_c skipped | fixed recovery camera badly frames the bay at this pose (`2/4` corners, far outside) | **CONFIRMED** | visibility-aware recovery view selection | P1 |
| view_d OCCUPIED | overlay floor polygon is drawn over the ego and bay11 car; camera behind ego; no occlusion clipping / coverage gate; model sees cars in the highlighted region | **LIKELY_FALSE_POSITIVE** (ground truth + projection + image); exact model reasoning `NOT_AVAILABLE` | occlusion-aware overlay/ROI + view selection | P0/P1 |
| final reason `model_request_failed` | `request_ok=false` conflates visibility skip with request failure | **CONFIRMED** | explicit `request_attempted`/`model_called`/`skip_reason` | P0 |
| occupied decisive before validity | `verify_target` positive loop ignores observation validity/quality | **CONFIRMED** code behavior; not the direct r3 cause because view_d flags are true | require credible observation; record conflict | P1 |
| context loses view_a/exclusions | final `TargetVerificationResult` only carries the rejected attempt | **CONFIRMED** | compact per-view conflict summary in result/context | P1 |
| identity check gap | `identity_verified` ignores `decision.selected` | **CONFIRMED** code gap; no impact in r3 (selected A) | include selected label | P1 |
| recovery view selection | fixed `RECOVERY_VIEWS`, no self-occlusion/coverage check | **CONFIRMED** | geometry-aware selection or re-observation | P1 |

---

## 11. Minimal CAP-12-01-04B fix set

### P0 — request/visibility observability

1. Add explicit fields to every verification view record:
   `request_attempted`, `model_called`, `skip_reason`, `http_status`,
   `error_type`, `error_message`, `response_id`, `assistant_text`,
   `usage`, `finish_reason`. A skipped view must be `model_called=false`,
   `request_attempted=false`, `skip_reason=target_not_fully_visible`, and must
   not set `request_ok=false` as if a request failed.
2. Change `verify_target` reason construction: distinguish
   `view_not_fully_visible:<id>` / `insufficient_valid_views` from
   `model_request_failed:<id>`. Never report a visibility skip as a model
   request failure.
3. Persist the raw assistant content and server response metadata for every
   actual model call. The current per-view view_d record has `model_text` and
   `server_response_id`, but `model_response=null`; the full body/reasoning is
   not saved. At minimum save assistant text, finish reason, usage and a
   response-body hash; save the body/reasoning when size permits.

### P0/P1 — restore a usable default view

4. Give `all_in_frame` a documented, bounded pixel edge margin (for example
   `1–2 px`) or accept a 4-corner projection with a recorded clipping margin.
   A `0.741 px` clip must not silently discard a visually valid view. Keep
   view_c rejected because its corners are hundreds of pixels outside; record
   `edge_clip_px` per corner and the decision.
5. If a view is still skipped, perform a bounded re-capture/re-observation of
   that same view with a small camera offset/yaw adjustment before switching to
   recovery views. Keep every attempt and never treat the retry as a new task
   or Session.

### P0/P1 — make the highlighted region trustworthy

6. Make the verification ROI/overlay occlusion-aware:
   * use `project_bay_volume` or a floor polygon clipped against the projected
     ego/neighbor vehicle silhouettes; or
   * reject a view when the projected ego/neighbor bodies cover more than a
     defined fraction of the bay polygon (r3 view_d: ego 27.9%, bay11 vehicle
     42.2%); or
   * choose a camera pose where the ego is not between the camera and the bay.
7. Do not draw the target polygon over vehicles that are outside the target
   bay. If the outline must be drawn, mask the occluded portions and label the
   target region as the unoccluded floor area.

### P1 — evidence acceptance and aggregation

8. Add image quality, target visibility and spatial occlusion metrics to
   `VerificationObservation`; gate both VACANT and OCCUPIED on them. The
   binding path already has CAP-10B evidence; Target Verification should not
   use a weaker standard.
9. Gate the decisive `occupied` rejection on a credible-observation predicate:
   `request_ok`, `parse_ok`, `identity_verified`, `boundary_clear`,
   `not occluded`, `evidence_sufficient`, plus image-quality/visibility/
   occlusion pass. If the observation is not credible, record a conflict or
   UNKNOWN, not a decisive rejection.
10. Include the model’s `selected` label in `identity_verified`; keep target
    identity, visibility, image quality, occupancy classification and evidence
    acceptance as separate fields.
11. Preserve a compact per-view conflict summary in
    `TargetVerificationResult` and the Kernel Context:
    view, frame, image hash, occupancy, exclusion reason, request/model status,
    quality/visibility status. Do not overwrite attempt 1’s vacant evidence
    with attempt 2’s rejected result in the context.
12. Record `occluded=unknown`/`not_visible` for skipped views rather than
    `false`.
13. Keep the bounded two-attempt policy; do not loosen the two-view rule or
    ignore view_d. A conflict or insufficient evidence remains SAFE_STOP.

### P2 — session behavior

14. Keep the same Agent-Kernel Session and the existing Endpoint Execution;
    proceed to Alignment only after two credible, independent VACANT views.
    This diagnosis does not require any change to CAP-12-01-03’s approach or
    Kernel authorization path.

---

## 12. Not confirmed / missing evidence

* **Full HTTP response body and model reasoning content**: not saved per
  view. `attempt02_02_view_d.json` has `model_text` but
  `model_response=null`; trace has `response_bytes=5172`, usage and finish
  reason, not the body. The exact internal reason the model chose OCCUPIED is
  **UNKNOWN / NOT_AVAILABLE**.
* **Taichu server-internal logs, GPU/CUDA state, server queue depth**: not
  available. The service process was alive; view_a/view_d returned HTTP 200;
  no server error was observed. Do not interpret this as proof of no internal
  error.
* **HTTP status for view_b/view_c**: **NOT_APPLICABLE**; no request was made.
* **Runtime image-quality metrics**: not produced by Target Verification. The
  metrics in §7.2 are an offline diagnostic using the saved PNGs.
* **Exact parked bay11 actor transform**: not stored as a world pose in the
  verification evidence. The scenario declares `parked_obstacle_bay=bay11`; the
  binder spawns at bay11 centre `(-9.5,-16.14)`; the binding/image evidence
  identifies the gray vehicle as bay11. Treat the gray-car identity as
  **LIKELY** rather than independently measured in this run.
* **Exact floating-point projection cause of the 0.741 px clip**: the saved
  corner value is confirmed; the precise camera/projection rounding chain is
  not separately logged.
* **Kernel Context full attempt history**: the final context holds the rejected
  attempt’s result only; the per-attempt details are in `result.json` and the
  attempt artifacts.

---

## 13. Final conclusion table

| Issue | Root Cause | Confidence | Required Fix | Priority |
|---|---|---|---|---|
| view_b “request failure” | Not a request: `_capture_view` skipped it because one bay corner was 0.741 px outside the 1280 px frame; endpoint pose moved the corner vs historical | CONFIRMED skip; LIKELY pose/margin cause | bounded edge margin or re-capture; explicit skip status | P0 |
| view_c “request failure” | Not a request: fixed recovery camera framed the bay badly (`2/4` corners far outside) | CONFIRMED | visibility-aware recovery view selection | P1 |
| view_d OCCUPIED | Model input overlay draws the bay03 floor polygon over the ego and bay11 car; camera behind ego; no occlusion/coverage clipping; model consistently saw cars in the highlighted region | LIKELY_FALSE_POSITIVE (ground truth + geometry + image); reasoning body NOT_AVAILABLE | occlusion-aware ROI/overlay and view selection; coverage gate | P0/P1 |
| final reason `model_request_failed` | `request_ok=false` is reused for visibility skips | CONFIRMED | separate `request_attempted`/`skip_reason`; fix `verify_target` reasons | P0 |
| any-occupied rejection before validity | `verify_target` positive loop precedes validity/quality gates | CONFIRMED behavior; not direct r3 cause (view_d flags true) | credible-observation predicate; conflict state | P1 |
| evidence/context loss | final result carries only the rejected attempt; view_a vacant and view_b/c exclusions absent from context | CONFIRMED | per-view conflict summary in result/context | P1 |
| identity gap | `identity_verified` does not require `decision.selected=="A"` | CONFIRMED code gap; no effect in r3 | include selected label | P1 |

No production code, test, configuration or evidence file was changed by this
diagnosis.
