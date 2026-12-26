# M1-VLN-AVP-CAP-08C-02-DEMO — Real Autonomous Valet Parking Demo

Date: 2026-10-31
Scope: one fresh Agent-Kernel Session, real ZDTaichu5.0-9B, real CARLA
0.10.0, all nine stages, and an independent demo camera recording.

## 1. Verdict

| Dimension | Result |
|---|---|
| `PARKING_EXECUTION` | **PASS** |
| `VIDEO_RECORDING` | **PASS** |
| `VIDEO_PLAYBACK` | **PASS** |
| `DEMO_DELIVERY` | **PASS** |

The recorded task is a genuine autonomous parking run by Taichu + Agent-Kernel
+ VLN-AVP + CARLA, not a replay and not a second-run montage. The video is one
continuous recording of this Session; intro/outro cards are generated from the
same run's real text and result.

## 2. Session and run

| Item | Value |
|---|---|
| Session ID | `cap08c-02-demo-s1-081618` |
| Task | `将车辆停入左侧靠近出口的空闲车位` |
| Map | `Carla/Maps/UndergroundCarPark` |
| Start | graph node `w6`, bay11 occupied by a real parked vehicle |
| Target | bay03 / park_slot |
| Context revision | `1 → 23`, turn `1 → 23` |
| Workflows | 10, all `COMPLETED` |
| Session close | `DESTROYED` |
| Collisions | 0 |
| Cleanup | `leftover_vln_actors=0` |

All nine stages completed in this Session:

`GOAL_UNDERSTANDING → TARGET_BINDING → APPROACH → TARGET_VERIFICATION →
ALIGNMENT → ENTRY → POSE_REFINEMENT → FINAL_VERIFICATION → COMPLETION`.

## 3. Real Taichu calls

| Stage | Server response id | Raw output / result |
|---|---|---|
| Goal Understanding | `chatcmpl-b513113ac6be49dba5b2f6b0` | `Task: AUTONOMOUS_VALET_PARKING / Constraints: ... / Decision: START_TASK` |
| Target Binding | (existing `generate_image` path; no response id) | `A: 占用 / B: 空闲 / Selected: B` → bay03 |
| Approach round 1 | `chatcmpl-e322db01af4644a6862a67fc` | B1 / RIGHT / LEFT |
| Approach round 2 | `chatcmpl-35635a1615b9481ab0f95615` | B1 / RIGHT / RIGHT |
| Target Verification A | `chatcmpl-58fe5f61913d4b52955b3c12` | `TARGET_CONFIRMED` observation |
| Target Verification B | `chatcmpl-867795c381fa4b57a9c4c297` | `TARGET_CONFIRMED` observation |

The binding used a bounded real multi-view retry. In this run attempt 1
(`v1`, offset `(2.4, 0, 1.6)`, pitch `-20°`, yaw `-55°`, FOV `110°`) correctly
reported A occupied and B vacant, and bound bay03. All binding attempts,
prompts, overlays and raw model text are preserved under
`run/target_binding/` and `session_evidence/taichu_calls.json`.

## 4. Nine-stage real execution

| Stage | Result |
|---|---|
| GOAL_UNDERSTANDING | real Taichu, `START_TASK` |
| TARGET_BINDING | real image + Taichu, bay03/park_slot |
| APPROACH | 2 real model rounds, 2 Kernel executions, 7.420 m |
| TARGET_VERIFICATION | 2 real views, `TARGET_CONFIRMED` |
| ALIGNMENT | 2 real Kernel executions, `ALIGNMENT_COMPLETED` |
| ENTRY | 4 real Kernel executions, `ENTRY_COMPLETED` |
| POSE_REFINEMENT | 2 real Kernel executions, `PARKING_POSE_READY` |
| FINAL_VERIFICATION | 30/30 checks, `FINAL_PARKING_VERIFIED` |
| COMPLETION | `PARKING_COMPLETED` |

Kernel authorization: **10** single-use `parking.move` transactions, all
`authorized=true`, `handler_finished=true`, `status=completed`:

```text
2 approach + 2 alignment + 4 Entry + 2 refinement
```

## 5. Final parking result

- Final pose: `x=-9.4817`, `y=-21.1965`, `yaw=-177.8432°`,
  `speed=0.000 m/s`.
- Distance to bay centre `0.0594 m`; heading error `2.1568°`;
  lateral error `0.0565 m`; longitudinal error `-0.0183 m`.
- Boundary clearance `0.160 m`; obstacle clearance `0.963 m`.
- All three footprints inside bay03.
- FinalParkingVerifier: `FINAL_PARKING_VERIFIED`, 30/30 checks true,
  reasons `[]`.
- ParkingCompletionGate: `PARKING_COMPLETED`, `parking_completed=true`,
  failed checks `[]`, reasons `[]`.
- Gate decision id:
  `f0c82e7e19504d8ac88fc872ffdba6a84a97e52b0f2c2d838db2de4333e98511`.
- Final vehicle actor `804`; parked bay11 actor `805` destroyed during cleanup.

## 6. Video

| Parameter | Value |
|---|---|
| Path | `docs/evidence/vln-avp-cap-08c-02-demo/parking_demo.mp4` |
| Resolution | 854 × 480 |
| Codec | H.264 (`libx264`) |
| Pixel format | `yuv420p` |
| Frame rate | 20 fps |
| Duration | 179.1 s |
| Encoded frames | 3582 |
| SHA-256 | `5f74203339f608ad49ff4bdfaa6bd0d8917e1d0612a24afd4e1d084359cf9960` |
| Size | 9,552,431 bytes |

Recording:

- Independent camera `vln_demo_cam`, 854×480, FOV 90°, offset `(-6, 0, 2.0)`,
  pitch `-15°`, yaw `0°`; attached to the ego and independent of the Taichu
  observation camera.
- Frames received `3423`, written `3402`, **dropped 21 (0.6%)**; queue
  capacity 120; no writer errors.
- Real recording duration `420.258 s`; actual sensor frames were produced at
  roughly 8 fps because model inference blocks the synchronous loop, so the
  20 fps encoded video plays the captured frame sequence faster than wall
  clock. The stage timeline stores both real seconds and video seconds; the
  video does not alter motion direction, order or results.
- Encoder static-skip: 0 frames skipped in this run (scene changes exceeded the
  conservative threshold). The full captured sequence is present.
- The video begins with a 4 s intro card from the real task text and ends with
  a 5 s success card generated only because the real gate returned
  `PARKING_COMPLETED`.

## 7. Stage timeline

Real and video start times are stored in
`docs/evidence/vln-avp-cap-08c-02-demo/stage_timeline.json`:

| Stage | Real start | Real end | Video start |
|---|---:|---:|---:|
| GOAL_UNDERSTANDING | 0.014 s | 42.341 s | 4.00 s |
| TARGET_BINDING | 42.341 s | 89.317 s | 5.25 s |
| APPROACH | 89.317 s | 252.746 s | 6.50 s |
| TARGET_VERIFICATION | 252.746 s | 314.163 s | 16.65 s |
| ALIGNMENT | 314.163 s | 333.402 s | 19.45 s |
| ENTRY | 333.402 s | 383.881 s | 47.10 s |
| POSE_REFINEMENT | 383.881 s | 418.020 s | 119.45 s |
| FINAL_VERIFICATION | 418.020 s | 418.377 s | 168.45 s |
| COMPLETED | 418.377 s | 420.258 s | 168.80 s |

The stage order in the video is the same as the Session Context history.

## 8. Screenshots and samples

- `screenshots/00_intro_card.png` — real task text and Session ID.
- `screenshots/00_GOAL_UNDERSTANDING.png` … `08_COMPLETED.png` — nine real
  stage frames with HUD.
- `screenshots/09_success_card.png` — real 30/30, final metrics, gate id.
- `camera_frames/` — 170 sampled PNG frames (one per encoded second).
- `session_evidence/` — run result, goal/binding/approach/verification/
  alignment/Entry/refinement/final/gate evidence, Taichu calls, stage revisions.
- `carla_state/` — final state, Entry/refinement evidence, collision and
  cleanup records.
- `logs/` — demo runner, planner bridge, Kernel host and encoder logs.

## 9. Recording safety and independence

- The demo camera is a separate sensor and is never used by Taichu.
- The recording writer thread only writes raw frames to an independent encoder
  process; it never calls vehicle control or changes CARLA settings.
- The existing synchronous mode and `fixed_delta_seconds` are unchanged.
- The bounded queue makes video pressure visible as dropped frames; it does
  not affect the safety-stop path.
- No vehicle control parameters, validators or thresholds were changed for the
  video.

## 10. Failed demo attempt preserved

`docs/evidence/vln-avp-cap-08c-02-demo-attempt1-binding-model-error/` is the
first demo attempt: the real binding model incorrectly read the visibly
occupied A region as vacant, so the run stopped safely at `TARGET_BINDING`
before any vehicle motion. Its video, Session result and failure metadata are
preserved. `PARKING_EXECUTION` and `DEMO_DELIVERY` are FAILED there; the video
recording itself was valid. No failure footage was spliced into the successful
demo.

The successful run uses the same real binding algorithm with a bounded
multi-view re-observation policy; attempt 1 was correct in that run.

## 11. Known limitations

1. Video duration is `179.1 s`, above the 60–120 s target, because the real
   run was not truncated. The actual sensor frame cadence was lower than
   20 fps due to model inference blocking the synchronous loop; encoding at
   20 fps therefore plays the captured sequence faster than wall clock.
2. 21 frames (0.6%) were dropped by the bounded recorder queue; no motion
   direction or stage was altered.
3. The binding path records raw prompt/image/model text but not an HTTP
   response id; planning and verification calls do record response ids.
4. Goal Understanding, binding, approach and target verification use real
   Taichu. Alignment, Entry, Refinement and Final Verification are the
   existing deterministic domain skills.
5. FinalParkingVerifier limitations remain: discrete stability samples,
   sparse live obstacle probe, monocular RGB, single executor, CARLA only.
6. One demo run; not a production safety certification. The video is
   presentation evidence; the Session and CARLA evidence remain the success
   authority.

## 12. Git state

- Branch: `cap-07b-06-final-parking`
- HEAD: `8bf61b1f0aaf851294b542ce72a2114c967de623`
- No commit, push, reset, clean or stash.
- Sibling Agent-Kernel clone unchanged.
- Added demo-only files:
  `scripts/carla_demo_recorder.py`, `scripts/carla_demo_encoder.py`,
  `scripts/carla_cap08c02_demo.py`; demo hooks in
  `scripts/carla_cap08c02_live_parking.py`; bounded real binding retry in the
  same live driver. No parking skill, validator, controller or threshold was
  changed.
