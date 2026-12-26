# LEARN-01 — Adjacent Parking Occupancy Dataset

First version of the VLN-AVP learning data pipeline. It converts existing
CARLA parking evidence into traceable JSONL samples for **adjacent parking
occupancy understanding** with ZDTaichu5.0-9B.

It never starts CARLA, never calls the model, and never uses a model answer as
ground truth.

## Commands

```bash
# build (writes the dataset below)
python scripts/learn01_occupancy_dataset.py build \
  --evidence-root docs/evidence \
  --output docs/learning/learn-01-occupancy-v1

# validate every JSONL row against the versioned schema
python scripts/learn01_occupancy_dataset.py validate \
  --dataset docs/learning/learn-01-occupancy-v1

# quick summary
python scripts/learn01_occupancy_dataset.py stats \
  --dataset docs/learning/learn-01-occupancy-v1
```

Equivalent module form: `PYTHONPATH=src python -m vln.learning ...`.
`--episode <dir-name-or-session-id>` restricts the build to selected episodes.

Outputs: `occupancy_samples.jsonl`, `stats.json`, `splits.json`,
`excluded.jsonl`, `manifest.json`.

## Source adapters

Only layouts that actually exist in `docs/evidence` are supported:

| Adapter | Evidence file | Model input |
|---|---|---|
| `binding_candidate_set` | `target_binding/round_*.json` with `projected` list and `candidate_quality` | projected-bay polygon overlay |
| `single_target_observation` | `target_binding/recovery_*_volume.json` (`target_bay_id` present) | projected-bay volume overlay |
| `target_verification` | `target_verification/attempt_*/*.json` except aggregates | critical-visible-hull overlay |

Aggregates (`binding.json`, `binding_round.json`, `binding_attempts.json`,
`verification.json`, …) are skipped because they duplicate round records.
Missing fields stay `null`; unknown image paths are excluded and counted.

## Sample schema (v1)

`schema_version = "vln.learn.adjacent_parking_occupancy.sample.v1"`

* `provenance` — episode/scenario, source record path, source frame ids and
  timestamps, image role/path/sha256 (model input, raw, overlay, diagnostic),
  prompt and response source, model name/version, scene config hash.
* `observation` — camera world pose and intrinsics, ego pose, target bay id,
  ground polygon, projected polygon, neighbouring bay ids, measured actor ids,
  production occlusion metadata, and an assessment of the region the model
  actually saw (`model_input_region.status = MATCHED | MISMATCHED | UNKNOWN`).
* `model_prediction` — historical model answer only: target identity,
  occupancy, evidence-validity answer, raw text, parsed payload.
* `carla_ground_truth` — labels from recorded CARLA actor cuboids at the same
  frame: occupancy, obstacle relation, actor cuboids/footprints, target
  polygon, footprint intersections, frame/timestamp, confidence, provenance.
* `targets[]` — per-candidate view: role (`REQUESTED_TARGET` /
  `ADJACENT_CANDIDATE`), label, compact GT, model answer, visibility gate.
* `learning` — task type/variant, supervision status, annotation status,
  train eligibility, exclusion reasons, split group/split, auxiliary
  production labels (`VALID_VACANT`, `INVALID`, … preserved verbatim), and the
  CARLA-GT-derived SFT target.

`predicted_occupancy`, `gt_occupancy` and `evidence_validity` are separate
fields and are never merged.

## Ground-truth rule

The GT annotator only labels a bay when all links exist and agree:

1. same-frame association: `frame_id` must match `camera.image_frame` (when
   both exist);
2. the recorded bay projection must be reproducible from the recorded camera
   pose, FOV, image size and the versioned bay polygon (≤ 1 px error);
3. the production actor scan must be present and `occluder_unknown == false`;
4. recorded actor cuboids are reconstructed as oriented footprints. A parked
   experiment vehicle whose orientation was not serialized is reconstructed
   axis-aligned only if that reconstruction reproduces the recorded
   footprint/bay ratio (tolerance 0.005); otherwise the label is UNKNOWN;
5. excluding the ego, `ratio >= 0.10` (the production
   `_MIN_OCCUPIED_INTRUSION_RATIO`) → `OCCUPIED`; `ratio == 0` → `VACANT`;
   `0 < ratio < 0.10` → `UNKNOWN`;
6. any ego overlap, missing scan, mismatched ratio or unreproducible geometry
   forces `UNKNOWN` with a reason code.

`OCCUPIED`/`VACANT` labels carry `gt_label_confidence = HIGH` only when the
reconstruction matches the production ratio; `MEDIUM` when only a complete
scan supports the label.

## Eligibility

* `OCCUPANCY_SFT` — clean polygon overlay, prompt + historical response,
  verified image hash, all labelled candidates labelled, target bound, and
  every candidate used in the answer passes the visibility gate (complete
  frame, PASS image quality; VACANT candidates additionally need measured
  critical occlusion < 0.10). The SFT target is rebuilt from CARLA GT, not
  copied from the historical answer.
* `EVIDENCE_VALIDITY` — production evidence status exists but the overlay
  region cannot be trusted for occupancy SFT.
* `ANALYSIS_ONLY` — retained, never deleted: unknown GT, unbound target,
  occluded views, missing model calls.
* `EXCLUDED` — verified image hash mismatch.

## Splits

Groups are whole **scenario geometry families** (`scenario_id + start_node +
target_bay + obstacle_bay + yaw bucket`); episodes without a scenario config
are grouped by evidence path. A family is assigned exclusively to one split,
so neither an episode nor its scene geometry can leak. SFT-bearing families are
reserved for validation/test first (≥ 2 families and ≥ 10 SFT rows when the
data allows), then remaining families are balanced by size. Counts and
sufficiency are in `stats.json`; `leaking_families` must be empty.

**This is scenario-family isolation, not physical-static-scene isolation.**
The 79 SFT rows come from only three physical scenes. The dominant scene is the
same static Charger parked in bay11 at `(-9.49, -16.14, 6.55)` with half
extents `(2.503, 0.941, 0.770)`; it contributes **67 of 79 SFT rows**, and all
**48 training rows** come from it. Those 67 rows span **six** scenario families
(the review's five-family count plus `cap12_03_01_start03_heading`; the static
actor pose is identical in all six). The remaining SFT rows are 6 from the w6
scene with the Charger in bay03 and 6 from the w5 scene with no parked actor.
Family-level splitting therefore prevents episode/scenario-name leakage but
does **not** demonstrate cross-physical-scene generalisation.

## REAL-03

`vln-avp-cap-12-03-05-03a-gate-a-real-03` is included as a first-class episode.
Its three verification frames (103896592 / 103896617 / 103896642) receive
`gt_occupancy = VACANT` from the same-frame CARLA actor scan, while the model
answered `OCCUPIED` and production marked the evidence `INVALID`. The model
input region is measured as `MISMATCHED` (critical visible hull covers roughly
half the bay floor projection and overlaps the adjacent bay03 charger), so
these rows are retained for analysis/evidence-validity work but are not
occupancy-SFT rows. The two usable binding views in the same episode are
occupancy-SFT rows with `bay11 = VACANT`, `bay03 = OCCUPIED`.

## Known limits / data gaps

* The 10 target-bay OCCUPIED rows **do** have a real model call, model response
  and binding. They were excluded from occupancy SFT by the existing
  multi-candidate visibility gate, mainly
  `visibility_gate:bay03:OCCLUDED` (the adjacent bay03 is VACANT but its
  critical region is occluded at 0.44–0.61 while the target bay11 is visible
  and occupied). OCCUPIED supervision in R1 currently comes from adjacent-bay
  labels in binding views, not from a target-OCCUPIED SFT row.
* 135 rows have no candidate geometry at all (older compatibility records) and
  are UNKNOWN/ANALYSIS_ONLY.
* Two rows were refused because the recorded max intrusion disagrees with the
  reconstructed cuboids; they remain UNKNOWN.
* SFT train rows come from only two geometry families; validation/test have
  three each. Treat measured generalisation as limited.
* The verification overlay is generated from the critical visible hull, not
  the ground polygon; this is a production input defect, recorded as
  `MISMATCHED`, not silently corrected.

Future collection should (a) ask a single-target occupancy question when only
one bay is reliably visible, (b) emit UNKNOWN for occluded candidates in
multi-candidate views, and (c) keep the existing production visibility
requirements instead of lowering them to manufacture OCCUPIED labels.

## What the next CARLA episode should record

1. Per-frame actor snapshot with `actor_id`, `type_id`, world transform
   **including yaw/pitch/roll**, and bounding-box extents for every vehicle and
   walker (not only a derived ratio).
2. The exact bay polygon id/version used for projection.
3. Camera intrinsics/frame id and the actual model input image hash.
4. The overlay region actually painted (ground polygon vs critical hull vs
   volume) and its hull/version.
5. A production evidence status and reasons in the same record.
6. At least one episode with the requested target bay occupied and a model
   call, to produce positive SFT rows.
