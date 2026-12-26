"""CAP-13-02-03-03-02-02-03-01: runtime observation baseline and dynamic trigger.

Offline only: no CARLA process, no Actor spawn and no vehicle motion. Covers
the cell-by-cell change detection (M1), the baseline checkpoint (M2), the
post-approach checkpoint wiring (M3), the mid-obstacle argument pass-through
(M4) and the enforce-mode evidence markers (M5).
"""

from __future__ import annotations

from pathlib import Path

import pytest

from vln.carla.alignment_scene import bay03_alignment_target
from vln.carla.mid_obstacle import mid_obstacle_argv
from vln.carla.north_w6_connector_search import (
    STATUS_CLEAR,
    STATUS_KNOWN,
    STATUS_UNKNOWN,
    CellGrid,
)
from vln.carla.runtime_occupancy import ObservationView, snapshot_from_cell_grid
from vln.skills.builtin import build_default_registry
from vln.skills.composer import ParkingTaskSpec
from vln.skills.live_observation import (
    DECISION_CONTINUE,
    DECISION_REOBSERVE,
    DECISION_REPLAN,
    DECISION_SAFE_STOP,
    decide_runtime_observation,
    run_runtime_observation_checkpoint,
)
from vln.skills.production_stages import (
    MeasuredTargetEvidence,
    RuntimeObservationEvidence,
)
from vln.skills.scene_pipeline import derive_scene_target_bundle

REPO_ROOT = Path(__file__).resolve().parents[2]
RUNNER = REPO_ROOT / "scripts" / "cap130102_graph_parking.py"
LIVE = REPO_ROOT / "scripts" / "carla_cap08c02_live_parking.py"

_ORIGIN = (-20.0, -24.0)
_STEP = 0.2
_NX = 160
_NY = 161
_SCENE = "cap13-dynamic:w7"
_TASK = ParkingTaskSpec(
    task_id="cap13-dynamic", target_id="bay03", slot_node_id="park_slot"
)
def _band(x0: float, x1: float, y0: float, y1: float):
    return [
        (x0 + i * _STEP, y0 + j * _STEP)
        for i in range(int(round((x1 - x0) / _STEP)) + 1)
        for j in range(int(round((y1 - y0) / _STEP)) + 1)
    ]


#: Cells inside the bay-03 target footprint; used for target-occupancy tests.
_TARGET_CELLS = _band(-11.0, -8.0, -21.5, -20.5)
#: A cell inside the observed grid but outside the target footprint.
_OUTER_CELL = (-5.0, -19.2)


def _cell(x: float, y: float) -> tuple[int, int]:
    return (
        int(round((x - _ORIGIN[0]) / _STEP)),
        int(round((y - _ORIGIN[1]) / _STEP)),
    )


def _grid(
    *,
    known=(),
    unknown=(),
    origin_x: float = _ORIGIN[0],
    origin_y: float = _ORIGIN[1],
    nx: int = _NX,
    ny: int = _NY,
) -> CellGrid:
    statuses = [STATUS_CLEAR] * (nx * ny)
    for x, y in known:
        ix, iy = _cell(x, y)
        statuses[iy * nx + ix] = STATUS_KNOWN
    for x, y in unknown:
        ix, iy = _cell(x, y)
        statuses[iy * nx + ix] = STATUS_UNKNOWN
    return CellGrid(
        origin_x=origin_x,
        origin_y=origin_y,
        step_m=_STEP,
        nx=nx,
        ny=ny,
        statuses=tuple(statuses),
    )


def _view(nx: int = _NX, ny: int = _NY) -> ObservationView:
    return ObservationView(
        observation_id="dynamic-obs",
        source="test",
        timestamp_utc="2026-11-18T16:00:00+00:00",
        coverage_bounds_m=(
            _ORIGIN[0],
            _ORIGIN[0] + (_NX - 1) * _STEP,
            _ORIGIN[1],
            _ORIGIN[1] + (_NY - 1) * _STEP,
        ),
        cell_count=nx * ny,
    )


def _measured() -> MeasuredTargetEvidence:
    return MeasuredTargetEvidence(
        target=bay03_alignment_target(task_id=_TASK.task_id),
        obstacle_count=0,
        occupancy_grid_available=False,
    )


def _runtime_evidence(
    grid: CellGrid, *, bound_bay: str = "bay03", bound_slot: str = "park_slot"
) -> RuntimeObservationEvidence:
    snapshot = snapshot_from_cell_grid(
        grid,
        scene_id=_SCENE,
        view=_view(grid.nx, grid.ny),
        source_run_id="dynamic-run",
        captured_at_utc="2026-11-18T16:00:00+00:00",
    )
    return RuntimeObservationEvidence(
        base=MeasuredTargetEvidence(
            target=bay03_alignment_target(task_id=_TASK.task_id),
            obstacle_count=0,
            occupancy_grid_available=True,
        ),
        snapshot=snapshot,
        bound_bay_id=bound_bay,
        bound_slot_node_id=bound_slot,
    )


def _runtime_bundle(grid: CellGrid):
    return derive_scene_target_bundle(
        _SCENE, _runtime_evidence(grid), target_identity_verified=True
    )


def _measured_bundle():
    return derive_scene_target_bundle(
        _SCENE, _measured(), target_identity_verified=True
    )


# ----------------------------------------------------------------------
# M1: cell-by-cell change detection
# ----------------------------------------------------------------------


def test_runtime_bundle_retains_the_real_occupancy_grid():
    bundle = _runtime_bundle(_grid())
    assert bundle.occupancy_grid is not None
    assert bundle.occupancy_grid.nx == _NX
    metadata = bundle.to_metadata()
    assert metadata["occupancy"]["status_counts"]["UNKNOWN"] == 0
    assert metadata["occupancy"]["status_digest"]
    assert len(metadata["occupancy"]["status_digest"]) == 64
    assert _measured_bundle().occupancy_grid is None
    assert _measured_bundle().to_metadata()["occupancy"] is None


def test_identical_grid_is_continue():
    decision = decide_runtime_observation(
        baseline=_runtime_bundle(_grid()),
        runtime=_runtime_bundle(_grid()),
    )
    assert decision.action == DECISION_CONTINUE
    assert decision.observation["region_delta"]["newly_occupied"] == 0
    assert decision.observation["region_delta"]["unknown_after"] == 0


def test_free_cell_becoming_occupied_triggers_replan():
    baseline = _runtime_bundle(_grid())
    runtime = _runtime_bundle(_grid(known=[_OUTER_CELL]))
    assert runtime.slot is not None
    assert runtime.slot.occupancy_status == "CLEAR", (
        "the new obstacle must be outside the target footprint"
    )
    decision = decide_runtime_observation(baseline=baseline, runtime=runtime)
    assert decision.action == DECISION_REPLAN
    assert any(
        reason.startswith("free_to_occupied:") for reason in decision.reasons
    )
    assert decision.observation["region_delta"]["newly_occupied"] == 1


def test_unknown_becoming_occupied_is_also_a_change():
    baseline = _runtime_bundle(_grid(unknown=[_OUTER_CELL]))
    runtime = _runtime_bundle(_grid(known=[_OUTER_CELL]))
    decision = decide_runtime_observation(baseline=baseline, runtime=runtime)
    assert decision.action == DECISION_REPLAN
    assert decision.observation["region_delta"]["newly_occupied"] == 1


def test_unknown_increase_stays_conservative():
    decision = decide_runtime_observation(
        baseline=_runtime_bundle(_grid()),
        runtime=_runtime_bundle(_grid(unknown=[_OUTER_CELL])),
    )
    assert decision.action == DECISION_REOBSERVE
    assert any(reason.startswith("unknown_increased:") for reason in decision.reasons)


def test_observation_geometry_mismatch_fails_closed():
    decision = decide_runtime_observation(
        baseline=_runtime_bundle(_grid()),
        runtime=_runtime_bundle(_grid(origin_x=_ORIGIN[0] + 0.2)),
    )
    assert decision.action == DECISION_SAFE_STOP
    assert any(
        reason.startswith("observation_geometry_mismatch:")
        for reason in decision.reasons
    )


def test_missing_baseline_grid_fails_closed():
    decision = decide_runtime_observation(
        baseline=_measured_bundle(),
        runtime=_runtime_bundle(_grid()),
    )
    assert decision.action == DECISION_SAFE_STOP
    assert any(
        reason.startswith("observation_grid_unavailable:")
        for reason in decision.reasons
    )


def test_target_occupancy_still_dominates_the_grid_delta():
    decision = decide_runtime_observation(
        baseline=_runtime_bundle(_grid()),
        runtime=_runtime_bundle(_grid(known=_TARGET_CELLS)),
    )
    assert decision.action == DECISION_REPLAN
    assert "target_slot_occupied" in decision.reasons


def test_identity_conflict_and_capture_failure_still_fail_closed():
    conflict = decide_runtime_observation(
        baseline=_runtime_bundle(_grid()),
        runtime=_runtime_bundle(_grid()),
        capture_error="RuntimeError: synthetic ray failure",
    )
    assert conflict.action == DECISION_SAFE_STOP
    assert any("capture_failed" in reason for reason in conflict.reasons)


# ----------------------------------------------------------------------
# M2: baseline checkpoint never decides and never replans
# ----------------------------------------------------------------------


def test_baseline_checkpoint_records_the_grid_and_no_decision():
    checkpoint = run_runtime_observation_checkpoint(
        scene_id=_SCENE,
        evidence=_runtime_evidence(_grid()),
        baseline_bundle=_measured_bundle(),
        registry=build_default_registry(),
        task=_TASK,
        checkpoint_id="after_binding",
        captured_at_utc="2026-11-18T16:00:00+00:00",
        role="baseline",
    )
    assert checkpoint.checkpoint_role == "baseline"
    assert checkpoint.decision is None
    assert checkpoint.replanned_graph_fingerprint is None
    assert checkpoint.replanned_status is None
    metadata = checkpoint.to_metadata()
    assert metadata["checkpoint_role"] == "baseline"
    assert metadata["decision"] is None
    assert metadata["runtime_grid"] is not None
    assert metadata["runtime_facts"]["grid_geometry"] == [
        _ORIGIN[0],
        _ORIGIN[1],
        _STEP,
        _NX,
        _NY,
    ]


def test_decision_checkpoint_compares_against_a_runtime_baseline():
    checkpoint = run_runtime_observation_checkpoint(
        scene_id=_SCENE,
        evidence=_runtime_evidence(_grid(known=[_OUTER_CELL])),
        baseline_bundle=_runtime_bundle(_grid()),
        registry=build_default_registry(),
        task=_TASK,
        checkpoint_id="after_approach",
        role="decision",
    )
    assert checkpoint.decision is not None
    assert checkpoint.decision.action == DECISION_REPLAN
    assert checkpoint.replanned_graph_fingerprint


def test_unknown_checkpoint_role_is_refused():
    with pytest.raises(ValueError):
        run_runtime_observation_checkpoint(
            scene_id=_SCENE,
            evidence=_runtime_evidence(_grid()),
            baseline_bundle=_measured_bundle(),
            registry=build_default_registry(),
            task=_TASK,
            role="whatever",
        )


# ----------------------------------------------------------------------
# M2/M3/M5: production wiring
# ----------------------------------------------------------------------


def test_binding_establishes_a_baseline_without_a_graph_update():
    text = RUNNER.read_text(encoding="utf-8")
    binding_block = text[
        text.index("def bind_target(inputs):") : text.index("def plan_approach(inputs):")
    ]
    assert 'checkpoint_id="after_binding"' in binding_block
    assert 'role="baseline"' in binding_block
    assert "_runtime_baseline_failure(" in binding_block
    assert "ctx[\"scene_graph\"] = SceneGraphResult(" in binding_block
    assert "runtime_observation_baseline.json" in binding_block
    assert "graph_update_request" not in binding_block
    assert "runtime_replan_request" not in binding_block


def test_verify_target_runs_the_post_approach_checkpoint():
    text = RUNNER.read_text(encoding="utf-8")
    verify_block = text[
        text.index("def verify_target(inputs):") : text.index("def align_vehicle(inputs):")
    ]
    assert 'checkpoint_id="after_approach"' in verify_block
    assert 'role="decision"' in verify_block
    assert "runtime_observation_after_approach.json" in verify_block
    assert "runtime_replan_request(" in verify_block
    assert 'baseline_bundle=ctx["scene_graph"].bundle' in verify_block
    # The baseline is read from the scene graph at call time.
    record_block = text[
        text.index("def _runtime_observation_record(") : text.index("def _build_executors(")
    ]
    assert "baseline_bundle = scene_graph.bundle" in record_block


def test_enforce_policy_and_episode_evidence_are_recorded():
    text = RUNNER.read_text(encoding="utf-8")
    assert '"dynamic_replan_eligible"' in text
    assert 'args.runtime_observation == "enforce"' in text
    assert 'episode_payload["runtime_observations"]' in text
    assert 'episode_payload["mid_segment_obstacles"]' in text
    assert 'episode_payload["mid_obstacle_trigger"]' in text
    assert '"--runtime-observation"' in text


# ----------------------------------------------------------------------
# M4: mid-obstacle argument pass-through
# ----------------------------------------------------------------------


def test_mid_obstacle_argv_is_disabled_by_round_zero():
    assert mid_obstacle_argv(
        round_index=0, edge="w8,park_entry", edge_s=1.5, trigger_edge_s=0.2
    ) == []


def test_mid_obstacle_argv_contains_every_navigation_flag():
    argv = mid_obstacle_argv(
        round_index=1,
        edge="w8,park_entry",
        edge_s=1.5,
        trigger_edge_s=0.2,
        blueprint="static.prop.trafficcone01",
        z=5.8,
        yaw_offset_deg=90.0,
    )
    pairs = dict(zip(argv[0::2], argv[1::2]))
    assert pairs["--mid-obstacle-round"] == "1"
    assert pairs["--mid-obstacle-edge"] == "w8,park_entry"
    assert pairs["--mid-obstacle-edge-s"] == "1.500000"
    assert pairs["--mid-obstacle-trigger-edge-s"] == "0.200000"
    assert pairs["--mid-obstacle-blueprint"] == "static.prop.trafficcone01"
    assert pairs["--mid-obstacle-z"] == "5.800000"
    assert pairs["--mid-obstacle-yaw-offset-deg"] == "90.000000"


@pytest.mark.parametrize(
    "kwargs",
    [
        {"edge": "w8"},
        {"edge": "w8, park_entry, extra"},
        {"edge_s": 0.0},
        {"trigger_edge_s": 1.5},
        {"z": 3.0},
        {"blueprint": " "},
    ],
)
def test_mid_obstacle_argv_rejects_unsafe_configuration(kwargs):
    values = {
        "round_index": 1,
        "edge": "w8,park_entry",
        "edge_s": 1.5,
        "trigger_edge_s": 0.2,
    }
    values.update(kwargs)
    with pytest.raises(ValueError):
        mid_obstacle_argv(**values)


def test_mid_obstacle_config_is_passed_from_graph_runner_to_navigation():
    runner_text = RUNNER.read_text(encoding="utf-8")
    live_text = LIVE.read_text(encoding="utf-8")
    for flag in (
        "--mid-obstacle-round",
        "--mid-obstacle-edge",
        "--mid-obstacle-edge-s",
        "--mid-obstacle-trigger-edge-s",
        "--mid-obstacle-blueprint",
        "--mid-obstacle-z",
        "--mid-obstacle-yaw-offset-deg",
    ):
        assert flag in runner_text
    assert "mid_obstacle_round=args.mid_obstacle_round" in runner_text
    assert "mid_obstacle_yaw_offset_deg=args.mid_obstacle_yaw_offset_deg" in runner_text
    assert "mid_obstacle_argv(" in live_text
    assert "round_index=mid_obstacle_round" in live_text
    assert '"--mid-obstacle-round"' in (
        REPO_ROOT / "src" / "vln" / "carla" / "mid_obstacle.py"
    ).read_text(encoding="utf-8")


def test_mid_obstacle_actor_evidence_is_kept_in_the_episode():
    text = RUNNER.read_text(encoding="utf-8")
    assert 'run["mid_segment_obstacles"]' in text
    assert 'run["mid_obstacle_trigger"]' in text
    assert 'episode_payload["mid_segment_obstacles"]' in text
    assert 'episode_payload["mid_obstacle_trigger"]' in text
    assert 'result["mid_obstacle"]' in text