"""WP-RCA-02-A: dynamic joint-only admission and navigation gates.

Two real layers, no motion and no CARLA connection:

* ``vln.carla.joint_execution.validate_dynamic_joint_only_admission`` —
  the admission chain that replaces static graph membership for a dynamic
  bound target (pure functions).
* the REAL ``carla_vln_navigate.main`` argument gates, driven through
  ``--binding-dry-run`` (which returns after argument validation, before
  ``run()`` and before any CARLA client is created). Only the ``carla``
  import boundary and the sibling script modules are stubbed, following the
  established ``test_cap_learn05_wp1r1_memory_optional.py`` pattern.
"""

from __future__ import annotations

import importlib.util
import json
import math
import sys
import types
from contextlib import contextmanager
from pathlib import Path

import pytest

# Import order matters: loading a vln.carla module first fully initialises
# the package and avoids the known vln.parking.completion <->
# vln.carla.scene_geometry import cycle.
import vln.carla.route_control  # noqa: F401
from vln.carla import parking_entities, target_profiles
from vln.carla.joint_execution import (
    STATIC_PARKING_SLOT_NODE_IDS,
    DynamicJointOnlyAdmission,
    JointConnectorExecutionPlan,
    validate_dynamic_joint_only_admission,
    write_joint_connector_plan,
)
from vln.nav.target_binding import BindingArtifact

REPO_ROOT = Path(__file__).resolve().parents[2]
NAVIGATE_PATH = REPO_ROOT / "scripts" / "carla_vln_navigate.py"

_NAVIGATE_DEPENDENCIES = (
    "carla",
    "carla_parking_nav",
    "carla_video_recorder",
    "carla_vln_observe",
)


@contextmanager
def _live_navigate():
    saved = {name: sys.modules.get(name) for name in _NAVIGATE_DEPENDENCIES}
    for name in _NAVIGATE_DEPENDENCIES:
        sys.modules[name] = types.ModuleType(name)
    # the navigate script does a from-import on the recorder stub
    sys.modules["carla_video_recorder"].VideoRecorder = type(
        "VideoRecorder", (), {}
    )
    module_name = "carla_vln_navigate_wp_rca02a_under_test"
    try:
        spec = importlib.util.spec_from_file_location(module_name, NAVIGATE_PATH)
        module = importlib.util.module_from_spec(spec)
        sys.modules[module_name] = module
        spec.loader.exec_module(module)
        yield module
    finally:
        sys.modules.pop(module_name, None)
        for name, original in saved.items():
            if original is None:
                sys.modules.pop(name, None)
            else:
                sys.modules[name] = original


BAY_ID = "dyn-wprca02a-bay"
SLOT_ID = "dyn-wprca02a-bay_slot"
APPROACH_ID = f"{SLOT_ID}_mouth"
INSTRUCTION = "请将车辆停入右侧的空闲车位"

BAY_POLYGON = (
    (0.0, -22.8),
    (3.0, -22.8),
    (3.0, -20.2),
    (0.0, -20.2),
)
PLAN_START = (-9.3, -21.6, 0.0)
PLAN_STAGING = (-3.3, -21.6, 0.0)
PLAN_POSES = tuple(
    (
        PLAN_START[0] + (PLAN_STAGING[0] - PLAN_START[0]) * index / 8.0,
        -21.6,
        0.0,
    )
    for index in range(9)
)


@pytest.fixture()
def registered_dynamic_target():
    entity = parking_entities.BayEntity(
        BAY_ID,
        SLOT_ID,
        polygon=BAY_POLYGON,
        center=(1.5, -21.5),
    )
    profile = target_profiles.ParkingTargetProfile(
        bay_id=BAY_ID,
        slot_node_id=SLOT_ID,
        approach_node_id=APPROACH_ID,
        bay_polygon=BAY_POLYGON,
        bay_center=(1.5, -21.5),
        slot_pose=(1.5, -21.5, 0.0),
        entry_xy=(0.0, -21.5),
        arc_radius_m=3.6,
        alignment_target=lambda **_: None,
        entry_route=lambda **_: None,
    )
    previous_entities = parking_entities.BAY_ENTITIES
    previous_by_id = dict(parking_entities._BY_ID)
    previous_by_slot = dict(parking_entities._BY_SLOT)
    previous_profiles = dict(target_profiles.PARKING_TARGET_PROFILES)
    parking_entities.register_dynamic_bay_entity(entity)
    target_profiles.PARKING_TARGET_PROFILES[(BAY_ID, SLOT_ID)] = profile
    try:
        yield profile
    finally:
        # register_dynamic_bay_entity rebinds BAY_ENTITIES in every module
        # holding the old tuple; the full snapshot/restore dance from
        # test_cap17_wp2_dynamic_target_bridge.py prevents cross-file leaks.
        parking_entities.BAY_ENTITIES = previous_entities
        parking_entities._BY_ID.clear()
        parking_entities._BY_ID.update(previous_by_id)
        parking_entities._BY_SLOT.clear()
        parking_entities._BY_SLOT.update(previous_by_slot)
        for module in list(sys.modules.values()):
            if module is not None and module.__dict__.get("BAY_ENTITIES") is not None:
                try:
                    module.BAY_ENTITIES = previous_entities
                except Exception:
                    pass
        target_profiles.PARKING_TARGET_PROFILES.clear()
        target_profiles.PARKING_TARGET_PROFILES.update(previous_profiles)


def _binding(status="bound", bay=BAY_ID, slot=SLOT_ID):
    return BindingArtifact(
        status=status,
        instruction=INSTRUCTION,
        bay_id=bay,
        slot_node_id=slot,
        round_index=0,
        selected_label="B",
        reason="unique",
    )


def _plan(candidate_id=f"{BAY_ID}:joint-c1"):
    return JointConnectorExecutionPlan(
        candidate_id=candidate_id,
        start_pose=PLAN_START,
        staging_pose=PLAN_STAGING,
        endpoint_id=f"{BAY_ID}_mouth_staging",
        connector_planner="vln.connector.analytic",
        poses=PLAN_POSES,
        terminal_kind="LINE",
    )


def _write_binding(tmp_path, *, bay=BAY_ID, slot=SLOT_ID):
    payload = {
        "status": "bound",
        "instruction": INSTRUCTION,
        "bay_id": bay,
        "slot_node_id": slot,
        "round_index": 0,
        "selected_label": "B",
        "reason": "unique",
    }
    path = tmp_path / "binding.json"
    path.write_text(json.dumps(payload, ensure_ascii=False), encoding="utf-8")
    return path


def _write_plan(tmp_path, candidate_id=f"{BAY_ID}:joint-c1"):
    path = tmp_path / "joint_plan.json"
    write_joint_connector_plan(_plan(candidate_id), path)
    # EXP-04-WP2: the runtime gates require dynamics evidence bound to the
    # calibrated vehicle blueprint. The fixture path is a straight line, so
    # the production evaluator yields DYNAMICS_FEASIBLE against a far-away
    # measured obstacle table - attach the REAL evidence the way the
    # dynamics-aware production planner does.
    from vln.carla.dynamics_feasibility import (
        evaluate_dynamics_feasibility,
        resolve_vehicle_dynamics_model,
        vehicle_model_identity_digest,
    )
    from vln.carla.north_strip_w6_reassessment import footprint_obstacle_clearance
    from vln.carla.parking_verdict import PARKING_FOOTPRINT

    payload = json.loads(path.read_text(encoding="utf-8"))
    model = resolve_vehicle_dynamics_model("vehicle.dodge.charger")
    verdict = evaluate_dynamics_feasibility(
        path_poses=[tuple(p) for p in payload["poses"]],
        model=model,
        obstacle_polygons={
            "far_away_reference_obstacle": (
                (500.0, 500.0), (501.0, 500.0), (501.0, 501.0), (500.0, 501.0),
            )
        },
        footprint=PARKING_FOOTPRINT,
        clearance_fn=footprint_obstacle_clearance,
        speed_mps=0.45,
    )
    assert verdict.classification == "DYNAMICS_FEASIBLE", (
        "fixture plan must be dynamics-feasible for the gate tests"
    )
    payload["known_obstacle_table"] = {
        "construction": "test fixture far-away reference obstacle",
        "stats": {"fixture": True},
        "required_clearance_m": 0.2,
        "obstacles": [
            {
                "object_id": "far_away_reference_obstacle",
                "x_span_m": [500.0, 501.0],
                "y_span_m": [500.0, 501.0],
                "status": "KNOWN_OBSTACLE",
            }
        ],
    }
    payload["dynamics"] = {
        "schema": "vln.carla.dynamic_plan_dynamics.v1",
        "blueprint_id": "vehicle.dodge.charger",
        "model_identity_digest": vehicle_model_identity_digest(model),
        "eval_speed_mps": 0.45,
        "classification": verdict.classification,
        "verdict": verdict.to_metadata(),
        "evidence": "test fixture produced with the production evaluator",
    }
    path.write_text(json.dumps(payload, indent=1), encoding="utf-8")
    return path


# --------------------------------------------------------------------------
# Admission chain (pure helper layer)
# --------------------------------------------------------------------------


def test_static_slots_cannot_enter_dynamic_mode() -> None:
    for slot in sorted(STATIC_PARKING_SLOT_NODE_IDS):
        with pytest.raises(ValueError, match="static graph approach"):
            validate_dynamic_joint_only_admission(
                binding=_binding(bay="bay03", slot=slot),
                plan=_plan(),
            )


def test_unbound_binding_is_rejected() -> None:
    with pytest.raises(ValueError, match="is not bound"):
        validate_dynamic_joint_only_admission(
            binding=_binding(status="deferred"),
            plan=_plan(),
        )


def test_unregistered_dynamic_profile_is_rejected() -> None:
    with pytest.raises(ValueError, match="no measured production target"):
        validate_dynamic_joint_only_admission(
            binding=_binding(bay="dyn-other", slot="dyn-other_slot"),
            plan=_plan(candidate_id="dyn-other:joint-c1"),
        )


def test_plan_built_for_another_target_is_rejected(
    registered_dynamic_target,
) -> None:
    with pytest.raises(ValueError, match="was not built for the bound target"):
        validate_dynamic_joint_only_admission(
            binding=_binding(),
            plan=_plan(candidate_id="dyn-someone-else:joint-c1"),
        )


def test_staging_inside_bay_polygon_is_rejected(registered_dynamic_target) -> None:
    inside = JointConnectorExecutionPlan(
        candidate_id=f"{BAY_ID}:joint-c1",
        start_pose=(-1.0, -21.5, 0.0),
        staging_pose=(1.5, -21.5, 0.0),
        endpoint_id=f"{BAY_ID}_mouth_staging",
        connector_planner="vln.connector.analytic",
        poses=(
            (-1.0, -21.5, 0.0),
            (-0.5, -21.5, 0.0),
            (0.0, -21.5, 0.0),
            (0.5, -21.5, 0.0),
            (1.0, -21.5, 0.0),
            (1.5, -21.5, 0.0),
        ),
        terminal_kind="LINE",
    )
    with pytest.raises(ValueError, match="inside the measured bay polygon"):
        validate_dynamic_joint_only_admission(
            binding=_binding(),
            plan=inside,
        )


def test_declared_spawn_mismatch_is_rejected(registered_dynamic_target) -> None:
    with pytest.raises(ValueError, match="from the task start"):
        validate_dynamic_joint_only_admission(
            binding=_binding(),
            plan=_plan(),
            task_start_pose=(-9.31, -21.6, 0.0),
            start_position_tolerance_m=0.005,
        )
    with pytest.raises(ValueError, match="heading differs"):
        validate_dynamic_joint_only_admission(
            binding=_binding(),
            plan=_plan(),
            task_start_pose=(-9.3, -21.6, math.radians(90.0)),
        )


def test_valid_dynamic_chain_is_admitted(registered_dynamic_target) -> None:
    admission = validate_dynamic_joint_only_admission(
        binding=_binding(),
        plan=_plan(),
        task_start_pose=(-9.3, -21.6, 0.0),
    )
    assert isinstance(admission, DynamicJointOnlyAdmission)
    assert admission.bay_id == BAY_ID
    assert admission.slot_node_id == SLOT_ID
    assert admission.approach_node_id == APPROACH_ID
    assert admission.candidate_id == f"{BAY_ID}:joint-c1"
    assert admission.entry_xy == (0.0, -21.5)
    assert admission.pose_count == len(PLAN_POSES)
    assert admission.path_length_m == pytest.approx(6.0, abs=1e-6)
    assert "binding_bound_dynamic_slot" in admission.checks
    assert "plan_identity_matches_binding" in admission.checks
    assert "measured_profile_registered" in admission.checks
    assert "staging_outside_bay_polygon" in admission.checks
    assert "plan_start_matches_task_start_position" in admission.checks
    assert "plan_start_matches_task_start_heading" in admission.checks


def test_admission_metadata_keeps_dynamic_identity_verbatim(
    registered_dynamic_target,
) -> None:
    metadata = validate_dynamic_joint_only_admission(
        binding=_binding(),
        plan=_plan(),
    ).to_metadata()
    assert metadata["schema"] == "vln.carla.dynamic_joint_only_admission.v1"
    assert metadata["mode"] == "dynamic_joint_only"
    assert metadata["bay_id"] == BAY_ID
    assert metadata["slot_node_id"] == SLOT_ID
    assert metadata["approach_node_id"] == APPROACH_ID
    assert metadata["candidate_id"] == f"{BAY_ID}:joint-c1"
    text = json.dumps(metadata)
    assert "park_slot" not in text and "bay11" not in text
    assert "park_entry" not in text and "bay11_turn" not in text


# --------------------------------------------------------------------------
# Navigation argument gates (real main(), --binding-dry-run, no CARLA)
# --------------------------------------------------------------------------


def _gate_argv(binding_path, *, plan_path=None):
    argv = [
        "--scenario", "carpark_parking",
        "--start-node", "w6",
        "--start-yaw-deg", "-90",
        "--target-binding-json", str(binding_path),
        "--parking-instruction", INSTRUCTION,
        "--target-approach-only",
        "--binding-dry-run",
        "--task-id", "wp-rca02a-gate-test",
        "--kernel-host", "/bin/true",
    ]
    if plan_path is not None:
        argv.extend(["--joint-connector-plan", str(plan_path)])
    return argv


def test_static_bound_target_keeps_the_graph_gate(tmp_path, capsys) -> None:
    binding = _write_binding(tmp_path, bay="bay03", slot="park_slot")
    with _live_navigate() as navigate:
        assert navigate.main(_gate_argv(binding)) == 0
    payload = json.loads(capsys.readouterr().out)
    assert payload["status"] == "binding_accepted"
    # unchanged static semantics: goal is the graph approach node and no
    # dynamic mode is recorded
    assert payload["goal_node"] == "park_entry"
    assert payload["route_status"] is None  # A* success carries no status
    assert payload["planned_route"] and payload["planned_route"][-1] == "park_entry"
    assert payload["dynamic_joint_only"] is None


def test_dynamic_target_without_a_plan_is_still_rejected(
    tmp_path, capsys, registered_dynamic_target,
) -> None:
    binding = _write_binding(tmp_path)
    with _live_navigate() as navigate:
        with pytest.raises(SystemExit) as exc:
            navigate.main(_gate_argv(binding))
        assert exc.value.code == 2
    assert "--joint-connector-plan is required" in capsys.readouterr().err


def test_dynamic_target_with_foreign_plan_is_rejected(
    tmp_path, capsys, registered_dynamic_target,
) -> None:
    binding = _write_binding(tmp_path)
    with _live_navigate() as navigate:
        plan = _write_plan(tmp_path, candidate_id="dyn-other:joint-c1")
        with pytest.raises(SystemExit) as exc:
            navigate.main(_gate_argv(binding, plan_path=plan))
        assert exc.value.code == 2
    assert "admission rejected" in capsys.readouterr().err


def test_dynamic_target_with_unregistered_profile_is_rejected(
    tmp_path, capsys,
) -> None:
    binding = _write_binding(tmp_path, bay="dyn-unknown", slot="dyn-unknown_slot")
    with _live_navigate() as navigate:
        plan = _write_plan(
            tmp_path, candidate_id="dyn-unknown:joint-c1"
        )
        with pytest.raises(SystemExit) as exc:
            navigate.main(_gate_argv(binding, plan_path=plan))
        assert exc.value.code == 2
    err = capsys.readouterr().err
    # an unregistered dynamic slot is refused by the original approach-node
    # resolution gate before admission is even reached (fail-closed order)
    assert "no approach node is defined for slot 'dyn-unknown_slot'" in err


def test_valid_dynamic_target_passes_the_gates(
    tmp_path, capsys, registered_dynamic_target,
) -> None:
    binding = _write_binding(tmp_path)
    with _live_navigate() as navigate:
        plan = _write_plan(tmp_path)
        assert navigate.main(_gate_argv(binding, plan_path=plan)) == 0
    payload = json.loads(capsys.readouterr().out)
    assert payload["status"] == "binding_accepted"
    # the dynamic identity, not a static node, is the goal across the gates
    assert payload["goal_node"] == APPROACH_ID
    assert payload["route_status"] == "dynamic_joint_only_fixed_route"
    assert payload["planned_route"] == []
    assert payload["dynamic_joint_only"]["bay_id"] == BAY_ID
    assert payload["dynamic_joint_only"]["candidate_id"] == f"{BAY_ID}:joint-c1"
    assert payload["dynamic_joint_only"]["approach_node_id"] == APPROACH_ID
    assert payload["target_approach"]["mode"] == "dynamic_joint_only"
    # safety equivalence at gate level: the admission record itself states
    # that the Kernel permit chain remains the only motion authority
    assert "parking.move" in payload["dynamic_joint_only"]["semantics"]
