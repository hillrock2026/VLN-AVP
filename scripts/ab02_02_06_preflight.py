#!/usr/bin/env python
"""AB-02-02-06 pre-run audit for the live joint parking entry.

Offline only: no CARLA client, no model call, no session creation, no motion.
It verifies that the regenerated joint candidate plan and the live entry agree
on the candidate identity, fixed-route continuity, terminal kind, Alignment
margin, reachability and Entry audit, and that the evidence/session roots are
fresh.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import re
import sys
from datetime import datetime, timezone
from pathlib import Path
from typing import Any

REPO_ROOT = Path(__file__).resolve().parents[1]
if str(REPO_ROOT / "src") not in sys.path:
    sys.path.insert(0, str(REPO_ROOT / "src"))

from vln.carla.alignment_reachability import (  # noqa: E402
    alignment_region_margin_for_terminal,
    evaluate_alignment_reachability,
    terminal_kind_from_path,
)
from vln.carla.approach_feasibility import APPROACH_AREA_RADIUS_M  # noqa: E402
from vln.carla.joint_execution import (  # noqa: E402
    fixed_route_from_plan,
    load_joint_connector_plan,
)
from vln.carla.target_profiles import require_target_profile  # noqa: E402

DEFAULT_CONFIG = REPO_ROOT / "configs/ab02_02_05_near_staging_bay11_joint.json"
DEFAULT_BINDING = (
    REPO_ROOT
    / "docs/evidence/vln-avp-cap-12-03-05-03a-gate-a-real-03/target_binding/binding.json"
)
DEFAULT_PLAN_DIR = REPO_ROOT / "docs/evidence/ab-02-02-06/joint-planning-final-01"
DEFAULT_PLAN = (
    DEFAULT_PLAN_DIR / "joint_connector_plan_near_staging_yaw_minus80.json"
)
DEFAULT_EVALUATION = (
    DEFAULT_PLAN_DIR / "candidate_evaluations_near_staging_yaw_minus80.json"
)
DEFAULT_ENDPOINT_PLAN = (
    DEFAULT_PLAN_DIR / "approach_endpoint_plan_near_staging_yaw_minus80.json"
)
DEFAULT_GEOMETRY_PROBE = REPO_ROOT / "docs/evidence/carla-07a/geometry_probe.json"
DEFAULT_OUT = REPO_ROOT / "docs/evidence/ab-02-02-06/preflight-01"
DEFAULT_EVIDENCE_ROOT = REPO_ROOT / "docs/evidence/ab-02-02-05/full-joint-02"
DEFAULT_SESSION = "ab02-02-05-full-r2"
LIVE_SCRIPT = REPO_ROOT / "scripts/carla_cap08c02_live_parking.py"
KERNEL_HOST = Path(
    "/home/gaosong/workspace/Agentic_Program/m1-cap08b02-build/kernel_host"
)

_STAGE_CHAIN = (
    ("GOAL_UNDERSTANDING", None),
    ("TARGET_BINDING", "GOAL_UNDERSTANDING"),
    ("APPROACH", "TARGET_BINDING"),
    ("TARGET_VERIFICATION", "APPROACH"),
    ("ALIGNMENT", "TARGET_VERIFICATION"),
    ("ENTRY", "ALIGNMENT"),
    ("POSE_REFINEMENT", "ENTRY"),
    ("FINAL_VERIFICATION", "POSE_REFINEMENT"),
)


def _write(path: Path, payload: Any) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(
        json.dumps(payload, indent=2, sort_keys=True, default=str) + "\n",
        encoding="utf-8",
    )


def _load_obstacles(path: Path) -> tuple[tuple[float, float], ...]:
    try:
        payload = json.loads(path.read_text(encoding="utf-8"))
        return tuple(
            (float(point[0]), float(point[1]))
            for point in payload["obstacle_points"]
        )
    except (OSError, ValueError, KeyError, TypeError):
        return ()


def _wrap_rad(value: float) -> float:
    return (value + math.pi) % (2.0 * math.pi) - math.pi


def _distance(a, b) -> float:
    return math.hypot(float(a[0]) - float(b[0]), float(a[1]) - float(b[1]))


def _check(args, stage_chain_source: str) -> dict:
    results: list[dict] = []

    def add(name: str, ok: bool, detail: Any = None) -> None:
        results.append({"name": name, "pass": bool(ok), "detail": detail})

    config = json.loads(Path(args.config).read_text(encoding="utf-8"))
    binding = json.loads(Path(args.binding).read_text(encoding="utf-8"))
    plan = load_joint_connector_plan(args.plan)
    evaluation = json.loads(Path(args.evaluation).read_text(encoding="utf-8"))
    endpoint_payload = json.loads(
        Path(args.endpoint_plan).read_text(encoding="utf-8")
    )

    spawn = config.get("spawn") or {}
    add(
        "config_spawn_matches_plan_start",
        abs(float(spawn.get("x", 1e9)) - plan.start_pose[0]) <= 1e-6
        and abs(float(spawn.get("y", 1e9)) - plan.start_pose[1]) <= 1e-6
        and abs(
            _wrap_rad(
                math.radians(float(spawn.get("yaw_deg", 1e9)))
                - plan.start_pose[2]
            )
        )
        <= 1e-6,
        {
            "config_spawn": {
                "x": spawn.get("x"),
                "y": spawn.get("y"),
                "yaw_deg": spawn.get("yaw_deg"),
            },
            "plan_start": list(plan.start_pose),
        },
    )

    add(
        "fixed_route_starts_at_recorded_pose",
        _distance(plan.poses[0], plan.start_pose) <= 1e-5
        and abs(_wrap_rad(plan.poses[0][2] - plan.start_pose[2])) <= 1e-4,
        {"first_pose": list(plan.poses[0]), "start_pose": list(plan.start_pose)},
    )
    add(
        "fixed_route_ends_at_staging_pose",
        _distance(plan.poses[-1], plan.staging_pose) <= 1e-5
        and abs(_wrap_rad(plan.poses[-1][2] - plan.staging_pose[2])) <= 1e-4,
        {
            "last_pose": list(plan.poses[-1]),
            "staging_pose": list(plan.staging_pose),
        },
    )
    node_ids, points = fixed_route_from_plan(
        plan,
        start_node_id=config.get("start_node") or "",
        goal_node_id="bay11_turn",
    )
    add(
        "fixed_route_matches_evaluated_poses",
        len(points) == len(plan.poses)
        and all(
            abs(p[0] - q[0]) <= 1e-9 and abs(p[1] - q[1]) <= 1e-9
            for p, q in zip(points, plan.poses)
        ),
        {"node_ids": node_ids, "pose_count": len(points)},
    )

    evaluated_kind = str(terminal_kind_from_path(plan.poses).get("kind"))
    add(
        "plan_terminal_kind_matches_the_trajectory",
        plan.terminal_kind == evaluated_kind,
        {"declared": plan.terminal_kind, "evaluated": evaluated_kind},
    )
    try:
        margin_m = alignment_region_margin_for_terminal(plan.terminal_kind)
        margin_ok = True
    except ValueError as error:
        margin_m = None
        margin_ok = False
        add("live_margin_is_defined", False, str(error))
    if margin_ok:
        add(
            "live_margin_is_defined",
            True,
            {"terminal_kind": plan.terminal_kind, "region_margin_m": margin_m},
        )

    profile = require_target_profile(
        str(binding.get("bay_id")), str(binding.get("slot_node_id"))
    )
    target = profile.alignment_target(
        task_id="ab02-02-06-preflight",
        obstacle_points=_load_obstacles(Path(args.geometry_probe)),
    )
    staging_inside = target.region_contains(
        plan.staging_pose[0], plan.staging_pose[1]
    )
    entry_distance = _distance(plan.staging_pose, target.entry_xy)
    add(
        "staging_pose_inside_the_measured_alignment_region",
        staging_inside,
        {"staging_pose": list(plan.staging_pose)},
    )
    add(
        "staging_pose_within_the_approach_area",
        entry_distance <= APPROACH_AREA_RADIUS_M + 1e-9,
        {
            "entry_distance_m": round(entry_distance, 6),
            "limit_m": APPROACH_AREA_RADIUS_M,
        },
    )

    reachability = evaluate_alignment_reachability(
        target, plan.staging_pose, terminal_kind=plan.terminal_kind
    )
    add(
        "alignment_reachability_ok",
        reachability.ok,
        {
            "terminal_kind": reachability.terminal_kind,
            "region_margin_m": reachability.region_margin_m,
            "reasons": list(reachability.reasons),
            "statuses": sorted({item["status"] for item in reachability.tested}),
        },
    )
    add(
        "offline_and_live_alignment_margin_agree",
        reachability.region_margin_m == margin_m,
        {
            "offline_margin_m": reachability.region_margin_m,
            "live_margin_m": margin_m,
        },
    )

    candidates = (
        (evaluation.get("plan") or {}).get("candidates") or []
    )
    selected = [
        item
        for item in candidates
        if item.get("candidate_id") == plan.candidate_id
    ]
    add(
        "evaluated_candidate_identity_is_unique",
        len(selected) == 1,
        {"candidate_id": plan.candidate_id, "matches": len(selected)},
    )
    candidate = selected[0] if len(selected) == 1 else {}
    add(
        "evaluated_candidate_is_feasible",
        bool(candidate.get("feasible")),
        {
            "feasible": candidate.get("feasible"),
            "rejection_reasons": list(candidate.get("rejection_reasons") or ()),
        },
    )
    candidate_staging = candidate.get("staging_pose") or {}
    add(
        "candidate_staging_pose_matches_the_plan",
        abs(float(candidate_staging.get("x", 1e9)) - plan.staging_pose[0])
        <= 1e-5
        and abs(float(candidate_staging.get("y", 1e9)) - plan.staging_pose[1])
        <= 1e-5
        and abs(
            _wrap_rad(
                float(candidate_staging.get("yaw_rad", 1e9))
                - plan.staging_pose[2]
            )
        )
        <= 1e-6,
        {"candidate_staging": candidate_staging, "plan_staging": list(plan.staging_pose)},
    )
    connector = candidate.get("connector") or {}
    add(
        "candidate_terminal_matches_the_plan",
        (connector.get("terminal") or {}).get("kind") == plan.terminal_kind,
        {
            "candidate_terminal": (connector.get("terminal") or {}).get("kind"),
            "plan_terminal": plan.terminal_kind,
        },
    )
    candidate_path = connector.get("path") or []
    add(
        "candidate_path_matches_the_fixed_route",
        len(candidate_path) == len(plan.poses)
        and all(
            abs(float(p[0]) - q[0]) <= 1e-5
            and abs(float(p[1]) - q[1]) <= 1e-5
            for p, q in zip(candidate_path, plan.poses)
        ),
        {"candidate_poses": len(candidate_path), "plan_poses": len(plan.poses)},
    )
    candidate_reach = candidate.get("alignment_reachability") or {}
    add(
        "candidate_reachability_matches_the_live_margin",
        bool(candidate_reach.get("ok"))
        and str(candidate_reach.get("terminal_kind")) == plan.terminal_kind
        and float(candidate_reach.get("region_margin_m", -1.0)) == margin_m,
        {
            "ok": candidate_reach.get("ok"),
            "terminal_kind": candidate_reach.get("terminal_kind"),
            "region_margin_m": candidate_reach.get("region_margin_m"),
            "live_margin_m": margin_m,
        },
    )

    entry_metrics = (candidate.get("entry") or {}).get("metrics") or {}
    audit = entry_metrics.get("endpoint_entry_audit") or {}
    turn = audit.get("turn") or {}
    add(
        "entry_audit_ok",
        bool((candidate.get("entry") or {}).get("status") == "ENTRY_AUDIT_OK")
        and bool(audit.get("ok")),
        {
            "status": (candidate.get("entry") or {}).get("status"),
            "audit_ok": audit.get("ok"),
            "reasons": list(audit.get("reasons") or ()),
        },
    )
    add(
        "entry_steering_margin_positive",
        turn.get("kinematically_feasible") is True
        and float(turn.get("max_required_steer_deg", 999.0))
        <= float(turn.get("max_steer_deg", -1.0)),
        {
            "required_deg": turn.get("max_required_steer_deg"),
            "limit_deg": turn.get("max_steer_deg"),
            "margin_deg": entry_metrics.get("endpoint_entry_steer_margin_deg"),
        },
    )
    add(
        "entry_terminal_footprint_inside_bay",
        audit.get("terminal_footprint_inside_bay") is True
        and float(audit.get("terminal_boundary_clearance_m", -1.0)) > 0.0,
        {
            "inside": audit.get("terminal_footprint_inside_bay"),
            "boundary_clearance_m": audit.get("terminal_boundary_clearance_m"),
        },
    )
    add(
        "entry_corridor_has_no_violations",
        int(audit.get("corridor_violations", -1)) == 0,
        {"corridor_violations": audit.get("corridor_violations")},
    )

    endpoint_selected = endpoint_payload.get("selected") or {}
    endpoint = endpoint_selected.get("endpoint") or {}
    add(
        "approach_endpoint_plan_matches_the_plan",
        endpoint_payload.get("status") == "selected"
        and endpoint_selected.get("joint_candidate_id") == plan.candidate_id
        and abs(float(endpoint.get("x", 1e9)) - plan.staging_pose[0]) <= 1e-5
        and abs(float(endpoint.get("y", 1e9)) - plan.staging_pose[1]) <= 1e-5
        and abs(
            _wrap_rad(
                float(endpoint.get("yaw_rad", 1e9)) - plan.staging_pose[2]
            )
        )
        <= 1e-6,
        {
            "candidate_id": endpoint_selected.get("joint_candidate_id"),
            "endpoint": endpoint,
        },
    )

    add(
        "binding_target_matches_the_config",
        binding.get("status") == "bound"
        and binding.get("bay_id") == config.get("target_bay")
        and binding.get("slot_node_id") == config.get("target_slot_node")
        and binding.get("executable") is True,
        {
            "status": binding.get("status"),
            "bay_id": binding.get("bay_id"),
            "slot_node_id": binding.get("slot_node_id"),
        },
    )

    evidence_root = Path(args.evidence_root)
    add(
        "evidence_root_is_fresh",
        not evidence_root.exists(),
        {"path": str(evidence_root)},
    )
    session = str(args.session_id)
    reused = []
    for result_path in (REPO_ROOT / "docs/evidence/ab-02-02-05").glob(
        "**/result.json"
    ):
        try:
            if session in result_path.read_text(encoding="utf-8"):
                reused.append(str(result_path.relative_to(REPO_ROOT)))
        except OSError:
            continue
    add(
        "session_id_is_fresh",
        not reused,
        {"session_id": session, "existing_results": reused},
    )
    add(
        "kernel_host_exists",
        KERNEL_HOST.is_file(),
        {"path": str(KERNEL_HOST)},
    )

    stage_calls = {
        match.group(1): match.group(2)
        for match in re.finditer(
            r'_set_stage\(\s*"([A-Z_]+)"\s*,\s*completed=\[(.*?)\]',
            stage_chain_source,
            re.DOTALL,
        )
    }
    stage_checks = []
    for stage, previous in _STAGE_CHAIN:
        if previous is None:
            stage_checks.append({"stage": stage, "pass": True})
            continue
        completed = stage_calls.get(stage, "")
        stage_checks.append(
            {
                "stage": stage,
                "requires_completed": previous,
                "pass": previous in completed,
            }
        )
    add(
        "live_stage_chain_reaches_final_verification",
        all(item["pass"] for item in stage_checks),
        {"chain": stage_checks},
    )

    gates = (
        (
            "target_verification_failure_precedes_alignment",
            'if not verification.get("ok") or result_object is None:',
            '_set_stage(\n            "ALIGNMENT",\n            completed=[',
        ),
        (
            "alignment_failure_precedes_entry",
            'if not alignment_run.get("ok"):',
            '_set_stage(\n            "ENTRY",\n            completed=[',
        ),
        (
            "entry_failure_precedes_pose_refinement",
            "if not final_verification.completed:",
            '_set_stage(\n            "POSE_REFINEMENT",',
        ),
        (
            "refinement_failure_precedes_final_verification",
            "if not refine_ok:",
            '_set_stage(\n            "FINAL_VERIFICATION",',
        ),
    )
    gate_checks = []
    for name, failure_marker, next_stage in gates:
        failure_index = stage_chain_source.find(failure_marker)
        next_index = stage_chain_source.find(next_stage)
        gate_checks.append(
            {
                "name": name,
                "failure_marker_found": failure_index >= 0,
                "next_stage_found": next_index >= 0,
                "pass": 0 <= failure_index < next_index,
            }
        )
    add(
        "safe_stop_gates_precede_the_next_stage",
        all(item["pass"] for item in gate_checks),
        {"gates": gate_checks},
    )

    return {
        "schema": "vln.ab02_02_06.preflight.v1",
        "generated_utc": datetime.now(timezone.utc).isoformat(),
        "read_only": True,
        "carla_connection": False,
        "vehicle_motion": False,
        "kernel_session_created": False,
        "plan_path": str(Path(args.plan).relative_to(REPO_ROOT)),
        "plan_sha256": hashlib.sha256(
            Path(args.plan).read_bytes()
        ).hexdigest(),
        "candidate_id": plan.candidate_id,
        "terminal_kind": plan.terminal_kind,
        "alignment_region_margin_m": margin_m,
        "checks": results,
        "ok": all(item["pass"] for item in results),
    }


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", default=str(DEFAULT_CONFIG))
    parser.add_argument("--binding", default=str(DEFAULT_BINDING))
    parser.add_argument("--plan", default=str(DEFAULT_PLAN))
    parser.add_argument("--evaluation", default=str(DEFAULT_EVALUATION))
    parser.add_argument("--endpoint-plan", default=str(DEFAULT_ENDPOINT_PLAN))
    parser.add_argument("--geometry-probe", default=str(DEFAULT_GEOMETRY_PROBE))
    parser.add_argument(
        "--evidence-root", default=str(DEFAULT_EVIDENCE_ROOT)
    )
    parser.add_argument("--session-id", default=DEFAULT_SESSION)
    parser.add_argument("--output-dir", default=str(DEFAULT_OUT))
    args = parser.parse_args(argv)

    source = LIVE_SCRIPT.read_text(encoding="utf-8")
    summary = _check(args, source)
    out_dir = Path(args.output_dir)
    _write(out_dir / "summary.json", summary)
    print(json.dumps(summary, indent=2, sort_keys=True, default=str))
    return 0 if summary["ok"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
