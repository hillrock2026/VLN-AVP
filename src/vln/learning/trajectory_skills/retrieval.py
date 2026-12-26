"""Phase E: retrieve, instantiate and compose a learned Skill candidate.

Retrieval is evidence-first. It binds accepted learned contracts into a clone of
the existing :class:`~vln.skills.registry.SkillRegistry`, searches by output
type, evaluates declared applicability against *measured* scene evidence and
instantiates the parameter expressions with the trusted interpreter.

A successful result composes a planning-only SkillGraph: the learned profile
node is validated by the existing graph validator. The existing entry-motion
skill does not yet consume an ``entry_maneuver_profile`` port, so motion remains
blocked and no Kernel authorization is requested here.
"""

from __future__ import annotations

from pathlib import Path
from typing import Any, Mapping, Optional

from vln.skills.builtin import build_default_registry
from vln.skills.graph import InputBinding, SkillGraph, SkillNode
from vln.skills.registry import SkillRegistry
from vln.skills.validator import SkillGraphValidator

from .interpreter import (
    PROFILE_STATUS_INAPPLICABLE,
    PROFILE_STATUS_PENDING,
    PROFILE_STATUS_READY,
    PROFILE_STATUS_UNSAFE,
    build_variables,
    resolve_profile,
)
from .library import LearnedSkillLibrary
from .schema import (
    SCHEMA_COMPOSITION,
    SCHEMA_RETRIEVAL,
    as_float,
    heading_vector_deg,
    read_json,
    sha256_payload,
    utc_now,
)

CAPABILITY_EVIDENCE = (
    "measured_bay_geometry_available",
    "entry_geometry_resolved",
    "vehicle_footprint_known",
    "staging_pose_available",
)
DOWNSTREAM_CAPABILITY = "entry_motion_profile_adapter"


def _facts(evidence: Mapping[str, Any]) -> dict:
    facts = dict(evidence.get("facts") or {})
    return {name: facts.get(name, "UNKNOWN") for name in CAPABILITY_EVIDENCE}


def _geometry_from_points(
    *,
    polygon: Any,
    width: Any,
    depth: Any,
    heading: Any,
    target_pose: Any,
    mouth_segment: Any,
    center: Any,
    entry_heading: Any,
) -> Optional[dict]:
    heading_value = as_float(heading)
    if heading_value is None:
        if isinstance(target_pose, Mapping):
            heading_value = as_float(
                target_pose.get("yaw_deg", target_pose.get("heading_deg"))
            )
    width_value = as_float(width)
    depth_value = as_float(depth)
    points = []
    if isinstance(polygon, list):
        for item in polygon:
            if isinstance(item, (list, tuple)) and len(item) >= 2:
                x, y = as_float(item[0]), as_float(item[1])
                if x is not None and y is not None:
                    points.append((x, y))
    if points and heading_value is not None:
        hx, hy = heading_vector_deg(heading_value)
        along = [x * hx + y * hy for x, y in points]
        lateral = [x * (-hy) + y * (hx) for x, y in points]
        depth_value = depth_value or (max(along) - min(along))
        width_value = width_value or (max(lateral) - min(lateral))
        center_value = list(center) if isinstance(center, (list, tuple)) and len(center) >= 2 else [
            sum(x for x, _ in points) / len(points),
            sum(y for _, y in points) / len(points),
        ]
    else:
        center_value = list(center) if isinstance(center, (list, tuple)) and len(center) >= 2 else None
    target = None
    if isinstance(target_pose, Mapping):
        x = as_float(target_pose.get("x", target_pose.get("x_m")))
        y = as_float(target_pose.get("y", target_pose.get("y_m")))
        if x is not None and y is not None:
            target = {
                "x": x,
                "y": y,
                "yaw_deg": as_float(
                    target_pose.get("yaw_deg", target_pose.get("heading_deg", heading_value))
                ),
            }
    elif center_value is not None:
        target = {"x": center_value[0], "y": center_value[1], "yaw_deg": heading_value}
    mouth_center = None
    if isinstance(mouth_segment, list) and len(mouth_segment) >= 2:
        first, second = mouth_segment[0], mouth_segment[1]
        if (
            isinstance(first, (list, tuple))
            and isinstance(second, (list, tuple))
            and len(first) >= 2
            and len(second) >= 2
        ):
            mouth_center = [
                (as_float(first[0]) + as_float(second[0])) / 2.0,
                (as_float(first[1]) + as_float(second[1])) / 2.0,
            ]
    entry_depth = None
    if (
        target is not None
        and mouth_center is not None
        and heading_value is not None
    ):
        hx, hy = heading_vector_deg(heading_value)
        entry_depth = abs(
            (target["x"] * hx + target["y"] * hy)
            - (mouth_center[0] * hx + mouth_center[1] * hy)
        )
    if width_value is None or depth_value is None or heading_value is None:
        return None
    return {
        "width_m": width_value,
        "depth_m": depth_value,
        "heading_deg": heading_value,
        "entry_heading_deg": as_float(entry_heading) or heading_value,
        "center_xy_m": center_value,
        "mouth_center_xy_m": mouth_center,
        "target_pose": target,
        "entry_depth_m": entry_depth,
        "entry_depth_fraction": (
            entry_depth / depth_value if entry_depth is not None and depth_value else None
        ),
        "polygon": [[round(x, 6), round(y, 6)] for x, y in points] or None,
    }


def evidence_from_analysis(analysis: Mapping[str, Any]) -> dict:
    environment = analysis.get("environment") or {}
    geometry = {
        "width_m": environment.get("bay_width_m"),
        "depth_m": environment.get("bay_depth_m"),
        "heading_deg": environment.get("target_heading_deg"),
        "entry_heading_deg": environment.get("target_heading_deg"),
        "center_xy_m": environment.get("geometry_center_xy_m"),
        "mouth_center_xy_m": environment.get("mouth_center_xy_m"),
        "target_pose": environment.get("target_pose"),
        "entry_depth_m": (
            environment.get("bay_depth_m") * environment.get("entry_depth_fraction")
            if environment.get("bay_depth_m") is not None
            and environment.get("entry_depth_fraction") is not None
            else None
        ),
        "entry_depth_fraction": environment.get("entry_depth_fraction"),
    }
    vehicle = environment.get("vehicle")
    facts = {
        "measured_bay_geometry_available": "SATISFIED" if geometry["width_m"] and geometry["depth_m"] else "UNKNOWN",
        "entry_geometry_resolved": "SATISFIED",
        "vehicle_footprint_known": "SATISFIED" if vehicle else "UNKNOWN",
        "staging_pose_available": "SATISFIED" if environment.get("start_pose") else "UNKNOWN",
    }
    return {
        "scene_ref": analysis.get("episode_id"),
        "source_kind": "archived_episode",
        "bay_geometry": geometry,
        "staging_pose": environment.get("start_pose"),
        "vehicle": vehicle,
        "facts": facts,
        "actions": {
            "actions": [
                {"index": stroke["transaction_index"], "kind": stroke["kind"], "direction": stroke["direction"]}
                for stroke in analysis.get("strokes", [])
            ]
        },
        "outcome": analysis.get("outcome"),
    }


def _find_entry_plan(payload: Mapping[str, Any]) -> Mapping[str, Any]:
    for key in ("entry_face_plan", "entry_plan"):
        candidate = payload.get(key)
        if isinstance(candidate, Mapping):
            return candidate
    return {}


def _entry_resolved(entry_plan: Mapping[str, Any], slot: Mapping[str, Any]) -> bool:
    legal_ids = entry_plan.get("legal_face_ids")
    if isinstance(legal_ids, list) and legal_ids:
        return True
    if as_float(entry_plan.get("legal_direction_count")) not in (None, 0.0):
        return True
    if as_float(entry_plan.get("entry_candidate_count")) not in (None, 0.0):
        return True
    return str(slot.get("entry_status") or "") in {
        "ENTRY_PLAN_DERIVED",
        "ENTRY_RESOLVED",
        "READY",
    }


def measured_evidence(payload: Mapping[str, Any], *, scene_ref: str) -> dict:
    slot = payload.get("slot") if isinstance(payload.get("slot"), Mapping) else {}
    bay = payload.get("bay") if isinstance(payload.get("bay"), Mapping) else {}
    entry_plan = _find_entry_plan(payload)
    mouth_segment = slot.get("mouth_segment_m") or bay.get("mouth_segment_m")
    geometry = _geometry_from_points(
        polygon=slot.get("slot_polygon") or bay.get("slot_polygon"),
        width=slot.get("width_m") or bay.get("width_m"),
        depth=slot.get("depth_m") or bay.get("depth_m"),
        heading=slot.get("heading_deg", bay.get("heading_deg")),
        target_pose=bay.get("target_pose") or slot.get("target_pose"),
        mouth_segment=mouth_segment,
        center=slot.get("center_xy_m") or bay.get("center_xy_m"),
        entry_heading=(
            entry_plan.get("faces", [{}])[0].get("entry_heading_deg")
            if isinstance(entry_plan.get("faces"), list) and entry_plan.get("faces")
            and isinstance(entry_plan["faces"][0], Mapping)
            else None
        ),
    )
    footprint = bay.get("footprint") if isinstance(bay.get("footprint"), Mapping) else None
    resolved = _entry_resolved(entry_plan, slot)
    facts = {
        "measured_bay_geometry_available": (
            "SATISFIED"
            if geometry is not None
            and str(slot.get("geometry_status") or bay.get("geometry_status") or "").startswith("MEASURED")
            else "UNKNOWN"
        ),
        "entry_geometry_resolved": "SATISFIED" if resolved else "UNSATISFIED",
        "vehicle_footprint_known": "SATISFIED" if footprint else "UNKNOWN",
        "staging_pose_available": "UNKNOWN",
    }
    return {
        "scene_ref": scene_ref,
        "source_kind": "measured_static_record",
        "bay_geometry": geometry,
        "staging_pose": None,
        "vehicle": footprint,
        "facts": facts,
        "geometry_status": slot.get("geometry_status") or bay.get("geometry_status"),
        "occupancy_status": slot.get("occupancy_status"),
        "entry_status": slot.get("entry_status"),
        "entry_plan": {
            "legal_face_ids": entry_plan.get("legal_face_ids"),
            "legal_direction_count": entry_plan.get("legal_direction_count"),
            "entry_candidate_count": entry_plan.get("entry_candidate_count"),
        },
        "production_eligible": payload.get("production_eligible"),
        "data_class": payload.get("data_class"),
        "notes": [
            "A measured static record is geometry evidence, not trusted occupancy or motion evidence."
        ],
    }


def attach_staging_record(
    evidence: dict,
    staging_record: str | Path,
    *,
    staging_key: str = "live_start_pose",
) -> dict:
    """Attach a measured live ego pose only when the source run was read-only."""

    path = Path(staging_record)
    payload = read_json(path)
    if not isinstance(payload, Mapping):
        return evidence
    read_only = payload.get("read_only_capture")
    control = payload.get("vehicle_control_applied")
    if read_only is not True or control is not False:
        evidence = dict(evidence)
        evidence["staging_note"] = (
            "staging record rejected: source run was not read-only/no-control"
        )
        return evidence
    pose = payload.get(staging_key)
    if not isinstance(pose, Mapping):
        return evidence
    x = as_float(pose.get("x"))
    y = as_float(pose.get("y"))
    yaw = as_float(pose.get("yaw_deg", pose.get("heading_deg", pose.get("yaw"))))
    if x is None or y is None or yaw is None:
        return evidence
    evidence = dict(evidence)
    evidence["staging_pose"] = {
        "x": x,
        "y": y,
        "z": as_float(pose.get("z")),
        "yaw_deg": yaw,
    }
    evidence["facts"] = dict(evidence.get("facts") or {})
    evidence["facts"]["staging_pose_available"] = "SATISFIED"
    evidence["staging_provenance"] = {
        "source_ref": path.as_posix(),
        "task_id": payload.get("task_id"),
        "read_only_capture": True,
        "vehicle_control_applied": False,
        "taichu_called": payload.get("taichu_called"),
        "kernel_session": payload.get("kernel_session"),
        "frame": pose.get("frame"),
        "captured_at_utc": pose.get("captured_at_utc"),
        "source": pose.get("source"),
        "key": staging_key,
    }
    return evidence


def load_measured_evidence(
    path: str | Path,
    *,
    staging_record: str | Path | None = None,
    staging_key: str = "live_start_pose",
) -> dict:
    source = Path(path)
    if source.is_dir():
        parts = {}
        for name in ("derived_slot.json", "bay_geometry.json", "entry_plan.json"):
            payload = read_json(source / name)
            if isinstance(payload, Mapping):
                parts[name] = payload
        if not parts:
            raise ValueError(f"no measured geometry JSON under {source}")
        merged: dict = {}
        merged.update(parts.get("bay_geometry.json", {}))
        if isinstance(parts.get("derived_slot.json"), Mapping):
            merged["slot"] = parts["derived_slot.json"]
        if isinstance(parts.get("entry_plan.json"), Mapping):
            merged["entry_plan"] = parts["entry_plan.json"]
        evidence = measured_evidence(merged, scene_ref=source.as_posix())
    else:
        payload = read_json(source)
        if not isinstance(payload, Mapping):
            raise ValueError(f"not a JSON record: {source}")
        evidence = measured_evidence(payload, scene_ref=source.as_posix())
    if staging_record is not None:
        evidence = attach_staging_record(
            evidence,
            staging_record,
            staging_key=staging_key,
        )
    return evidence


def _status_priority(status: str) -> int:
    return {
        PROFILE_STATUS_READY: 0,
        PROFILE_STATUS_PENDING: 1,
        PROFILE_STATUS_INAPPLICABLE: 2,
        "BLOCKED": 3,
        PROFILE_STATUS_UNSAFE: 4,
    }.get(status, 5)


def retrieve(
    library: LearnedSkillLibrary,
    evidence: Mapping[str, Any],
    *,
    base_registry: Optional[SkillRegistry] = None,
) -> dict:
    registry = library.bind_into(
        base_registry or build_default_registry(),
        states=("ACCEPTED", "PRODUCTION_READY"),
    )
    output_type = "entry_maneuver_profile"
    discovered = registry.query(output_type=output_type)
    facts = _facts(evidence)
    attempts = []
    for contract in discovered:
        entry = next(
            (
                item
                for item in library.entries()
                if item["skill_id"] == contract.skill_id
                and item["version"] == contract.version
            ),
            None,
        )
        if entry is None:
            continue
        candidate = entry["candidate"]
        variables = build_variables(
            bay_geometry=evidence.get("bay_geometry"),
            staging_pose=evidence.get("staging_pose"),
            vehicle=evidence.get("vehicle"),
            approach_context=evidence.get("approach_context"),
        )
        resolution = resolve_profile(candidate["maneuver_spec"], variables)
        missing_capabilities = [
            capability
            for capability in contract.required_capabilities
            if facts.get(capability) != "SATISFIED"
        ]
        status = resolution["status"]
        if "entry_geometry_resolved" in missing_capabilities:
            status = "BLOCKED"
        elif missing_capabilities:
            status = PROFILE_STATUS_PENDING
        if status == "BLOCKED":
            reasons = ["ENTRY_GEOMETRY_UNRESOLVED"]
        elif missing_capabilities:
            reasons = [
                f"MISSING_CAPABILITY:{capability}" for capability in missing_capabilities
            ]
        elif resolution["status"] == PROFILE_STATUS_INAPPLICABLE:
            reasons = [
                f"INAPPLICABLE:{code}"
                for code in resolution["inapplicable_conditions"]
            ]
        elif resolution["status"] == PROFILE_STATUS_PENDING:
            reasons = [
                f"MISSING_EVIDENCE:{name}" for name in resolution["missing_evidence"]
            ] + [
                f"MISSING_PARAMETER:{name}" for name in resolution["missing_parameters"]
            ]
        elif resolution["status"] == PROFILE_STATUS_READY:
            reasons = []
        else:
            reasons = [resolution["status"]]
        attempts.append(
            {
                "skill_id": contract.skill_id,
                "version": contract.version,
                "library_state": entry["state"],
                "candidate_sha256": entry["candidate_sha256"],
                "contract_manifest": contract.to_manifest(),
                "contract_spec": candidate["contract_spec"],
                "maneuver_spec": candidate["maneuver_spec"],
                "status": status,
                "reasons": reasons,
                "missing_capabilities": missing_capabilities,
                "missing_evidence": resolution["missing_evidence"],
                "missing_parameters": resolution["missing_parameters"],
                "inapplicable_conditions": resolution["inapplicable_conditions"],
                "parameters": resolution["parameters"],
                "parameter_details": resolution["parameter_details"],
                "profile": resolution["profile"],
                "evidence_variables": resolution["variables"],
                "safety_gate_mismatches": resolution["gate_mismatches"],
            }
        )
    if not attempts:
        selected = None
        overall = "BLOCKED"
        reasons = ["NO_ACCEPTED_LEARNED_SKILL"]
        missing_capabilities = [DOWNSTREAM_CAPABILITY]
    else:
        attempts.sort(key=lambda item: (_status_priority(item["status"]), item["skill_id"]))
        ready = [item for item in attempts if item["status"] == PROFILE_STATUS_READY]
        selected = ready[0] if len(ready) == 1 else (attempts[0] if not ready else None)
        if len(ready) > 1:
            overall = "AMBIGUOUS"
            reasons = ["MULTIPLE_READY_LEARNED_SKILLS"]
        elif ready:
            overall = PROFILE_STATUS_READY
            reasons = []
        else:
            overall = attempts[0]["status"]
            reasons = list(attempts[0]["reasons"])
        missing_capabilities = (
            list(selected["missing_capabilities"]) if selected is not None else []
        )
    blockers = [
        "production motion is not authorized by this offline retrieval",
        f"no production consumer for output type {output_type}",
        "existing entry-motion contract does not declare an entry_maneuver_profile input",
    ]
    return {
        "schema": SCHEMA_RETRIEVAL,
        "created_at_utc": utc_now(),
        "scene_ref": evidence.get("scene_ref"),
        "evidence_facts": facts,
        "evidence": {
            key: evidence.get(key)
            for key in (
                "source_kind",
                "geometry_status",
                "occupancy_status",
                "entry_status",
                "entry_plan",
                "production_eligible",
                "data_class",
                "notes",
            )
            if key in evidence
        },
        "query": {"output_type": output_type, "states": ["ACCEPTED", "PRODUCTION_READY"]},
        "status": overall,
        "reasons": reasons,
        "selected": selected,
        "attempts": attempts,
        "missing_capabilities": missing_capabilities,
        "missing_evidence": [] if selected is None else selected["missing_evidence"],
        "motion_authorized": False,
        "production_execution_allowed": False,
        "blockers": blockers,
        "retrieval_sha256": sha256_payload(
            {
                "scene_ref": evidence.get("scene_ref"),
                "status": overall,
                "selected": None
                if selected is None
                else {
                    "skill_id": selected["skill_id"],
                    "version": selected["version"],
                    "candidate_sha256": selected["candidate_sha256"],
                },
                "parameters": None if selected is None else selected["parameters"],
            }
        ),
    }


def compose_planning_graph(
    retrieval: Mapping[str, Any],
    library: LearnedSkillLibrary,
    *,
    task_id: str = "learned-entry-profile",
    scene_id: Optional[str] = None,
    base_registry: Optional[SkillRegistry] = None,
) -> dict:
    selected = retrieval.get("selected")
    if not isinstance(selected, Mapping) or retrieval.get("status") != PROFILE_STATUS_READY:
        return {
            "schema": SCHEMA_COMPOSITION,
            "created_at_utc": utc_now(),
            "status": "NOT_COMPOSED",
            "reason": f"retrieval status is {retrieval.get('status')}",
            "graph_valid": False,
            "motion_authorized": False,
        }
    entry = library.get(str(selected["skill_id"]), str(selected["version"]))
    contract = library.contract(entry)
    base = base_registry or build_default_registry()
    registry = base.clone()
    if contract.skill_id in registry:
        raise RuntimeError(f"learned skill {contract.skill_id} collides with a production skill")
    registry.register(contract)
    node = SkillNode(
        node_id="instantiate_entry_maneuver",
        skill_id=contract.skill_id,
        skill_version=contract.version,
        inputs=(
            InputBinding.from_context("bay_geometry", "scene.bay_geometry"),
            InputBinding.from_context("staging_pose", "scene.staging_pose"),
            InputBinding.from_context("vehicle", "scene.vehicle"),
            InputBinding.literal("maneuver_spec", selected["maneuver_spec"]),
        ),
        rationale="Instantiate the learned entry profile from measured scene evidence.",
        metadata={
            "learned_skill": True,
            "candidate_sha256": selected.get("candidate_sha256"),
            "planning_only": True,
        },
    )
    graph_id = "lg-" + sha256_payload(
        {"skill": contract.skill_id, "version": contract.version, "scene": scene_id}
    )[:20]
    graph = SkillGraph(
        graph_id=graph_id,
        task_id=task_id,
        scene_id=scene_id or str(retrieval.get("scene_ref") or "scene"),
        nodes=(node,),
        entry_node_ids=(node.node_id,),
        terminal_node_ids=(node.node_id,),
        metadata={
            "purpose": "learned_entry_profile_planning_only",
            "kernel_authorization_granted": False,
            "production_motion_authorized": False,
            "learned_skill_key": entry["key"],
        },
    )
    context_types = {
        "scene.bay_geometry": "bay_geometry",
        "scene.staging_pose": "pose",
        "scene.vehicle": "vehicle_profile",
        "scene.approach_context": "object",
    }
    facts = {
        precondition.code: "SATISFIED"
        for precondition in contract.preconditions
    }
    validator = SkillGraphValidator(
        registry,
        context_types=context_types,
        facts=facts,
        require_executable=True,
        require_completion_gate=False,
    )
    result = validator.validate(graph)
    return {
        "schema": SCHEMA_COMPOSITION,
        "created_at_utc": utc_now(),
        "status": "PLANNING_GRAPH_VALIDATED" if result.ok else "PLANNING_GRAPH_INVALID",
        "graph": graph.to_dict(),
        "graph_id": graph.graph_id,
        "graph_sha256": graph.fingerprint(),
        "validation": result.to_dict(),
        "graph_valid": result.ok,
        "execution_ready": result.execution_ready,
        "profile_node_ready": result.node_statuses.get(node.node_id),
        "motion_authorized": False,
        "production_execution_allowed": False,
        "downstream": {
            "required_capability": DOWNSTREAM_CAPABILITY,
            "status": "MISSING",
            "reason": (
                "The production entry-motion contract consumes bound paths/poses, "
                "not an entry_maneuver_profile. Wiring it is a production change "
                "and is intentionally out of scope for this learning increment."
            ),
        },
        "blockers": list(retrieval.get("blockers") or []),
        "composition_sha256": sha256_payload(
            {
                "graph_sha256": graph.fingerprint(),
                "validation_ok": result.ok,
                "node": node.node_id,
            }
        ),
    }