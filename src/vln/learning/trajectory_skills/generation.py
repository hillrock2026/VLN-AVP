"""Phase C: turn a validated discovery into a structured Skill candidate.

The generated artefact is declarative: a SkillContract specification, a
parameter-expression schema, applicability conditions, safety gates and full
evidence provenance. It contains no executable Python and no scene constants;
scene-dependent parameters are expressions over measured geometry and pose.
"""

from __future__ import annotations

import re
from typing import Any, Iterable, Mapping, Optional

from .schema import (
    DISCOVERY_ALGORITHM,
    DISCOVERY_ALGORITHM_VERSION,
    SCHEMA_CANDIDATE,
    canonical_json,
    median,
    sha256_payload,
    utc_now,
)

SKILL_ID = "vln.learned.entry.arc_straight_cusp"
SKILL_VERSION = "0.1.0"
INTERPRETER_REFERENCE = (
    "vln.learning.trajectory_skills.interpreter:instantiate_entry_maneuver_profile"
)

CAP_MEASURED_BAY_GEOMETRY = "measured_bay_geometry_available"
CAP_ENTRY_GEOMETRY_RESOLVED = "entry_geometry_resolved"
CAP_VEHICLE_PROFILE = "vehicle_footprint_known"
CAP_STAGING_POSE = "staging_pose_available"

PRODUCTION_SAFETY_GATES = {
    "position_tolerance_m": 0.25,
    "heading_tolerance_deg": 5.0,
    "boundary_clearance_m": 0.05,
    "obstacle_clearance_m": 0.20,
    "stop_speed_mps": 0.05,
    "route_deviation_m": 0.5,
    "coarse_speed_cap_mps": 0.35,
    "reverse_speed_cap_mps": 0.16,
    "forward_speed_cap_mps": 0.14,
}


def _metric_median(metrics: Iterable[Mapping[str, Any]], name: str) -> Optional[float]:
    values = [float(item[name]) for item in metrics if item.get(name) is not None]
    return median(values)


def _ratio_median(
    metrics: Iterable[Mapping[str, Any]], numerator: str, denominator: str = "initial_heading_offset_deg"
) -> Optional[float]:
    values = []
    for item in metrics:
        top = item.get(numerator)
        bottom = item.get(denominator)
        if top is None or bottom is None or abs(float(bottom)) < 1e-9:
            continue
        values.append(abs(float(top)) / abs(float(bottom)))
    return median(values)


def _round(value: Optional[float], digits: int = 4, default: float = 0.0) -> float:
    return default if value is None else round(float(value), digits)


def _parameter(
    *,
    name: str,
    unit: str,
    expr: str,
    minimum: float,
    maximum: float,
    learned: bool = True,
    safety_parameter: bool = False,
    evidence: Optional[Mapping[str, Any]] = None,
) -> dict:
    return {
        "name": name,
        "unit": unit,
        "expr": expr,
        "minimum": minimum,
        "maximum": maximum,
        "learned": learned,
        "safety_parameter": safety_parameter,
        "evidence": dict(evidence) if isinstance(evidence, Mapping) else None,
    }


def _applicability(conditions: list[dict]) -> dict:
    return {"conditions": conditions}


def _scan_for_scene_leaks(
    core: Mapping[str, Any], analyses: Iterable[Mapping[str, Any]]
) -> list[dict]:
    text = canonical_json(core)
    leaks: list[dict] = []
    identities = set()
    coordinates = set()
    for analysis in analyses:
        identity = analysis.get("target_identity")
        if isinstance(identity, str) and identity:
            identities.add(identity)
        scene_id = analysis.get("scene_id")
        if isinstance(scene_id, str) and scene_id:
            identities.add(scene_id)
        environment = analysis.get("environment") or {}
        geometry = (environment.get("geometry") or {}) if isinstance(environment.get("geometry"), Mapping) else {}
        values: list[Any] = []
        for pose_key in ("start_pose", "target_pose"):
            pose = environment.get(pose_key)
            if isinstance(pose, Mapping):
                values.extend([pose.get("x"), pose.get("y")])
        pose = (environment.get("target") or {}).get("pose") if isinstance(environment.get("target"), Mapping) else None
        if isinstance(pose, Mapping):
            values.extend([pose.get("x"), pose.get("y")])
        for key in ("center_xy_m", "mouth_center_xy_m"):
            point = geometry.get(key)
            if isinstance(point, (list, tuple)) and len(point) >= 2:
                values.extend(point[:2])
        for value in values:
            try:
                number = float(value)
            except (TypeError, ValueError):
                continue
            if abs(number) < 5.0:
                continue
            for digits in (1, 2, 3, 4):
                coordinates.add(f"{number:.{digits}f}")
    for token in sorted(identities):
        if len(token) < 6:
            continue
        if token in text:
            leaks.append({"kind": "scene_identity", "token": token})
    for token in sorted(coordinates):
        pattern = re.escape(token) + r"(?![\d])"
        if re.search(pattern, text):
            leaks.append({"kind": "absolute_coordinate_token", "token": token})
    for match in re.finditer(r"\bbay\s*[0-9]+\b", text, flags=re.IGNORECASE):
        leaks.append({"kind": "bay_id", "token": match.group(0)})
    return leaks


def generate_candidate(
    pattern: Mapping[str, Any],
    analyses: Iterable[Mapping[str, Any]],
) -> dict:
    analysis_list = list(analyses)
    metrics = [
        item
        for item in pattern.get("supported_metrics", [])
        if isinstance(item, Mapping)
    ]
    envelopes = pattern.get("envelopes", {})
    arc1_fraction = _round(_ratio_median(metrics, "arc1_turn_deg"), 4, 0.36)
    arc2_fraction = _round(_ratio_median(metrics, "arc2_turn_deg"), 4, 0.50)
    arc1_length = _round(_metric_median(metrics, "arc1_length_m"), 2, 4.04)
    arc2_length = _round(_metric_median(metrics, "arc2_length_m"), 2, 3.89)
    reverse_cap = _round(
        (max(
            (
                float(item["terminal_reverse_max_m"])
                for item in metrics
                if item.get("terminal_reverse_max_m") is not None
            ),
            default=2.40,
        )
        + 0.10),
        2,
    )
    forward_ratio = _round(
        _metric_median(metrics, "terminal_forward_max_m") / 5.5
        if _metric_median(metrics, "terminal_forward_max_m") is not None
        else 0.43,
        3,
        0.45,
    )
    second_cap = _round(min(1.90, max(reverse_cap * 0.78, 0.40)), 2, 1.90)
    observed_reverse_speed = _round(
        max(
            (
                float(item["terminal_reverse_max_speed_mps"])
                for item in metrics
                if item.get("terminal_reverse_max_speed_mps") is not None
            ),
            default=0.20,
        ),
        3,
        0.20,
    )
    observed_forward_speed = _round(
        max(
            (
                float(item["terminal_forward_max_speed_mps"])
                for item in metrics
                if item.get("terminal_forward_max_speed_mps") is not None
            ),
            default=0.18,
        ),
        3,
        0.18,
    )
    max_reverse_strokes = int(
        max(
            (
                len(item["terminal_reverse_lengths_m"])
                for item in metrics
                if isinstance(item.get("terminal_reverse_lengths_m"), list)
            ),
            default=2,
        )
    )
    max_forward_strokes = int(
        max(
            (
                len(item["terminal_forward_lengths_m"])
                for item in metrics
                if isinstance(item.get("terminal_forward_lengths_m"), list)
            ),
            default=2,
        )
    )
    max_reverse_strokes = max(1, min(max_reverse_strokes, 2))
    max_forward_strokes = max(1, min(max_forward_strokes, 2))

    parameter_schema = [
        _parameter(
            name="entry_depth_fraction",
            unit="ratio",
            expr="entry_depth_fraction",
            minimum=0.30,
            maximum=0.75,
            evidence=envelopes.get("entry_depth_fraction"),
        ),
        _parameter(
            name="entry_depth_m",
            unit="m",
            expr="bay_depth_m * entry_depth_fraction",
            minimum=0.5,
            maximum=20.0,
            evidence=envelopes.get("entry_depth_fraction"),
        ),
        _parameter(
            name="arc1_turn_deg",
            unit="deg",
            expr=f"abs(initial_heading_offset_deg) * {arc1_fraction}",
            minimum=10.0,
            maximum=60.0,
            evidence=envelopes.get("arc1_turn_deg"),
        ),
        _parameter(
            name="arc2_turn_deg",
            unit="deg",
            expr=f"abs(initial_heading_offset_deg) * {arc2_fraction}",
            minimum=10.0,
            maximum=70.0,
            evidence=envelopes.get("arc2_turn_deg"),
        ),
        _parameter(
            name="arc1_length_m",
            unit="m",
            expr=f"{arc1_length}",
            minimum=1.5,
            maximum=6.0,
            evidence=envelopes.get("arc1_length_m"),
        ),
        _parameter(
            name="arc2_length_m",
            unit="m",
            expr=f"{arc2_length}",
            minimum=1.5,
            maximum=6.5,
            evidence=envelopes.get("arc2_length_m"),
        ),
        _parameter(
            name="coarse_turn_deg",
            unit="deg",
            expr="arc1_turn_deg + arc2_turn_deg",
            minimum=30.0,
            maximum=110.0,
            evidence=envelopes.get("coarse_turn_deg"),
        ),
        _parameter(
            name="coarse_path_length_m",
            unit="m",
            expr="arc1_length_m + arc2_length_m",
            minimum=3.0,
            maximum=12.0,
            evidence=envelopes.get("coarse_path_length_m"),
        ),
        _parameter(
            name="expected_terminal_turn_deg",
            unit="deg",
            expr="max(0, abs(initial_heading_offset_deg) - coarse_turn_deg)",
            minimum=0.0,
            maximum=40.0,
        ),
        _parameter(
            name="reverse_stroke_cap_m",
            unit="m",
            expr=f"min({reverse_cap}, max(0.40, entry_depth_m - vehicle_half_length_m))",
            minimum=0.3,
            maximum=3.2,
            evidence=envelopes.get("terminal_reverse_max_m"),
        ),
        _parameter(
            name="forward_stroke_cap_m",
            unit="m",
            expr=f"min(3.20, max(0.50, entry_depth_m * {forward_ratio}))",
            minimum=0.3,
            maximum=3.2,
            evidence=envelopes.get("terminal_forward_max_m"),
        ),
        _parameter(
            name="second_reverse_cap_m",
            unit="m",
            expr=f"min({second_cap}, reverse_stroke_cap_m * 0.78)",
            minimum=0.2,
            maximum=2.2,
        ),
        _parameter(
            name="second_forward_cap_m",
            unit="m",
            expr=f"min({second_cap}, forward_stroke_cap_m * 0.78)",
            minimum=0.2,
            maximum=2.2,
        ),
        _parameter(
            name="max_reverse_strokes",
            unit="count",
            expr=f"{max_reverse_strokes}",
            minimum=1,
            maximum=2,
            learned=True,
        ),
        _parameter(
            name="max_forward_cusp_strokes",
            unit="count",
            expr=f"{max_forward_strokes}",
            minimum=1,
            maximum=2,
            learned=True,
        ),
        _parameter(
            name="coarse_speed_cap_mps",
            unit="m/s",
            expr=f"{PRODUCTION_SAFETY_GATES['coarse_speed_cap_mps']}",
            minimum=0.0,
            maximum=PRODUCTION_SAFETY_GATES["coarse_speed_cap_mps"],
            learned=False,
            safety_parameter=True,
            evidence=envelopes.get("coarse_max_speed_mps"),
        ),
        _parameter(
            name="reverse_speed_cap_mps",
            unit="m/s",
            expr=f"{PRODUCTION_SAFETY_GATES['reverse_speed_cap_mps']}",
            minimum=0.0,
            maximum=PRODUCTION_SAFETY_GATES["reverse_speed_cap_mps"],
            learned=False,
            safety_parameter=True,
            evidence=envelopes.get("terminal_reverse_max_speed_mps"),
        ),
        _parameter(
            name="forward_speed_cap_mps",
            unit="m/s",
            expr=f"{PRODUCTION_SAFETY_GATES['forward_speed_cap_mps']}",
            minimum=0.0,
            maximum=PRODUCTION_SAFETY_GATES["forward_speed_cap_mps"],
            learned=False,
            safety_parameter=True,
            evidence=envelopes.get("terminal_forward_max_speed_mps"),
        ),
        _parameter(
            name="final_heading_tolerance_deg",
            unit="deg",
            expr=f"{PRODUCTION_SAFETY_GATES['heading_tolerance_deg']}",
            minimum=0.0,
            maximum=PRODUCTION_SAFETY_GATES["heading_tolerance_deg"],
            learned=False,
            safety_parameter=True,
        ),
        _parameter(
            name="final_position_tolerance_m",
            unit="m",
            expr=f"{PRODUCTION_SAFETY_GATES['position_tolerance_m']}",
            minimum=0.0,
            maximum=PRODUCTION_SAFETY_GATES["position_tolerance_m"],
            learned=False,
            safety_parameter=True,
        ),
        _parameter(
            name="min_boundary_clearance_m",
            unit="m",
            expr=f"{PRODUCTION_SAFETY_GATES['boundary_clearance_m']}",
            minimum=0.0,
            maximum=PRODUCTION_SAFETY_GATES["boundary_clearance_m"],
            learned=False,
            safety_parameter=True,
        ),
        _parameter(
            name="min_obstacle_clearance_m",
            unit="m",
            expr=f"{PRODUCTION_SAFETY_GATES['obstacle_clearance_m']}",
            minimum=0.0,
            maximum=PRODUCTION_SAFETY_GATES["obstacle_clearance_m"],
            learned=False,
            safety_parameter=True,
        ),
        _parameter(
            name="observed_reverse_peak_mps",
            unit="m/s",
            expr=f"{observed_reverse_speed}",
            minimum=0.0,
            maximum=0.40,
            learned=True,
            evidence=envelopes.get("terminal_reverse_max_speed_mps"),
        ),
        _parameter(
            name="observed_forward_peak_mps",
            unit="m/s",
            expr=f"{observed_forward_speed}",
            minimum=0.0,
            maximum=0.40,
            learned=True,
            evidence=envelopes.get("terminal_forward_max_speed_mps"),
        ),
    ]

    applicability = _applicability(
        [
            {
                "code": "BAY_WIDTH_FITS",
                "expr": "bay_width_m >= vehicle_width_m + 0.40",
                "requires": ["bay_width_m", "vehicle_width_m"],
                "description": "Bay width leaves a 0.20 m body-side engineering margin.",
            },
            {
                "code": "BAY_DEPTH_FITS",
                "expr": "bay_depth_m >= vehicle_length_m + 0.80",
                "requires": ["bay_depth_m", "vehicle_length_m"],
                "description": "Bay depth accommodates the footprint plus entry depth.",
            },
            {
                "code": "ENTRY_DEPTH_FITS",
                "expr": "entry_depth_m >= vehicle_half_length_m + 0.60",
                "requires": ["entry_depth_m", "vehicle_half_length_m"],
                "description": "Target pose is at least half a vehicle plus margin into the bay.",
            },
            {
                "code": "ENTRY_HEADING_COMPATIBLE",
                "expr": "abs(wrap180(target_heading_deg - entry_heading_deg)) <= 10",
                "requires": ["target_heading_deg", "entry_heading_deg"],
                "description": "Approved entry direction matches the measured bay axis.",
            },
            {
                "code": "PERPENDICULAR_STAGING_HEADING",
                "expr": "abs(initial_heading_offset_deg) >= 60 and abs(initial_heading_offset_deg) <= 120",
                "requires": ["initial_heading_offset_deg"],
                "description": "The learned maneuver covers an approximately perpendicular aisle approach.",
            },
            {
                "code": "STAGING_WITHIN_LATERAL_ENVELOPE",
                "expr": "staging_lateral_offset_m >= 0 and staging_lateral_offset_m <= bay_width_m + 3.50",
                "requires": ["staging_lateral_offset_m", "bay_width_m"],
                "description": "Staging pose is inside the lateral envelope observed for this maneuver family.",
            },
            {
                "code": "ENTRY_DEPTH_FRACTION_IN_ENVELOPE",
                "expr": "entry_depth_fraction >= 0.45 and entry_depth_fraction <= 0.60",
                "requires": ["entry_depth_fraction"],
                "description": "Target depth fraction stays inside the observed entry envelope.",
            },
        ]
    )

    safety_gates = {
        name: {
            "value": value,
            "source": "existing production route/gate policy",
            "learned": False,
            "relaxed": False,
        }
        for name, value in PRODUCTION_SAFETY_GATES.items()
    }

    maneuver_spec = {
        "schema": "vln.learning.entry_maneuver_spec.v1",
        "skill_id": SKILL_ID,
        "version": SKILL_VERSION,
        "parameter_schema": parameter_schema,
        "applicability": applicability,
        "safety_gates": safety_gates,
        "discovery": {
            "algorithm": DISCOVERY_ALGORITHM,
            "algorithm_version": DISCOVERY_ALGORITHM_VERSION,
            "pattern_id": pattern.get("pattern_id"),
            "input_sha256": sha256_payload(
                {
                    "pattern_id": pattern.get("pattern_id"),
                    "envelopes": envelopes,
                }
            ),
        },
        "interpretation": {
            "interpreter": INTERPRETER_REFERENCE,
            "language": "whitelisted arithmetic/comparison expressions",
            "arbitrary_code": False,
        },
    }

    contract_spec = {
        "skill_id": SKILL_ID,
        "name": "Perpendicular bay nose-in entry with cusp terminal alignment",
        "version": SKILL_VERSION,
        "description": (
            "Plan a two-stroke forward turn into a perpendicular parking bay, "
            "followed by bounded alternating reverse/forward cusps that converge "
            "on the target pose. Parameters are expressions over measured bay "
            "geometry, staging pose and vehicle footprint."
        ),
        "input_schema": [
            {
                "name": "bay_geometry",
                "type": "bay_geometry",
                "required": True,
                "description": "Measured bay width, depth, axis and entry depth.",
            },
            {
                "name": "staging_pose",
                "type": "pose",
                "required": True,
                "description": "Measured pre-entry vehicle pose.",
            },
            {
                "name": "vehicle",
                "type": "vehicle_profile",
                "required": True,
                "description": "Measured vehicle footprint.",
            },
            {
                "name": "maneuver_spec",
                "type": "object",
                "required": True,
                "description": "Generated declarative maneuver specification.",
            },
            {
                "name": "approach_context",
                "type": "object",
                "required": False,
                "description": "Optional additional measured context.",
            },
        ],
        "output_schema": [
            {
                "name": "entry_maneuver_profile",
                "type": "entry_maneuver_profile",
                "required": True,
                "description": "Resolved maneuver profile, phases and safety gates.",
            },
            {
                "name": "profile_summary",
                "type": "object",
                "required": True,
                "description": "Resolution status, evidence gaps and gate checks.",
            },
        ],
        "preconditions": [
            {"code": "measured_bay_geometry_available", "description": "Bay geometry comes from measurement, not a bay ID."},
            {"code": "entry_geometry_resolved", "description": "An approved entry direction/face exists."},
            {"code": "vehicle_footprint_known", "description": "Vehicle length and width are measured."},
            {"code": "staging_pose_available", "description": "A measured pre-entry pose exists."},
        ],
        "postconditions": [
            {"code": "entry_depth_within_bay", "description": "Resolved target depth stays inside the measured bay."},
            {"code": "maneuver_matches_heading_offset", "description": "Coarse turn follows the measured heading offset."},
            {"code": "safety_gates_preserved", "description": "Existing clearance and speed gates are unchanged."},
            {"code": "no_absolute_coordinates", "description": "No scene coordinate is embedded in the candidate."},
        ],
        "failure_states": [
            "OK",
            "UNKNOWN",
            "INFEASIBLE",
            "PENDING_EVIDENCE",
            "INVALID_INPUT",
            "EXECUTION_FAILED",
        ],
        "required_capabilities": [
            CAP_MEASURED_BAY_GEOMETRY,
            CAP_ENTRY_GEOMETRY_RESOLVED,
            CAP_VEHICLE_PROFILE,
            CAP_STAGING_POSE,
        ],
        "execution_mode": "compute",
        "status": "implemented",
        "existing_stage": "planning",
        "terminal_role": "none",
        "kernel_capability": None,
        "implementation_reference": INTERPRETER_REFERENCE,
        "metadata": {
            "learning": {
                "algorithm": DISCOVERY_ALGORITHM,
                "algorithm_version": DISCOVERY_ALGORITHM_VERSION,
                "pattern_id": pattern.get("pattern_id"),
                "production_authorized": False,
                "interprets_generated_code": False,
            },
            "maneuver_spec": maneuver_spec,
            "context_bindings": {
                "bay_geometry": "scene.bay_geometry",
                "staging_pose": "scene.staging_pose",
                "vehicle": "scene.vehicle",
                "approach_context": "scene.approach_context",
            },
            "note": (
                "Compute-only planning skill. It never requests motion; the "
                "existing entry stage and Agent-Kernel remain the only motion "
                "authority."
            ),
        },
    }

    core = {
        "contract_spec": contract_spec,
        "maneuver_spec": maneuver_spec,
        "parameter_schema": parameter_schema,
        "applicability": applicability,
        "safety_gates": safety_gates,
        "evidence_envelope": envelopes,
    }
    leaks = _scan_for_scene_leaks(core, analysis_list)
    candidate = {
        "schema": SCHEMA_CANDIDATE,
        "created_at_utc": utc_now(),
        "skill_id": SKILL_ID,
        "version": SKILL_VERSION,
        "name": contract_spec["name"],
        "semantic_purpose": contract_spec["description"],
        "state_at_generation": "DISCOVERED",
        "production_authorized": False,
        "contract_spec": contract_spec,
        "maneuver_spec": maneuver_spec,
        "parameter_schema": parameter_schema,
        "derivations": {
            item["name"]: item["expr"] for item in parameter_schema
        },
        "applicability": applicability,
        "safety_gates": safety_gates,
        "evidence_envelope": envelopes,
        "source_pattern_id": pattern.get("pattern_id"),
        "source_episodes": sorted(pattern.get("support", {}).get("source_episode_ids", [])),
        "source_clusters": sorted(pattern.get("support", {}).get("source_cluster_ids", [])),
        "source_scene_groups": sorted(pattern.get("support", {}).get("scene_groups", [])),
        "discovery": {
            "algorithm": DISCOVERY_ALGORITHM,
            "algorithm_version": DISCOVERY_ALGORITHM_VERSION,
            "pattern_id": pattern.get("pattern_id"),
            "signatures": list(pattern.get("signatures", [])),
            "support": dict(pattern.get("support", {})),
        },
        "safety_scan": {
            "ok": not leaks,
            "leaks": leaks,
            "scanned_sections": [
                "contract_spec",
                "maneuver_spec",
                "parameter_schema",
                "applicability",
                "safety_gates",
                "evidence_envelope",
            ],
        },
        "limitations": [
            "Learned from archived executions of one CARLA map and one perpendicular bay family.",
            "Held-out validation must use independent trajectories; replay-equivalent archives are clustered.",
            "No new vehicle motion is executed by this candidate.",
            "Observed terminal speed peaks exceed command caps because of control overshoot; production gates are unchanged.",
            "Production use remains blocked until a separately authorized real run and PRODUCTION_READY transition.",
        ],
    }
    candidate["candidate_sha256"] = sha256_payload(core)
    return candidate