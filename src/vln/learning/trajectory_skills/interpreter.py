"""Trusted interpreter for generated entry-maneuver specifications.

The generated artefact is data: parameter expressions, applicability
conditions and safety gates. This module is the only code that evaluates it.
It is fixed, reviewed code shared by every learned candidate, so a new candidate
never executes arbitrary generated Python.

It only plans a profile. It does not import CARLA, create a session, request a
motion permit or move a vehicle.
"""

from __future__ import annotations

import math
from typing import Any, Mapping, Optional

from vln.skills.contract import FailureState

from .expressions import ExpressionError, MissingVariable, evaluate_condition, evaluate_expression
from .schema import as_float, heading_vector_deg, wrap_deg

PROFILE_SCHEMA = "vln.learning.entry_maneuver_profile.v1"
PROFILE_STATUS_READY = "READY"
PROFILE_STATUS_PENDING = "PENDING_EVIDENCE"
PROFILE_STATUS_INAPPLICABLE = "INAPPLICABLE"
PROFILE_STATUS_UNSAFE = "UNSAFE_SPEC"


def _pose_payload(value: Any) -> Optional[dict]:
    if not isinstance(value, Mapping):
        return None
    x = as_float(value.get("x", value.get("x_m")))
    y = as_float(value.get("y", value.get("y_m")))
    yaw = as_float(value.get("yaw_deg", value.get("heading_deg", value.get("yaw"))))
    if x is None or y is None:
        return None
    return {"x": x, "y": y, "yaw_deg": yaw}


def _geometry_payload(value: Any) -> dict:
    geometry = dict(value) if isinstance(value, Mapping) else {}
    width = as_float(geometry.get("width_m"))
    depth = as_float(geometry.get("depth_m"))
    heading = as_float(geometry.get("heading_deg", geometry.get("target_heading_deg")))
    entry_depth = as_float(geometry.get("entry_depth_m"))
    center = geometry.get("center_xy_m")
    mouth = geometry.get("mouth_center_xy_m")
    lateral_axis = geometry.get("lateral_axis")
    target_pose = _pose_payload(geometry.get("target_pose"))
    if heading is None and target_pose is not None:
        heading = target_pose.get("yaw_deg")
    if (entry_depth is None or center is None or mouth is None) and isinstance(
        geometry.get("polygon"), list
    ):
        polygon = geometry["polygon"]
        points = [
            (as_float(item[0]), as_float(item[1]))
            for item in polygon
            if isinstance(item, (list, tuple)) and len(item) >= 2
        ]
        points = [(x, y) for x, y in points if x is not None and y is not None]
        if points and heading is not None:
            hx, hy = heading_vector_deg(heading)
            along = [x * hx + y * hy for x, y in points]
            center = center or [
                sum(x for x, _ in points) / len(points),
                sum(y for _, y in points) / len(points),
            ]
            mouth = mouth or [
                sum(x for (x, y), value in zip(points, along) if abs(value - min(along)) <= 0.1)
                / max(
                    1,
                    sum(1 for value in along if abs(value - min(along)) <= 0.1),
                ),
                sum(y for (x, y), value in zip(points, along) if abs(value - min(along)) <= 0.1)
                / max(
                    1,
                    sum(1 for value in along if abs(value - min(along)) <= 0.1),
                ),
            ]
            if entry_depth is None and target_pose is not None:
                entry_depth = abs(
                    (target_pose["x"] * hx + target_pose["y"] * hy) - min(along)
                )
    geometry.update(
        {
            "width_m": width,
            "depth_m": depth,
            "heading_deg": heading,
            "entry_depth_m": entry_depth,
            "center_xy_m": center,
            "mouth_center_xy_m": mouth,
            "lateral_axis": lateral_axis,
        }
    )
    if entry_depth is None and width is not None and isinstance(geometry.get("entry_depth_fraction"), (int, float)):
        geometry["entry_depth_m"] = depth * float(geometry["entry_depth_fraction"]) if depth else None
    return geometry


def _vehicle_payload(value: Any) -> dict:
    vehicle = dict(value) if isinstance(value, Mapping) else {}
    length = as_float(vehicle.get("length_m"))
    width = as_float(vehicle.get("width_m"))
    half_length = as_float(vehicle.get("half_length_m"))
    half_width = as_float(vehicle.get("half_width_m"))
    if length is None and half_length is not None:
        length = half_length * 2.0
    if width is None and half_width is not None:
        width = half_width * 2.0
    if half_length is None and length is not None:
        half_length = length / 2.0
    if half_width is None and width is not None:
        half_width = width / 2.0
    vehicle.update(
        {
            "length_m": length,
            "width_m": width,
            "half_length_m": half_length,
            "half_width_m": half_width,
        }
    )
    return vehicle


def build_variables(
    *,
    bay_geometry: Any,
    staging_pose: Any,
    vehicle: Any,
    approach_context: Any = None,
) -> dict:
    geometry = _geometry_payload(bay_geometry)
    staging = _pose_payload(staging_pose)
    vehicle_payload = _vehicle_payload(vehicle)
    width = geometry.get("width_m")
    depth = geometry.get("depth_m")
    entry_depth = geometry.get("entry_depth_m")
    target_heading = geometry.get("heading_deg")
    entry_heading = as_float(geometry.get("entry_heading_deg"))
    if entry_heading is None:
        entry_heading = target_heading
    entry_depth_fraction = geometry.get("entry_depth_fraction")
    if entry_depth_fraction is None and entry_depth is not None and depth:
        entry_depth_fraction = entry_depth / depth
    center = geometry.get("center_xy_m")
    lateral_axis = geometry.get("lateral_axis")
    if lateral_axis is None and target_heading is not None:
        hx, hy = heading_vector_deg(float(target_heading))
        lateral_axis = [-hy, hx]
    initial_heading_offset = None
    staging_lateral = None
    if staging is not None and target_heading is not None and staging.get("yaw_deg") is not None:
        initial_heading_offset = wrap_deg(float(staging["yaw_deg"]) - float(target_heading))
    if (
        staging is not None
        and center is not None
        and lateral_axis is not None
        and len(center) >= 2
        and len(lateral_axis) >= 2
    ):
        lx, ly = float(lateral_axis[0]), float(lateral_axis[1])
        staging_lateral = abs(
            (staging["x"] * lx + staging["y"] * ly)
            - (float(center[0]) * lx + float(center[1]) * ly)
        )
    variables = {
        "bay_width_m": width,
        "bay_depth_m": depth,
        "entry_depth_m": entry_depth,
        "entry_depth_fraction": entry_depth_fraction,
        "target_heading_deg": target_heading,
        "entry_heading_deg": entry_heading,
        "vehicle_length_m": vehicle_payload.get("length_m"),
        "vehicle_width_m": vehicle_payload.get("width_m"),
        "vehicle_half_length_m": vehicle_payload.get("half_length_m"),
        "vehicle_half_width_m": vehicle_payload.get("half_width_m"),
        "initial_heading_offset_deg": initial_heading_offset,
        "staging_lateral_offset_m": staging_lateral,
    }
    if isinstance(approach_context, Mapping):
        for key, value in approach_context.items():
            if key not in variables and isinstance(value, (int, float)) and not isinstance(value, bool):
                variables[str(key)] = float(value)
    return variables


def _safety_gate_map(spec: Mapping[str, Any]) -> dict:
    gates = spec.get("safety_gates")
    if not isinstance(gates, Mapping):
        return {}
    output = {}
    for name, payload in gates.items():
        if isinstance(payload, Mapping):
            value = as_float(payload.get("value"))
            if value is not None:
                output[str(name)] = value
        else:
            value = as_float(payload)
            if value is not None:
                output[str(name)] = value
    return output


def resolve_profile(spec: Mapping[str, Any], variables: Mapping[str, Any]) -> dict:
    conditions = spec.get("applicability", {}).get("conditions", [])
    condition_results = []
    missing_evidence = []
    inapplicable = []
    for condition in conditions:
        if not isinstance(condition, Mapping):
            continue
        code = condition.get("code") or "condition"
        expression = condition.get("expr")
        result = evaluate_condition(str(expression), variables) if expression else None
        if result is None:
            missing = sorted(
                name for name in condition.get("requires", []) if variables.get(name) is None
            )
            missing_evidence.extend(missing or [str(code)])
            condition_results.append(
                {
                    "code": code,
                    "status": PROFILE_STATUS_PENDING,
                    "expr": expression,
                    "missing": missing,
                }
            )
        elif result is False:
            inapplicable.append(str(code))
            condition_results.append(
                {"code": code, "status": PROFILE_STATUS_INAPPLICABLE, "expr": expression}
            )
        else:
            condition_results.append(
                {"code": code, "status": "SATISFIED", "expr": expression}
            )
    parameters = {}
    missing_parameters = []
    parameter_details = []
    local_variables = dict(variables)
    for parameter in spec.get("parameter_schema", []):
        if not isinstance(parameter, Mapping):
            continue
        name = str(parameter.get("name"))
        expression = parameter.get("expr")
        try:
            value = evaluate_expression(str(expression), local_variables)
        except MissingVariable as error:
            missing_parameters.append(name)
            parameter_details.append(
                {
                    "name": name,
                    "status": PROFILE_STATUS_PENDING,
                    "expr": expression,
                    "missing": [error.name],
                    "unit": parameter.get("unit"),
                }
            )
            continue
        except ExpressionError as error:
            parameter_details.append(
                {
                    "name": name,
                    "status": "INVALID_SPEC",
                    "expr": expression,
                    "error": str(error),
                    "unit": parameter.get("unit"),
                }
            )
            missing_parameters.append(name)
            continue
        low = as_float(parameter.get("minimum"))
        high = as_float(parameter.get("maximum"))
        if (low is not None and value < low - 1e-9) or (
            high is not None and value > high + 1e-9
        ):
            parameter_details.append(
                {
                    "name": name,
                    "status": "OUT_OF_BOUNDS",
                    "expr": expression,
                    "value": round(value, 6),
                    "minimum": low,
                    "maximum": high,
                    "unit": parameter.get("unit"),
                }
            )
            missing_parameters.append(name)
            continue
        parameters[name] = round(value, 6)
        local_variables[name] = value
        parameter_details.append(
            {
                "name": name,
                "status": "RESOLVED",
                "expr": expression,
                "value": round(value, 6),
                "unit": parameter.get("unit"),
                "learned": bool(parameter.get("learned", False)),
                "safety_parameter": bool(parameter.get("safety_parameter", False)),
            }
        )
    gate_values = _safety_gate_map(spec)
    gate_mismatches = []
    for name, gate_value in gate_values.items():
        if name in parameters and abs(parameters[name] - gate_value) > 1e-9:
            gate_mismatches.append(
                {
                    "parameter": name,
                    "resolved": parameters[name],
                    "gate": gate_value,
                }
            )
    if inapplicable:
        status = PROFILE_STATUS_INAPPLICABLE
    elif missing_evidence or missing_parameters:
        status = PROFILE_STATUS_PENDING
    elif gate_mismatches:
        status = PROFILE_STATUS_UNSAFE
    else:
        status = PROFILE_STATUS_READY
    profile = None
    if status == PROFILE_STATUS_READY:
        profile = {
            "schema": PROFILE_SCHEMA,
            "skill_id": spec.get("skill_id"),
            "skill_version": spec.get("version"),
            "parameters": dict(parameters),
            "phases": {
                "coarse_entry": {
                    "stroke_kind": "TURN_FORWARD",
                    "turn_strokes": [
                        {
                            "index": 1,
                            "turn_deg": parameters.get("arc1_turn_deg"),
                            "length_m": parameters.get("arc1_length_m"),
                            "radius_m": (
                                parameters["arc1_length_m"]
                                / math.radians(parameters["arc1_turn_deg"])
                                if parameters.get("arc1_turn_deg")
                                and parameters.get("arc1_length_m")
                                else None
                            ),
                            "speed_cap_mps": parameters.get("coarse_speed_cap_mps"),
                        },
                        {
                            "index": 2,
                            "turn_deg": parameters.get("arc2_turn_deg"),
                            "length_m": parameters.get("arc2_length_m"),
                            "radius_m": (
                                parameters["arc2_length_m"]
                                / math.radians(parameters["arc2_turn_deg"])
                                if parameters.get("arc2_turn_deg")
                                and parameters.get("arc2_length_m")
                                else None
                            ),
                            "speed_cap_mps": parameters.get("coarse_speed_cap_mps"),
                        },
                    ],
                    "expected_total_turn_deg": parameters.get("coarse_turn_deg"),
                    "expected_path_length_m": parameters.get("coarse_path_length_m"),
                    "entry_depth_m": parameters.get("entry_depth_m"),
                },
                "terminal_alignment": {
                    "motion": "alternating_reverse_forward_cusps",
                    "reverse_stroke_cap_m": parameters.get("reverse_stroke_cap_m"),
                    "forward_stroke_cap_m": parameters.get("forward_stroke_cap_m"),
                    "second_reverse_cap_m": parameters.get("second_reverse_cap_m"),
                    "second_forward_cap_m": parameters.get("second_forward_cap_m"),
                    "max_reverse_strokes": parameters.get("max_reverse_strokes"),
                    "max_forward_cusp_strokes": parameters.get(
                        "max_forward_cusp_strokes"
                    ),
                    "reverse_speed_cap_mps": parameters.get(
                        "reverse_speed_cap_mps"
                    ),
                    "forward_speed_cap_mps": parameters.get(
                        "forward_speed_cap_mps"
                    ),
                    "final_heading_tolerance_deg": parameters.get(
                        "final_heading_tolerance_deg"
                    ),
                    "final_position_tolerance_m": parameters.get(
                        "final_position_tolerance_m"
                    ),
                },
            },
            "applicability": condition_results,
            "safety_gates": gate_values,
            "evidence_gaps": [],
        }
    return {
        "status": status,
        "parameters": parameters,
        "parameter_details": parameter_details,
        "missing_parameters": sorted(set(missing_parameters)),
        "missing_evidence": sorted(set(missing_evidence)),
        "inapplicable_conditions": inapplicable,
        "condition_results": condition_results,
        "gate_mismatches": gate_mismatches,
        "profile": profile,
        "variables": {
            key: value for key, value in variables.items() if value is not None
        },
    }


def instantiate_entry_maneuver_profile(inputs: Mapping[str, Any]) -> Mapping[str, Any]:
    """Contract implementation: interpret a generated profile specification."""

    spec = inputs.get("maneuver_spec")
    if not isinstance(spec, Mapping):
        return {
            "outcome": FailureState.INVALID_INPUT,
            "profile_summary": {"reason": "maneuver_spec_missing"},
        }
    variables = build_variables(
        bay_geometry=inputs.get("bay_geometry"),
        staging_pose=inputs.get("staging_pose"),
        vehicle=inputs.get("vehicle"),
        approach_context=inputs.get("approach_context"),
    )
    resolution = resolve_profile(spec, variables)
    status = resolution["status"]
    if status == PROFILE_STATUS_READY:
        outcome = FailureState.OK
    elif status == PROFILE_STATUS_INAPPLICABLE:
        outcome = FailureState.INFEASIBLE
    elif status == PROFILE_STATUS_PENDING:
        outcome = FailureState.PENDING_EVIDENCE
    else:
        outcome = FailureState.EXECUTION_FAILED
    return {
        "outcome": outcome,
        "entry_maneuver_profile": resolution["profile"],
        "profile_summary": {
            "status": status,
            "missing_parameters": resolution["missing_parameters"],
            "missing_evidence": resolution["missing_evidence"],
            "inapplicable_conditions": resolution["inapplicable_conditions"],
            "resolved_parameter_count": len(resolution["parameters"]),
            "gate_mismatches": resolution["gate_mismatches"],
        },
    }