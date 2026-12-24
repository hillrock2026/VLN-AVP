"""Resolve the runner's parking goal from a binding artifact before execution.

The natural-language task is parsed and bound by the binder script, not by the
navigation runner. The runner therefore starts from a small JSON artifact and
must enforce three things before it plans a route or contacts the Host:

* the artifact is structurally valid (:func:`parse_binding_artifact`);
* its status is ``bound`` - every other status is a refusal, not a fallback;
* the bound slot node is the goal the caller asked for.

This module is pure and importable without CARLA so the refusal paths are
unit-tested; the runner only adds argument parsing around it.
"""

from __future__ import annotations

import json
from pathlib import Path
from typing import Mapping

from vln.nav.parking_request import (
    ParkingInstructionError,
    parse_parking_instruction,
)
from vln.nav.target_binding import (
    BindingArtifact,
    BindingNotExecutableError,
    binding_goal_node,
    parse_binding_artifact,
)

__all__ = [
    "BindingRuntimeError",
    "load_binding_artifact",
    "load_binding_artifact_document",
    "resolve_bound_goal",
    "validate_prebound_binding",
]


class BindingRuntimeError(ValueError):
    """The binding artifact cannot drive this run."""


def _read_binding_json(path: str | Path) -> Mapping[str, object]:
    try:
        text = Path(path).read_text(encoding="utf-8")
    except OSError as error:
        raise BindingRuntimeError(f"cannot read binding artifact: {error}") from error
    try:
        metadata = json.loads(text)
    except json.JSONDecodeError as error:
        raise BindingRuntimeError(f"binding artifact is not valid JSON: {error}") from error
    if not isinstance(metadata, Mapping):
        raise BindingRuntimeError("binding artifact must be a JSON object")
    return metadata


def load_binding_artifact_document(
    path: str | Path,
) -> tuple[BindingArtifact, Mapping[str, object]]:
    """Read one binding JSON file, returning the artifact and raw document."""

    metadata = _read_binding_json(path)
    try:
        return parse_binding_artifact(metadata), metadata
    except (TypeError, ValueError) as error:
        raise BindingRuntimeError(f"invalid binding artifact: {error}") from error


def load_binding_artifact(path: str | Path) -> BindingArtifact:
    """Read and validate one binding JSON file."""

    return load_binding_artifact_document(path)[0]


def resolve_bound_goal(
    artifact: BindingArtifact,
    *,
    instruction: str | None = None,
    explicit_goal_node: str | None = None,
) -> str:
    """Return the executable goal node, or refuse.

    ``instruction`` is the natural-language task supplied to the runner. It must
    be textually the same task the binder resolved; otherwise the artifact
    belongs to a different request and cannot be reused. ``explicit_goal_node``
    is a caller-supplied ``--goal-node`` and must not conflict with the bound
    target.
    """

    if not isinstance(artifact, BindingArtifact):
        raise TypeError("artifact must be a BindingArtifact")
    try:
        goal_node = binding_goal_node(artifact)
    except BindingNotExecutableError as error:
        raise BindingRuntimeError(
            f"refusing to execute: binding status {artifact.status!r}: "
            f"{artifact.reason}"
        ) from error
    if instruction is not None:
        if type(instruction) is not str or instruction.strip() == "":
            raise BindingRuntimeError("instruction must be a non-blank str")
        if instruction.strip() != artifact.instruction.strip():
            raise BindingRuntimeError(
                "the runner instruction does not match the binding artifact "
                "instruction"
            )
    if explicit_goal_node is not None and explicit_goal_node != goal_node:
        raise BindingRuntimeError(
            f"--goal-node {explicit_goal_node!r} conflicts with the bound target "
            f"{goal_node!r}"
        )
    return goal_node


def _parsed_constraints(instruction: str) -> dict[str, str] | None:
    try:
        parsed = parse_parking_instruction(instruction)
    except ParkingInstructionError:
        return None
    return {
        "occupancy": parsed.occupancy,
        "side": parsed.side,
        "landmark": parsed.landmark,
    }


def _iter_floor_z(value: object) -> tuple[float, ...]:
    found: list[float] = []
    if isinstance(value, Mapping):
        for key, item in value.items():
            if key == "floor_z":
                if type(item) in (int, float) and not isinstance(item, bool):
                    found.append(float(item))
            else:
                found.extend(_iter_floor_z(item))
    elif isinstance(value, (list, tuple)):
        for item in value:
            found.extend(_iter_floor_z(item))
    return tuple(found)


def _bound_candidate(
    metadata: Mapping[str, object], artifact: BindingArtifact
) -> Mapping[str, object] | None:
    candidates = metadata.get("candidates")
    if not isinstance(candidates, (list, tuple)):
        return None
    for item in candidates:
        if not isinstance(item, Mapping):
            continue
        if (
            item.get("bay_id") == artifact.bay_id
            and item.get("slot_node_id") == artifact.slot_node_id
        ):
            return item
    return None


def validate_prebound_binding(
    artifact: BindingArtifact,
    *,
    instruction: str,
    target_bay_id: str,
    target_slot_node_id: str,
    artifact_metadata: Mapping[str, object] | None = None,
    expected_floor_z: float | None = None,
) -> dict[str, object]:
    """Validate a prebound artifact against the current task before reuse.

    The exact task instruction, bound target identity and any direction/floor
    constraints already present in the artifact document must agree with this
    run. Nothing is silently rebound and no schema is extended.
    """

    if not isinstance(artifact, BindingArtifact):
        raise TypeError("artifact must be a BindingArtifact")
    if type(instruction) is not str or not instruction.strip():
        raise BindingRuntimeError("current task instruction must be a non-blank str")

    goal_node = resolve_bound_goal(artifact, instruction=instruction)
    if type(target_bay_id) is not str or not target_bay_id:
        raise BindingRuntimeError("target_bay_id must be a non-blank str")
    if type(target_slot_node_id) is not str or not target_slot_node_id:
        raise BindingRuntimeError("target_slot_node_id must be a non-blank str")
    if goal_node != target_slot_node_id:
        raise BindingRuntimeError(
            f"bound target slot {goal_node!r} conflicts with scenario target "
            f"{target_slot_node_id!r}"
        )
    if (artifact.bay_id, artifact.slot_node_id) != (
        target_bay_id,
        target_slot_node_id,
    ):
        raise BindingRuntimeError(
            "bound target identity does not match the scenario target: "
            f"binding={artifact.bay_id!r}/{artifact.slot_node_id!r}, "
            f"scenario={target_bay_id!r}/{target_slot_node_id!r}"
        )

    current_constraints = _parsed_constraints(instruction)
    artifact_constraints = _parsed_constraints(artifact.instruction)
    constraints_match = True
    if (
        current_constraints is not None
        and artifact_constraints is not None
        and current_constraints != artifact_constraints
    ):
        raise BindingRuntimeError(
            "binding instruction constraints do not match the current task "
            f"instruction: {artifact_constraints} != {current_constraints}"
        )
    if current_constraints is not None and artifact_constraints is None:
        constraints_match = False

    direction_checked = False
    floor_checked = False
    metadata = artifact_metadata if isinstance(artifact_metadata, Mapping) else None
    if metadata is not None:
        evidence = metadata.get("evidence")
        if isinstance(evidence, Mapping):
            request = evidence.get("request")
            if isinstance(request, Mapping):
                raw = request.get("raw")
                if (
                    isinstance(raw, str)
                    and raw.strip()
                    and raw.strip() != instruction.strip()
                ):
                    raise BindingRuntimeError(
                        "binding artifact evidence instruction does not match "
                        "the current task instruction"
                    )
                if current_constraints is not None:
                    for key in ("occupancy", "side", "landmark"):
                        value = request.get(key)
                        if isinstance(value, str) and value != current_constraints[key]:
                            raise BindingRuntimeError(
                                f"binding artifact evidence {key} {value!r} does "
                                "not match the current task constraint "
                                f"{current_constraints[key]!r}"
                            )
        side_constraint = (
            None
            if current_constraints is None
            else current_constraints["side"]
        )
        if side_constraint not in (None, "unspecified"):
            for key in ("side", "direction"):
                value = metadata.get(key)
                if isinstance(value, str) and value:
                    direction_checked = True
                    if value != side_constraint:
                        raise BindingRuntimeError(
                            f"binding artifact {key} {value!r} does not match "
                            f"the current task direction {side_constraint!r}"
                        )
            candidate = _bound_candidate(metadata, artifact)
            if candidate is not None:
                candidate_side = candidate.get("side")
                if isinstance(candidate_side, str) and candidate_side:
                    direction_checked = True
                    if candidate_side != side_constraint:
                        raise BindingRuntimeError(
                            f"bound candidate side {candidate_side!r} does not "
                            f"match the current task direction {side_constraint!r}"
                        )
        floors = _iter_floor_z(metadata)
        if floors:
            if expected_floor_z is not None:
                floor_checked = True
                for value in floors:
                    if abs(value - float(expected_floor_z)) > 1e-6:
                        raise BindingRuntimeError(
                            f"binding artifact floor_z {value} does not match "
                            f"the current scene floor {expected_floor_z}"
                        )
            elif max(floors) - min(floors) > 1e-6:
                raise BindingRuntimeError(
                    "binding artifact contains inconsistent floor_z values"
                )

    return {
        "ok": True,
        "instruction": instruction,
        "target_bay_id": target_bay_id,
        "target_slot_node_id": target_slot_node_id,
        "constraints": current_constraints,
        "constraints_match": constraints_match,
        "direction_checked": direction_checked,
        "floor_checked": floor_checked,
        "artifact_metadata_present": metadata is not None,
    }
