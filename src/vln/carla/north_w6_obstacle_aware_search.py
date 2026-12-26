"""Bounded obstacle-aware W6 connector search after the F obstacle discovery."""

from __future__ import annotations

import math

from vln.carla.north_w6_alternative_connector import AlternativeCandidate
from vln.carla.north_w6_connector_search import (
    Pose2D,
    SearchInputs,
    solve_lal_lal,
)

__all__ = [
    "G_LR_FAMILY",
    "G_REFERENCE_FAMILY",
    "G_RL_FAMILY",
    "REFERENCE_CANDIDATE_ID",
    "generate_obstacle_aware_candidates",
]

G_REFERENCE_FAMILY = "G_REFERENCE_E_CANDIDATE"
G_RL_FAMILY = "G_RL_OBSTACLE_NEIGHBORHOOD"
G_LR_FAMILY = "G_LR_OPPOSITE_SIDE"
REFERENCE_CANDIDATE_ID = (
    "ALT_C_RL_d-35_r14.50_r23.00_l0.00_offline_l-0.080_t-0.150"
)


def _endpoint(inputs: SearchInputs, endpoint_id: str):
    return next(
        item for item in inputs.w6.endpoints if item.endpoint_id == endpoint_id
    )


def _candidate(
    inputs: SearchInputs,
    endpoint_id: str,
    *,
    delta1_deg: float,
    radius1_m: float,
    radius2_m: float,
    leading_straight_m: float,
    search_family: str,
    candidate_id: str,
) -> AlternativeCandidate | None:
    endpoint = _endpoint(inputs, endpoint_id)
    start = inputs.w6.start
    target = Pose2D(endpoint.x, endpoint.y, endpoint.yaw_rad)
    delta1 = math.radians(delta1_deg)
    delta2 = math.radians(255.0) - delta1
    word = ("L" if delta1 > 0 else "R") + ("L" if delta2 > 0 else "R")
    candidate, _error = solve_lal_lal(
        Pose2D(start.x, start.y, start.yaw_rad),
        target,
        leading_straight_m=leading_straight_m,
        radius1_m=radius1_m,
        delta1_rad=delta1,
        radius2_m=radius2_m,
        delta2_rad=delta2,
        family="LALAL_" + word,
    )
    if candidate is None:
        return None
    return AlternativeCandidate(
        candidate_id=candidate_id,
        search_family=search_family,
        family_word=word,
        endpoint_id=endpoint_id,
        target=target,
        primitives=candidate.primitives,
        parameters={
            "delta1_deg": delta1_deg,
            "delta2_deg": round(math.degrees(delta2), 6),
            "radius1_m": radius1_m,
            "radius2_m": radius2_m,
            "leading_straight_m": leading_straight_m,
        },
        generation_notes=("bounded_f_obstacle_aware_family",),
    )


def generate_obstacle_aware_candidates(
    inputs: SearchInputs,
) -> tuple[list[AlternativeCandidate], dict]:
    """Generate the fixed reference, RL neighborhood and small LR opposite set."""

    candidates: list[AlternativeCandidate] = []
    failures: dict[str, int] = {}

    reference = _candidate(
        inputs,
        "offline_l-0.080_t-0.150",
        delta1_deg=-35.0,
        radius1_m=4.5,
        radius2_m=3.0,
        leading_straight_m=0.0,
        search_family=G_REFERENCE_FAMILY,
        candidate_id=REFERENCE_CANDIDATE_ID,
    )
    if reference is None:
        raise ValueError("fixed E reference candidate could not be rebuilt")
    candidates.append(reference)

    # RL neighborhood: shift the big left arc around the three F obstacle cells.
    for delta1 in (-40.0, -37.0, -35.0, -33.0, -30.0):
        for radius1 in (4.0, 4.25, 4.5, 4.75, 5.0):
            for radius2 in (3.0, 3.2):
                for leading in (0.0, 0.5, 1.0):
                    identifier = (
                        f"G_RL_d{int(delta1):+d}_r1{radius1:.2f}_"
                        f"r2{radius2:.2f}_l{leading:.2f}_"
                        "offline_l+0.000_t+0.000"
                    )
                    candidate = _candidate(
                        inputs,
                        "offline_l+0.000_t+0.000",
                        delta1_deg=delta1,
                        radius1_m=radius1,
                        radius2_m=radius2,
                        leading_straight_m=leading,
                        search_family=G_RL_FAMILY,
                        candidate_id=identifier,
                    )
                    if candidate is None:
                        failures["RL:no_solution"] = (
                            failures.get("RL:no_solution", 0) + 1
                        )
                    else:
                        candidates.append(candidate)

    # LR opposite-side family: a small set that avoids the F obstacle cluster
    # but moves the loop north/east, where coverage/unknown must be checked.
    for delta1 in (320.0, 330.0, 350.0):
        for radius1 in (4.0, 5.0):
            for leading in (0.0, 1.0, 2.0):
                identifier = (
                    f"G_LR_d{int(delta1):+d}_r1{radius1:.2f}_"
                    f"r23.00_l{leading:.2f}_offline_l+0.000_t+0.000"
                )
                candidate = _candidate(
                    inputs,
                    "offline_l+0.000_t+0.000",
                    delta1_deg=delta1,
                    radius1_m=radius1,
                    radius2_m=3.0,
                    leading_straight_m=leading,
                    search_family=G_LR_FAMILY,
                    candidate_id=identifier,
                )
                if candidate is None:
                    failures["LR:no_solution"] = (
                        failures.get("LR:no_solution", 0) + 1
                    )
                else:
                    candidates.append(candidate)

    deduped = {candidate.candidate_id: candidate for candidate in candidates}
    ordered = [deduped[key] for key in sorted(deduped)]
    return ordered, dict(sorted(failures.items()))
