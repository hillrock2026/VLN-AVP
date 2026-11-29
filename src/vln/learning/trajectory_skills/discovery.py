"""Phase B: discover recurring maneuver behaviour across independent episodes.

Discovery is descriptive. It does not generate code, does not name skills after
a parking bay and does not treat a replayed trajectory as independent evidence.
Every statistic is computed once per trajectory cluster, then reported together
with the full episode provenance.
"""

from __future__ import annotations

from typing import Any, Iterable, Mapping, Optional

from .analysis import cluster_analyses
from .schema import (
    DISCOVERY_ALGORITHM,
    DISCOVERY_ALGORITHM_VERSION,
    SCHEMA_PATTERN,
    numeric_envelope,
    sha256_payload,
    utc_now,
)

MIN_DISCOVERY_CLUSTERS = 3
MIN_SUPPORT_FRACTION = 0.66


def _turn_strokes(analysis: Mapping[str, Any]) -> list[Mapping[str, Any]]:
    return list(analysis["maneuver"]["coarse"]["turn_strokes"])


def _cusp_lengths(analysis: Mapping[str, Any], direction: str) -> list[float]:
    key = "reverse_strokes" if direction == "REVERSE" else "forward_cusp_strokes"
    return [
        float(stroke["path_length_m"])
        for stroke in analysis["maneuver"]["terminal"][key]
        if float(stroke["path_length_m"]) >= 0.35
    ]


def _speed_of(strokes: Iterable[Mapping[str, Any]]) -> Optional[float]:
    values = [
        float(stroke["max_speed_mps"])
        for stroke in strokes
        if stroke.get("max_speed_mps") is not None
    ]
    return max(values) if values else None


def _pattern_ok(analysis: Mapping[str, Any]) -> bool:
    if not analysis["validity"]["ok"] or not analysis["maneuver"]["detected"]:
        return False
    turns = _turn_strokes(analysis)
    terminal = analysis["maneuver"]["terminal"]
    return (
        len(turns) >= 2
        and len(terminal["reverse_strokes"]) >= 1
        and len(terminal["forward_cusp_strokes"]) >= 1
    )


def _outcome_ok(analysis: Mapping[str, Any]) -> bool:
    outcome = analysis.get("outcome") or {}
    return bool(outcome.get("entry_completed")) and outcome.get("collision_event_count") in (0, None)


def analysis_metrics(analysis: Mapping[str, Any]) -> dict:
    turns = _turn_strokes(analysis)
    coarse = analysis["maneuver"]["coarse"]
    terminal = analysis["maneuver"]["terminal"]
    environment = analysis.get("environment") or {}
    final = analysis.get("final_measurement") or {}
    reverse_lengths = _cusp_lengths(analysis, "REVERSE")
    forward_lengths = _cusp_lengths(analysis, "FORWARD")
    return {
        "arc1_turn_deg": abs(float(turns[0]["heading_change_deg"])) if len(turns) >= 1 else None,
        "arc2_turn_deg": abs(float(turns[1]["heading_change_deg"])) if len(turns) >= 2 else None,
        "arc1_length_m": float(turns[0]["path_length_m"]) if len(turns) >= 1 else None,
        "arc2_length_m": float(turns[1]["path_length_m"]) if len(turns) >= 2 else None,
        "arc1_radius_m": turns[0].get("radius_m") if len(turns) >= 1 else None,
        "arc2_radius_m": turns[1].get("radius_m") if len(turns) >= 2 else None,
        "coarse_turn_deg": abs(float(coarse["turn_deg"])),
        "coarse_path_length_m": float(coarse["path_length_m"]),
        "coarse_end_heading_error_deg": coarse.get("end_heading_error_deg"),
        "coarse_turn_count": len(turns),
        "coarse_max_speed_mps": _speed_of(
            [
                stroke
                for stroke in analysis["strokes"]
                if stroke.get("role") == "COARSE_ENTRY"
            ]
        ),
        "terminal_reverse_lengths_m": reverse_lengths,
        "terminal_forward_lengths_m": forward_lengths,
        "terminal_reverse_max_m": max(reverse_lengths) if reverse_lengths else None,
        "terminal_forward_max_m": max(forward_lengths) if forward_lengths else None,
        "terminal_reverse_max_speed_mps": _speed_of(
            terminal["reverse_strokes"]
        ),
        "terminal_forward_max_speed_mps": _speed_of(
            terminal["forward_cusp_strokes"]
        ),
        "terminal_turn_deg": abs(float(terminal["turn_deg"])),
        "cusp_pairs": int(terminal["cusp_pairs"]),
        "cusp_stroke_count": len(reverse_lengths) + len(forward_lengths),
        "min_boundary_clearance_m": analysis["maneuver"]["coarse"].get(
            "min_boundary_clearance_m"
        ),
        "min_terminal_boundary_clearance_m": terminal.get(
            "min_boundary_clearance_m"
        ),
        "min_obstacle_clearance_m": analysis["maneuver"]["coarse"].get(
            "min_obstacle_clearance_m"
        ),
        "entry_depth_fraction": environment.get("entry_depth_fraction"),
        "bay_width_m": environment.get("bay_width_m"),
        "bay_depth_m": environment.get("bay_depth_m"),
        "initial_heading_offset_deg": environment.get("initial_heading_offset_deg"),
        "staging_lateral_offset_m": environment.get("staging_lateral_offset_m"),
        "final_distance_to_target_m": final.get("distance_to_target_m"),
        "final_heading_error_deg": final.get("heading_error_deg"),
    }


def _signature(analysis: Mapping[str, Any]) -> str:
    roles: list[str] = []
    for stroke in analysis["strokes"]:
        role = stroke.get("role")
        if role == "COARSE_ENTRY":
            roles.append(f"{stroke['kind']}_{stroke['direction']}")
        elif role == "TERMINAL_ALIGN":
            if stroke["direction"] == "REVERSE":
                roles.append("CUSP_R")
            elif stroke["direction"] == "FORWARD" and stroke["kind"] != "HOLD":
                roles.append("CUSP_F")
    return "PRE*|" + "|".join(roles)


def filter_analyses(
    analyses: Iterable[Mapping[str, Any]],
    *,
    scene: Optional[str] = None,
    valid_only: bool = True,
) -> list[Mapping[str, Any]]:
    output = []
    for analysis in analyses:
        if valid_only and not analysis["validity"]["ok"]:
            continue
        if scene:
            identity = str(analysis.get("target_identity") or "")
            scene_id = str(analysis.get("scene_id") or "")
            if scene not in identity and scene not in scene_id:
                continue
        output.append(analysis)
    return output


def discover_pattern(
    analyses: Iterable[Mapping[str, Any]],
    *,
    pattern_name: str,
    scene_filter: Optional[str] = None,
    min_clusters: int = MIN_DISCOVERY_CLUSTERS,
    min_support_fraction: float = MIN_SUPPORT_FRACTION,
) -> dict:
    all_analyses = list(analyses)
    selected = filter_analyses(all_analyses, scene=scene_filter, valid_only=False)
    valid = [item for item in selected if item["validity"]["ok"]]
    invalid = [item for item in selected if not item["validity"]["ok"]]
    clusters = cluster_analyses(valid)
    supported: list[dict] = []
    unsupported: list[dict] = []
    for cluster in clusters:
        representative = cluster["representative"]
        if _pattern_ok(representative) and _outcome_ok(representative):
            supported.append(cluster)
        else:
            unsupported.append(
                {
                    "cluster_id": cluster["cluster_id"],
                    "episode_ids": cluster["episode_ids"],
                    "reasons": list(representative["validity"].get("reasons") or [])
                    + (
                        []
                        if _outcome_ok(representative)
                        else ["entry_not_completed_or_collision"]
                    )
                    + ([] if _pattern_ok(representative) else ["pattern_incomplete"]),
                }
            )
    metrics = [analysis_metrics(cluster["representative"]) for cluster in supported]
    support_fraction = (len(supported) / len(clusters)) if clusters else 0.0
    ok = (
        len(supported) >= min_clusters
        and support_fraction >= min_support_fraction
        and bool(metrics)
    )
    metric_names = [
        "arc1_turn_deg",
        "arc2_turn_deg",
        "arc1_length_m",
        "arc2_length_m",
        "arc1_radius_m",
        "arc2_radius_m",
        "coarse_turn_deg",
        "coarse_path_length_m",
        "coarse_end_heading_error_deg",
        "coarse_turn_count",
        "coarse_max_speed_mps",
        "terminal_reverse_max_m",
        "terminal_forward_max_m",
        "terminal_reverse_max_speed_mps",
        "terminal_forward_max_speed_mps",
        "terminal_turn_deg",
        "cusp_pairs",
        "cusp_stroke_count",
        "min_boundary_clearance_m",
        "min_terminal_boundary_clearance_m",
        "min_obstacle_clearance_m",
        "entry_depth_fraction",
        "bay_width_m",
        "bay_depth_m",
        "initial_heading_offset_deg",
        "staging_lateral_offset_m",
        "final_distance_to_target_m",
        "final_heading_error_deg",
    ]
    envelopes = {}
    for name in metric_names:
        values = [
            float(item[name])
            for item in metrics
            if item.get(name) is not None
        ]
        envelope = numeric_envelope(values)
        if envelope is not None:
            envelopes[name] = envelope
    signatures = sorted({_signature(cluster["representative"]) for cluster in supported})
    source_episodes = sorted(
        episode_id for cluster in supported for episode_id in cluster["episode_ids"]
    )
    pattern = {
        "schema": SCHEMA_PATTERN,
        "created_at_utc": utc_now(),
        "pattern_name": pattern_name,
        "algorithm": DISCOVERY_ALGORITHM,
        "algorithm_version": DISCOVERY_ALGORITHM_VERSION,
        "scene_filter": scene_filter,
        "discovery_ok": ok,
        "support": {
            "selected_episodes": len(selected),
            "valid_episodes": len(valid),
            "independent_clusters": len(clusters),
            "supported_clusters": len(supported),
            "unsupported_clusters": len(unsupported),
            "support_fraction": round(support_fraction, 6),
            "min_clusters_required": min_clusters,
            "min_support_fraction_required": min_support_fraction,
            "source_episode_ids": source_episodes,
            "source_cluster_ids": [cluster["cluster_id"] for cluster in supported],
            "scene_groups": sorted(
                {
                    str(group)
                    for cluster in supported
                    for group in cluster.get("scene_groups", [])
                }
            ),
        },
        "signatures": signatures,
        "envelopes": envelopes,
        "unsupported": unsupported,
        "failures": [
            {
                "episode_id": item["episode_id"],
                "validity_reasons": list(item["validity"].get("reasons") or []),
                "entry_status": (item.get("outcome") or {}).get("entry_status"),
                "entry_decision": (item.get("outcome") or {}).get("entry_decision"),
                "entry_stop_reason": (item.get("outcome") or {}).get("entry_stop_reason"),
                "label_conflicts": len(
                    (item.get("label_geometry") or {}).get("conflicts") or []
                ),
            }
            for item in invalid
        ],
        "supported_metrics": metrics,
    }
    pattern["pattern_id"] = "bp-" + sha256_payload(
        {
            "name": pattern_name,
            "signatures": signatures,
            "algorithm": DISCOVERY_ALGORITHM_VERSION,
        }
    )[:20]
    return pattern


def discover_failures(
    analyses: Iterable[Mapping[str, Any]], *, scene_filter: Optional[str] = None
) -> list[dict]:
    return [
        item
        for item in discover_pattern(
            analyses,
            pattern_name="failure_inventory",
            scene_filter=scene_filter,
            min_clusters=10**9,
        )["failures"]
    ]