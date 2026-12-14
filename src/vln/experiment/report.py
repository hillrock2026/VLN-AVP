"""Per-experiment reports and cross-experiment summaries."""

from __future__ import annotations

import math
from pathlib import Path
from typing import Any, Iterable, Mapping

from .archive import ExperimentPaths, load_json, utc_now, write_json_atomic
from .stages import STAGE_ORDER, StageName, StageStatus

__all__ = [
    "build_episode_report",
    "compare_episodes",
    "load_episodes",
    "summarize_episodes",
    "write_episode_report",
    "write_experiment_summary",
]

_UNAVAILABLE = "unavailable"
_FAILURE_STATUSES = frozenset(
    {
        StageStatus.SCENE_FAILED,
        StageStatus.TASK_FAILED,
        StageStatus.NOT_READY,
        StageStatus.CONFLICT,
        StageStatus.INFEASIBLE,
        StageStatus.PLANNING_FAILED,
        StageStatus.GENERATION_FAILED,
        StageStatus.VALIDATION_FAILED,
        StageStatus.AUTHORIZATION_FAILED,
        StageStatus.EXECUTION_FAILED,
        StageStatus.SAFE_STOP,
        StageStatus.VERIFICATION_FAILED,
        StageStatus.NOT_COMPLETED,
    }
)


def _stage_status(episode: Mapping[str, Any], name: str) -> str | None:
    stages = _map(episode.get("stages"))
    return _text(_map(stages.get(name)).get("status"))


def _stage_error(episode: Mapping[str, Any], name: str) -> str | None:
    stages = _map(episode.get("stages"))
    return _text(_map(stages.get(name)).get("error"))


def build_episode_report(episode: Mapping[str, Any]) -> dict:
    model = _map(episode.get("model"))
    motion = _map(episode.get("motion"))
    final = _map(episode.get("final_verification"))
    completion = _map(episode.get("completion"))
    task_model = _map(model.get("task_understanding"))
    token = _map(model.get("token_usage"))
    target = _map(episode.get("scenario"))
    duration = _number(episode.get("duration_s"))
    taichu_task_ms = task_model.get("model_duration_ms")
    taichu_task_s = (
        round(float(taichu_task_ms) / 1000.0, 3)
        if isinstance(taichu_task_ms, (int, float))
        else _UNAVAILABLE
    )
    return {
        "schema": "vln.experiment.report.v1",
        "generated_at_utc": utc_now(),
        "experiment_id": episode.get("experiment_id"),
        "episode_id": episode.get("episode_id"),
        "episode_path": "experiment_episode.json",
        "scenario_id": target.get("scenario_id"),
        "map": _map(episode.get("meta")).get("map"),
        "instruction": _map(episode.get("meta")).get("instruction"),
        "target_identity": {
            "bay_id": target.get("target_bay"),
            "slot_node_id": target.get("target_slot_node"),
        },
        "grounding_status": _stage_status(episode, StageName.GROUNDING),
        "planner_status": _stage_status(episode, StageName.PLANNING),
        "skill_graph_status": _stage_status(episode, StageName.SKILL_GRAPH),
        "kernel_status": _stage_status(episode, StageName.KERNEL),
        "execution_status": _stage_status(episode, StageName.EXECUTION),
        "final_verification_status": _stage_status(episode, StageName.FINAL_VERIFICATION),
        "completion_status": _stage_status(episode, StageName.COMPLETION),
        "terminal_state": episode.get("terminal_state"),
        "termination_stage": episode.get("termination_stage"),
        "termination_reason": episode.get("termination_reason"),
        "termination_code": episode.get("termination_code"),
        "failure_stage": (
            None
            if episode.get("terminal_state") == "COMPLETED"
            else episode.get("termination_stage")
        ),
        "motion": {
            "session_created": _map(episode.get("flags")).get("session_created"),
            "motion_authorized": _map(episode.get("flags")).get("motion_authorized"),
            "motion_executed": _map(episode.get("flags")).get("motion_executed"),
            "authorization_count": motion.get("authorization_count"),
            "movement_distance_m": motion.get("movement_distance_m"),
            "collision_count": motion.get("collision_count"),
            "safe_stop": motion.get("safe_stop"),
        },
        "final_verification": {
            "decision": final.get("decision"),
            "verification_passed": final.get("verification_passed"),
            "measurement": final.get("measurement"),
        },
        "completion": {
            "decision": completion.get("decision"),
            "parking_completed": episode.get("parking_completed") is True,
            "gate_parking_completed": completion.get("parking_completed"),
            "failed_checks": completion.get("failed_checks"),
        },
        "durations": {
            "total_s": duration,
            "taichu_task_understanding_s": taichu_task_s,
            "taichu_total_s": _UNAVAILABLE,
            "planner_s": _UNAVAILABLE,
            "skill_execution_s": (
                round(float(model["skill_execution_duration_ms"]) / 1000.0, 3)
                if isinstance(model.get("skill_execution_duration_ms"), (int, float))
                else _UNAVAILABLE
            ),
        },
        "token_usage": dict(token),
        "model_calls": dict(_map(model.get("call_counts"))),
        "artifacts": dict(_map(episode.get("artifacts"))),
        "limitations": list(episode.get("limitations") or ()),
        "semantic_note": (
            "the report is derived from the production result and the "
            "ParkingCompletionGate; it never upgrades a status"
        ),
    }


def write_episode_report(paths: ExperimentPaths, episode: Mapping[str, Any]) -> Path:
    report = build_episode_report(episode)
    write_json_atomic(paths.report_json, report)
    paths.report_md.write_text(_episode_markdown(episode, report), encoding="utf-8")
    return paths.report_json


def _episode_markdown(episode: Mapping[str, Any], report: Mapping[str, Any]) -> str:
    lines = [
        f"# Experiment report: {report.get('experiment_id')}",
        "",
        f"- Episode: `{report.get('episode_id')}`",
        f"- Scenario: `{report.get('scenario_id')}` ({report.get('map')})",
        f"- Instruction: {report.get('instruction')}",
        f"- Target: `{report.get('target_identity', {}).get('bay_id')}/"
        f"{report.get('target_identity', {}).get('slot_node_id')}`",
        f"- Terminal: **{report.get('terminal_state')}**",
        f"- Terminated at: `{report.get('termination_stage')}` — "
        f"{report.get('termination_reason') or 'n/a'}",
        f"- Duration: {report.get('durations', {}).get('total_s')} s",
        "",
        "## Stages",
        "",
        "| Stage | Status | Error |",
        "|---|---|---|",
    ]
    for name in STAGE_ORDER:
        status = _stage_status(episode, name) or _UNAVAILABLE
        error = _stage_error(episode, name) or ""
        lines.append(f"| {name} | {status} | {_md(error)} |")
    lines.extend(
        [
            "",
            "## Execution",
            "",
            f"- Session created: {report['motion'].get('session_created')}",
            f"- Motion authorized: {report['motion'].get('motion_authorized')}",
            f"- Motion executed: {report['motion'].get('motion_executed')}",
            f"- Kernel authorizations: {report['motion'].get('authorization_count')}",
            f"- Collisions: {report['motion'].get('collision_count')}",
            f"- SAFE_STOP: {report['motion'].get('safe_stop')}",
            "",
            "## Final verification",
            "",
            f"- Decision: {report['final_verification'].get('decision')}",
            f"- Verification passed: {report['final_verification'].get('verification_passed')}",
            f"- Completion gate: {report['completion'].get('decision')}",
            f"- parking_completed: {report['completion'].get('parking_completed')}",
            "",
            "## Metrics",
            "",
            f"- Taichu task-understanding time: "
            f"{report['durations'].get('taichu_task_understanding_s')} s",
            f"- Taichu total time: {report['durations'].get('taichu_total_s')}",
            f"- Planner time: {report['durations'].get('planner_s')}",
            f"- Skill execution time: {report['durations'].get('skill_execution_s')} s",
            f"- Token usage: {report['token_usage']}",
            "",
            "## Artifacts",
            "",
        ]
    )
    for key, value in _map(report.get("artifacts")).items():
        lines.append(f"- `{key}`: {value}")
    lines.extend(["", "## Limitations", ""])
    for item in report.get("limitations") or ():
        lines.append(f"- {item}")
    lines.append("")
    return "\n".join(lines)


def compare_episodes(
    baseline: Mapping[str, Any], candidate: Mapping[str, Any]
) -> dict:
    first = _comparison_dimensions(baseline)
    second = _comparison_dimensions(candidate)
    differences = sorted(
        key for key in set(first) | set(second) if first.get(key) != second.get(key)
    )
    return {
        "schema": "vln.experiment.compare.v1",
        "generated_at_utc": utc_now(),
        "baseline": baseline.get("experiment_id"),
        "candidate": candidate.get("experiment_id"),
        "differences": differences,
        "dimensions": {"baseline": first, "candidate": second},
        "note": (
            "differences identify changed dimensions; they do not prove that a "
            "re-run reproduces the same CARLA world"
        ),
    }


def _comparison_dimensions(episode: Mapping[str, Any]) -> dict:
    scenario = _map(episode.get("scenario"))
    reproducibility = _map(episode.get("reproducibility"))
    meta = _map(episode.get("meta"))
    graph = _map(episode.get("skill_graph"))
    graph_detail = _map(graph.get("detail"))
    planner = _map(_map(episode.get("planning")).get("planner"))
    return {
        "scenario": {
            "scenario_id": scenario.get("scenario_id"),
            "scenario_config_hash": scenario.get("scenario_config_hash"),
            "spawn": scenario.get("spawn"),
            "start_node": scenario.get("start_node"),
        },
        "target": {
            "bay_id": scenario.get("target_bay"),
            "slot_node_id": scenario.get("target_slot_node"),
        },
        "model": meta.get("model") or reproducibility.get("model"),
        "memory": meta.get("memory") or reproducibility.get("memory"),
        "code": {
            "branch": meta.get("git_branch"),
            "commit": meta.get("git_commit"),
        },
        "carla": meta.get("carla") or reproducibility.get("carla"),
        "runtime_parameters": reproducibility.get("runtime"),
        "planner": {
            "status": planner.get("status"),
            "gate_status": planner.get("gate_status"),
            "selected_plan_candidate_id": planner.get("selected_plan_candidate_id"),
        },
        "skill_graph": {
            "status": graph.get("status"),
            "graph_id": graph_detail.get("graph_id"),
            "graph_sha256": graph_detail.get("graph_sha256"),
        },
    }


def load_episodes(root: str | Path) -> tuple[list[dict], list[dict]]:
    base = Path(root)
    episodes: list[dict] = []
    errors: list[dict] = []
    if not base.is_dir():
        return episodes, [{"path": str(base), "error": "summary root is not a directory"}]
    for path in sorted(base.rglob("experiment_episode.json")):
        payload = load_json(path, default=None)
        if not isinstance(payload, Mapping):
            errors.append({"path": str(path), "error": "episode is not valid JSON"})
            continue
        record = dict(payload)
        record["_path"] = path.relative_to(base).as_posix()
        episodes.append(record)
    return episodes, errors


def summarize_episodes(
    episodes: Iterable[Mapping[str, Any]], *, root: str | Path
) -> dict:
    records = [dict(item) for item in episodes]
    total = len(records)
    terminal_counts: dict[str, int] = {}
    stage_counts: dict[str, dict[str, int]] = {
        name: {} for name in STAGE_ORDER
    }
    durations: list[float] = []
    taichu_task_durations: list[float] = []
    skill_durations: list[float] = []
    token_prompt = 0
    token_completion = 0
    token_total = 0
    token_available = 0
    config_groups: dict[str, dict] = {}
    compact: list[dict] = []

    for episode in records:
        terminal = _text(episode.get("terminal_state")) or "UNKNOWN"
        terminal_counts[terminal] = terminal_counts.get(terminal, 0) + 1
        for name in STAGE_ORDER:
            status = _stage_status(episode, name) or StageStatus.NOT_REACHED
            bucket = stage_counts[name]
            bucket[status] = bucket.get(status, 0) + 1
        duration = _number(episode.get("duration_s"))
        if duration is not None:
            durations.append(duration)
        model = _map(episode.get("model"))
        task_model = _map(model.get("task_understanding"))
        task_ms = task_model.get("model_duration_ms")
        if isinstance(task_ms, (int, float)):
            taichu_task_durations.append(float(task_ms) / 1000.0)
        skill_ms = model.get("skill_execution_duration_ms")
        if isinstance(skill_ms, (int, float)):
            skill_durations.append(float(skill_ms) / 1000.0)
        token = _map(model.get("token_usage"))
        if token.get("status") == "AVAILABLE":
            token_available += 1
            for key, field in (
                ("prompt_tokens", "prompt_tokens"),
                ("completion_tokens", "completion_tokens"),
                ("total_tokens", "total_tokens"),
            ):
                value = token.get(key)
                if isinstance(value, int):
                    if field == "prompt_tokens":
                        token_prompt += value
                    elif field == "completion_tokens":
                        token_completion += value
                    else:
                        token_total += value
        meta = _map(episode.get("meta"))
        config_hash = _text(meta.get("config_sha256")) or "unknown"
        scenario = _map(episode.get("scenario"))
        group = config_groups.setdefault(
            config_hash,
            {
                "config_sha256": config_hash,
                "scenario_id": scenario.get("scenario_id"),
                "target_bay": scenario.get("target_bay"),
                "target_slot_node": scenario.get("target_slot_node"),
                "model": meta.get("model"),
                "count": 0,
                "completed": 0,
                "terminal_states": {},
            },
        )
        group["count"] += 1
        if terminal == "COMPLETED":
            group["completed"] += 1
        group["terminal_states"][terminal] = group["terminal_states"].get(terminal, 0) + 1
        compact.append(
            {
                "path": episode.get("_path"),
                "experiment_id": episode.get("experiment_id"),
                "scenario_id": scenario.get("scenario_id"),
                "terminal_state": terminal,
                "termination_stage": episode.get("termination_stage"),
                "termination_code": episode.get("termination_code"),
                "duration_s": duration,
                "parking_completed": episode.get("parking_completed") is True,
                "stage_statuses": {
                    name: _stage_status(episode, name) for name in STAGE_ORDER
                },
                "config_sha256": config_hash,
            }
        )

    def count_status(name: str, statuses: Iterable[str]) -> int:
        wanted = set(statuses)
        return sum(value for key, value in stage_counts[name].items() if key in wanted)

    completed = terminal_counts.get("COMPLETED", 0)
    safe_stop = terminal_counts.get("SAFE_STOP", 0)
    blocked = terminal_counts.get("BLOCKED", 0)
    failed = terminal_counts.get("FAILED", 0)
    timeout = terminal_counts.get("TIMEOUT", 0)
    cancelled = terminal_counts.get("CANCELLED", 0)
    process_error = terminal_counts.get("PROCESS_ERROR", 0)
    external = terminal_counts.get("EXTERNAL_UNAVAILABLE", 0)
    not_completed = terminal_counts.get("NOT_COMPLETED", 0)
    not_run = terminal_counts.get("NOT_RUN", 0)
    grounding_reached = total - stage_counts[StageName.GROUNDING].get(
        StageStatus.NOT_REACHED, 0
    )
    planning_reached = total - stage_counts[StageName.PLANNING].get(
        StageStatus.NOT_REACHED, 0
    )
    execution_reached = total - stage_counts[StageName.EXECUTION].get(
        StageStatus.NOT_REACHED, 0
    )
    final_reached = total - stage_counts[StageName.FINAL_VERIFICATION].get(
        StageStatus.NOT_REACHED, 0
    )
    blockers = {
        "blocked_grounding": count_status(
            StageName.GROUNDING, (StageStatus.NOT_READY, StageStatus.CONFLICT)
        ),
        "blocked_occupancy_conflict": count_status(
            StageName.GROUNDING, (StageStatus.CONFLICT,)
        ),
        "planning_infeasible": count_status(StageName.PLANNING, (StageStatus.INFEASIBLE,)),
        "planning_failed": count_status(
            StageName.PLANNING, (StageStatus.PLANNING_FAILED,)
        ),
        "graph_validation_failed": count_status(
            StageName.SKILL_GRAPH, (StageStatus.VALIDATION_FAILED,)
        ),
        "graph_generation_failed": count_status(
            StageName.SKILL_GRAPH, (StageStatus.GENERATION_FAILED,)
        ),
        "kernel_authorization_failed": count_status(
            StageName.KERNEL, (StageStatus.AUTHORIZATION_FAILED,)
        ),
        "execution_failed": count_status(
            StageName.EXECUTION, (StageStatus.EXECUTION_FAILED,)
        ),
        "final_verification_failed": count_status(
            StageName.FINAL_VERIFICATION, (StageStatus.VERIFICATION_FAILED,)
        ),
    }
    denominator_note = "rates use the total experiment count unless stated otherwise"
    return {
        "schema": "vln.experiment.summary.v1",
        "generated_at_utc": utc_now(),
        "root": str(Path(root)),
        "experiment_count": total,
        "counts": {
            "completed": completed,
            "not_completed": not_completed,
            "safe_stop": safe_stop,
            "blocked": blocked,
            "failed": failed,
            "timeout": timeout,
            "cancelled": cancelled,
            "process_error": process_error,
            "external_unavailable": external,
            "not_run": not_run,
            **blockers,
        },
        "terminal_state_counts": terminal_counts,
        "denominators": {
            "total": total,
            "grounding_reached": grounding_reached,
            "planning_reached": planning_reached,
            "execution_reached": execution_reached,
            "final_verification_reached": final_reached,
        },
        "rates": {
            "task_completion_rate": _rate(completed, total),
            "planning_success_rate": _rate(
                count_status(StageName.PLANNING, (StageStatus.PLANNED,)),
                planning_reached,
            ),
            "execution_success_rate": _rate(
                count_status(StageName.EXECUTION, (StageStatus.EXECUTED,)),
                execution_reached,
            ),
            "safe_stop_rate": _rate(safe_stop, total),
            "safety_block_rate": _rate(safe_stop + blocked, total),
            "grounding_ready_rate": _rate(
                count_status(StageName.GROUNDING, (StageStatus.READY,)), grounding_reached
            ),
            "grounding_block_rate": _rate(blockers["blocked_grounding"], total),
            "planning_infeasible_rate": _rate(blockers["planning_infeasible"], total),
            "final_verification_pass_rate": _rate(
                count_status(
                    StageName.FINAL_VERIFICATION, (StageStatus.VERIFIED,)
                ),
                final_reached,
            ),
            "final_verification_failure_rate": _rate(
                blockers["final_verification_failed"],
                final_reached,
            ),
            "note": (
                "task_completion_rate counts only ParkingCompletionGate "
                "PARKING_COMPLETED; SAFE_STOP and blocked runs are not successes"
            ),
        },
        "stage_status_counts": stage_counts,
        "stage_failures": {
            name: {
                "failure_count": count_status(name, _FAILURE_STATUSES),
                "failure_rate": _rate(count_status(name, _FAILURE_STATUSES), total),
            }
            for name in STAGE_ORDER
        },
        "durations_s": {
            "total": _duration_stats(durations),
            "taichu_task_understanding": _duration_stats(taichu_task_durations),
            "skill_execution": _duration_stats(skill_durations),
            "planner": {"samples": 0, "note": "planner duration is not recorded"},
        },
        "token_usage": {
            "experiments_with_usage": token_available,
            "prompt_tokens": token_prompt if token_available else _UNAVAILABLE,
            "completion_tokens": token_completion if token_available else _UNAVAILABLE,
            "total_tokens": token_total if token_available else _UNAVAILABLE,
            "note": (
                "summed from recorded usage payloads; unavailable when no "
                "experiment recorded usage"
            ),
        },
        "config_groups": sorted(
            config_groups.values(), key=lambda item: item["config_sha256"]
        ),
        "episodes": compact,
        "denominator_note": denominator_note,
    }


def write_experiment_summary(root: str | Path) -> Path:
    base = Path(root)
    base.mkdir(parents=True, exist_ok=True)
    episodes, errors = load_episodes(base)
    summary = summarize_episodes(episodes, root=base)
    summary["episode_load_errors"] = errors
    json_path = base / "experiment_summary.json"
    md_path = base / "experiment_summary.md"
    write_json_atomic(json_path, summary)
    md_path.write_text(_summary_markdown(summary), encoding="utf-8")
    return json_path


def _summary_markdown(summary: Mapping[str, Any]) -> str:
    counts = _map(summary.get("counts"))
    rates = _map(summary.get("rates"))
    durations = _map(summary.get("durations_s"))
    total = _duration_stats_payload(durations.get("total"))
    lines = [
        "# AB-03-06 experiment summary",
        "",
        f"- Experiments: {summary.get('experiment_count')}",
        f"- Completed (ParkingCompletionGate): {counts.get('completed')}",
        f"- SAFE_STOP: {counts.get('safe_stop')}",
        f"- Blocked: {counts.get('blocked')} (grounding {counts.get('blocked_grounding')}, "
        f"occupancy conflict {counts.get('blocked_occupancy_conflict')}, "
        f"planning infeasible {counts.get('planning_infeasible')})",
        f"- Failed: {counts.get('failed')}",
        f"- Timeout / cancelled / process error: {counts.get('timeout')} / "
        f"{counts.get('cancelled')} / {counts.get('process_error')}",
        "",
        "## Rates",
        "",
        "| Metric | Value |",
        "|---|---|",
    ]
    for key, value in rates.items():
        if key == "note":
            continue
        lines.append(f"| {key} | {_pct(value)} |")
    lines.extend(
        [
            "",
            "## Latency",
            "",
            f"- Total mean: {total.get('mean')} s, P50: {total.get('p50')} s, "
            f"P95: {total.get('p95')} s ({total.get('note')})",
            "",
            "## Experiments",
            "",
            "| Experiment | Scenario | Terminal | Failed stage | Duration s | Completed |",
            "|---|---|---|---|---|---|",
        ]
    )
    for item in summary.get("episodes") or ():
        lines.append(
            "| {id} | {scenario} | {terminal} | {stage} | {duration} | {completed} |".format(
                id=item.get("experiment_id"),
                scenario=item.get("scenario_id"),
                terminal=item.get("terminal_state"),
                stage=item.get("termination_stage"),
                duration=item.get("duration_s"),
                completed=item.get("parking_completed"),
            )
        )
    lines.append("")
    if summary.get("episode_load_errors"):
        lines.extend(["## Load errors", ""])
        for item in summary["episode_load_errors"]:
            lines.append(f"- {item.get('path')}: {item.get('error')}")
        lines.append("")
    return "\n".join(lines)


def _duration_stats(values: list[float]) -> dict:
    stats = _duration_stats_payload(values)
    return stats


def _duration_stats_payload(value: Any) -> dict:
    if isinstance(value, Mapping):
        return dict(value)
    values = sorted(float(item) for item in value) if isinstance(value, list) else []
    if not values:
        return {
            "samples": 0,
            "mean": _UNAVAILABLE,
            "p50": _UNAVAILABLE,
            "p95": _UNAVAILABLE,
            "min": _UNAVAILABLE,
            "max": _UNAVAILABLE,
            "note": "no samples",
        }
    return {
        "samples": len(values),
        "mean": round(sum(values) / len(values), 3),
        "p50": _percentile(values, 50),
        "p95": _percentile(values, 95),
        "min": round(values[0], 3),
        "max": round(values[-1], 3),
        "sufficient_for_percentiles": len(values) >= 2,
        "note": (
            "percentiles computed"
            if len(values) >= 2
            else "insufficient samples: fewer than 2 experiments"
        ),
    }


def _percentile(sorted_values: list[float], percentile: int) -> float:
    rank = max(1, math.ceil(percentile / 100.0 * len(sorted_values)))
    return round(sorted_values[rank - 1], 3)


def _rate(numerator: float, denominator: float) -> float | None:
    if not denominator:
        return None
    return round(float(numerator) / float(denominator), 6)


def _pct(value: Any) -> str:
    if value is None:
        return _UNAVAILABLE
    if isinstance(value, (int, float)):
        return f"{value * 100:.2f}%"
    return str(value)


def _map(value: Any) -> Mapping[str, Any]:
    return value if isinstance(value, Mapping) else {}


def _text(value: Any) -> str | None:
    if isinstance(value, str) and value.strip():
        return value.strip()
    return None


def _number(value: Any) -> float | None:
    if isinstance(value, (int, float)) and math.isfinite(float(value)):
        return float(value)
    return None


def _md(value: str) -> str:
    return value.replace("|", "\\|").replace("\n", " ")