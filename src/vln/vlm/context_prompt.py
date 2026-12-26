"""Kernel persistent Context -> Taichu prompt block.

The Kernel carries its own Session/Context through ``planner.plan``. This module
is the intelligence-side boundary that decides which of those entries are still
useful for the current decision and serialises them into a clearly labelled
historical block. Kernel code carries generic state; it never encodes parking
business rules.

Rules enforced here:

* the current image and the current vehicle state stay in the instruction built
  by the caller and take priority over everything rendered here;
* a planning entry is an **unverified model candidate** and is never labelled
  ``confirmed``;
* an execution entry is real Kernel execution feedback, but it does not prove
  that the target is visible now or that its identity still holds;
* entries outside the recent-turn window are counted as stale and are not
  rendered as usable state;
* a missing/malformed Context or a revision mismatch fails closed instead of
  silently using possibly stale data;
* the rendered block is bounded by an entry limit and a character budget.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any, Mapping

__all__ = [
    "ContextPromptError",
    "SelectedContextEntry",
    "ContextSelection",
    "HistoricalExperienceEntry",
    "HistoricalExperienceSelection",
    "MAX_CONTEXT_ENTRIES",
    "MAX_CONTEXT_TURNS",
    "MAX_CONTEXT_CHARS",
    "MAX_HISTORICAL_EXPERIENCES",
    "MAX_HISTORICAL_CHARS",
    "MAX_HISTORICAL_SUMMARY_CHARS",
    "SKILL_APPROACH",
    "SKILL_TARGET_VERIFICATION",
    "SKILL_AUTONOMOUS_PARKING",
    "PROFILE_GENERIC",
    "PROFILE_APPROACH",
    "PROFILE_TARGET_VERIFICATION",
    "resolve_projection_profile",
    "select_context",
    "compose_prompt",
]

#: Skill identifiers carried in the Kernel planner request ``domain``.
SKILL_APPROACH = "vln.navigation.approach"
SKILL_TARGET_VERIFICATION = "vln.parking.target_verification"
SKILL_AUTONOMOUS_PARKING = "vln.parking.autonomous"

PROFILE_GENERIC = "generic"
PROFILE_APPROACH = "APPROACH"
PROFILE_TARGET_VERIFICATION = "TARGET_VERIFICATION"

#: Per-Skill projection profiles. ``allowed_kinds is None`` keeps every kind,
#: which is the historical behaviour for callers that do not declare a Skill.
#: ``keep_failed_any`` keeps a failed entry of any kind because a failure and
#: its recovery state stay decision-relevant for every Skill.
_PROFILES: dict[str, dict[str, object]] = {
    PROFILE_GENERIC: {
        "label": "通用",
        "allowed_kinds": None,
        "keep_failed_any": False,
        "keep_pose": False,
    },
    PROFILE_APPROACH: {
        "label": "APPROACH",
        "allowed_kinds": ("execution", "stage_transition"),
        "keep_failed_any": True,
        "keep_pose": True,
    },
    PROFILE_TARGET_VERIFICATION: {
        "label": "TARGET_VERIFICATION",
        "allowed_kinds": ("stage_transition",),
        "keep_failed_any": True,
        "keep_pose": False,
    },
}

#: Why an entry kind is excluded from a Skill profile.
_EXCLUSION_REASONS = {
    "planning": "未经验证的模型候选，已被后续执行反馈取代",
    "execution": "与当前目标证据判断无关的历史运动细节",
    "stage_transition": "与当前 Skill 决策无关的阶段快照",
    "experience_retrieval": "Memory 检索记录已在独立的历史经验块中渲染",
}


def resolve_projection_profile(
    skill: object = None,
    stage: object = None,
) -> str:
    """Map the Kernel request ``domain`` onto one projection profile.

    ``stage`` wins over ``skill`` for the shared autonomous-parking Skill,
    because ``vln.parking.autonomous`` is used by several stages and only the
    stage tells the projection that the request is a target-evidence round.
    """

    normalized_stage = stage.strip().upper() if isinstance(stage, str) else None
    if skill == SKILL_APPROACH or normalized_stage == "APPROACH":
        return PROFILE_APPROACH
    if (
        skill == SKILL_TARGET_VERIFICATION
        or normalized_stage == "TARGET_VERIFICATION"
    ):
        return PROFILE_TARGET_VERIFICATION
    return PROFILE_GENERIC


#: How many recent history entries may be rendered.
MAX_CONTEXT_ENTRIES = 8

#: Entries older than ``context.turn - MAX_CONTEXT_TURNS`` are stale.
MAX_CONTEXT_TURNS = 6

#: Character budget of the rendered context block.
MAX_CONTEXT_CHARS = 2600

#: Historical experience is an optional, bounded reference block.
MAX_HISTORICAL_EXPERIENCES = 3
MAX_HISTORICAL_CHARS = 1800
MAX_HISTORICAL_SUMMARY_CHARS = 320
_HISTORICAL_SOURCE = "agent_kernel_memory"
_HISTORICAL_SCHEMA_VERSION = 1
_HISTORICAL_APPLICABILITY = "historical_reference_only"

#: The only history kinds the Kernel writes today.
_ENTRY_KINDS = frozenset(
    {"planning", "execution", "stage_transition", "experience_retrieval"}
)

_SOURCE = "kernel.session.context.history"


class ContextPromptError(ValueError):
    """The Context cannot be used safely for a model prompt."""


def _non_blank(value: object) -> bool:
    return isinstance(value, str) and any(not ch.isspace() for ch in value)


def _required_int(value: object, name: str) -> int:
    if type(value) is not int or value < 0:
        raise ContextPromptError(f"{name} must be a non-negative int")
    return value


def _optional_mapping(value: object, name: str) -> Mapping[str, Any] | None:
    if value is None:
        return None
    if not isinstance(value, Mapping):
        raise ContextPromptError(f"{name} must be an object or null")
    return value


def _short(value: object, limit: int) -> str | None:
    if value is None:
        return None
    text = str(value).replace("\n", " ").replace("\r", " ").strip()
    if len(text) <= limit:
        return text
    return text[: max(0, limit - 1)] + "…"


def _domain_field(domain: Mapping[str, Any] | None, key: str) -> object:
    if domain is None:
        return None
    return domain.get(key)


@dataclass(frozen=True)
class SelectedContextEntry:
    """One history entry selected for the prompt, with its provenance."""

    turn: int
    kind: str
    status: str
    source: str
    verified: bool
    revision: int | None
    summary: str
    domain_target: object
    route_goal_node_id: object
    target_node_id: object
    moved_m: object
    stop_reason: object
    post_state: Mapping[str, Any] | None
    error_type: object
    error_message: object
    raw_preview: str | None

    def to_metadata(self) -> dict:
        return {
            "source": self.source,
            "turn": self.turn,
            "kind": self.kind,
            "status": self.status,
            "verified": self.verified,
            "revision": self.revision,
            "summary": self.summary,
            "target": self.domain_target,
            "route_goal_node_id": self.route_goal_node_id,
            "target_node_id": self.target_node_id,
            "moved_m": self.moved_m,
            "stop_reason": self.stop_reason,
            "post_state": (
                None if self.post_state is None else dict(self.post_state)
            ),
            "error_type": self.error_type,
            "error_message": self.error_message,
            "raw_output_preview": self.raw_preview,
        }

    def render(self) -> str:
        if self.kind == "planning":
            label = "planning/模型候选"
            verified = "否（未经验证的模型候选，不得升级为已确认事实）"
        elif self.kind == "experience_retrieval":
            label = "experience/历史经验检索记录"
            verified = "是（真实 Memory 检索记录；经验仅作历史参考，不代表当前事实）"
        elif self.kind == "execution":
            label = "execution/真实执行反馈"
            verified = "是（真实 Kernel 执行结果；不证明目标当前可见）"
        else:
            label = "domain/阶段状态"
            verified = "是（VLN-AVP 领域状态记录；不是视觉证据）"
        parts = [
            f"- turn={self.turn} kind={label} status={self.status} "
            f"verified={verified}"
        ]
        if self.revision is not None:
            parts[0] += f" revision={self.revision}"
        if self.summary:
            parts.append(f"  {self.summary}")
        return "\n".join(parts)


@dataclass(frozen=True)
class HistoricalExperienceEntry:
    """One bounded historical experience rendered as reference-only context."""

    experience_id: str
    source_session_id: str
    match_level: str
    matched_fields: tuple[str, ...]
    strategy_summary: str
    execution_result: str
    verification_status: str
    verifier_hash: str
    gate_decision_id: str
    applicability: str

    def to_metadata(self) -> dict:
        return {
            "experience_id": self.experience_id,
            "source_session_id": self.source_session_id,
            "match_level": self.match_level,
            "matched_fields": list(self.matched_fields),
            "strategy_summary": self.strategy_summary,
            "execution_result": self.execution_result,
            "verification": {
                "status": self.verification_status,
                "verifier_hash": self.verifier_hash,
                "gate_decision_id": self.gate_decision_id,
            },
            "applicability": self.applicability,
        }

    def render(self) -> str:
        return (
            f"- experience_id={self.experience_id} "
            f"match_level={self.match_level} "
            f"source_session={self.source_session_id}\n"
            f"  历史策略摘要：{_short(self.strategy_summary, MAX_HISTORICAL_SUMMARY_CHARS) or '无'}\n"
            f"  历史执行结果：{_short(self.execution_result, MAX_HISTORICAL_SUMMARY_CHARS) or '无'}\n"
            f"  验证来源：status={self.verification_status}; "
            f"verifier={self.verifier_hash}; gate={self.gate_decision_id}\n"
            f"  适用性：{self.applicability}（历史参考，不代表当前 CARLA 事实）"
        )


@dataclass(frozen=True)
class HistoricalExperienceSelection:
    """Validated, bounded view of ``domain.parking.historical_experience``."""

    schema_version: int
    source: str
    retrieval_status: str
    retrieved_at: str
    scene_query: Mapping[str, Any]
    experiences: tuple[HistoricalExperienceEntry, ...]
    applicability: str
    max_chars: int

    def to_metadata(self) -> dict:
        return {
            "schema_version": self.schema_version,
            "source": self.source,
            "retrieval_status": self.retrieval_status,
            "retrieved_at": self.retrieved_at,
            "scene_query": dict(self.scene_query),
            "experiences": [entry.to_metadata() for entry in self.experiences],
            "applicability": self.applicability,
            "max_chars": self.max_chars,
        }

    def render(self) -> str:
        query = self.scene_query
        header = (
            "【历史已验证泊车经验（仅作参考，不是当前事实）】\n"
            f"来源：{self.source}；retrieval_status={self.retrieval_status}；"
            f"retrieved_at={self.retrieved_at}\n"
            "当前场景查询："
            f"map_name={query.get('map_name')}; "
            f"target_type={query.get('target_type')}; "
            f"parking_type={query.get('parking_type')}\n"
            "以下经验来自其他已完成 Session 的持久化 Memory；"
            "它们不是当前图像证据，也不是当前车辆状态。"
        )
        footer = (
            "【历史经验使用规则】\n"
            "1. Historical verified experience is reference information only；"
            "历史经验不是当前事实。\n"
            "2. 只能把它当作可能的策略提示；必须根据当前视觉观察重新评估。\n"
            "3. 当前相机观察和当前车辆状态优先于历史经验。\n"
            "4. 不得假设历史障碍物、路线几何、车位身份或车辆位姿仍然存在。\n"
            "5. 历史经验与当前观察冲突时，忽略历史经验。\n"
            "6. 历史经验从不授权车辆运动；所有运动仍需现有规划、仲裁、"
            "Kernel Authorization 和执行链路。\n"
            "7. 不得把历史经验当作跨场景普适策略，也不得据此跳过目标身份、"
            "可见性、障碍物和安全验证。"
        )
        if not self.experiences:
            body = "- 当前没有可用的历史经验。"
            return f"{header}\n{body}\n{footer}"
        budget = max(0, self.max_chars - len(header) - len(footer) - 2)
        lines: list[str] = []
        used = 0
        for entry in self.experiences:
            line = entry.render()
            if used + len(line) + 1 > budget:
                remaining = budget - used - 1
                if remaining > 32:
                    lines.append(line[: remaining - 1] + "…")
                break
            lines.append(line)
            used += len(line) + 1
        if not lines:
            lines.append("- 历史经验因长度限制未渲染。")
        return f"{header}\n" + "\n".join(lines) + f"\n{footer}"


@dataclass(frozen=True)
class ContextSelection:
    """A bounded, provenance-preserving view of one Kernel Context."""

    session_id: str
    revision: int
    turn: int
    phase: str
    status: str
    current_task: Mapping[str, Any]
    progress: Mapping[str, Any]
    entries: tuple[SelectedContextEntry, ...]
    stale_count: int
    omitted_count: int
    max_chars: int
    historical_experience: HistoricalExperienceSelection | None = None
    profile: str = PROFILE_GENERIC
    skill: str | None = None
    stage: str | None = None
    excluded_by_kind: tuple[tuple[str, int], ...] = ()

    @property
    def truncated(self) -> bool:
        return self.stale_count > 0 or self.omitted_count > 0

    def _render_projection_header(self) -> str:
        if self.profile == PROFILE_GENERIC:
            return ""
        spec = _PROFILES.get(self.profile, _PROFILES[PROFILE_GENERIC])
        lines = [
            f"【Skill 上下文投影：{spec['label']}】",
            f"skill={self.skill or 'unresolved'}；stage={self.stage or 'unresolved'}；"
            f"profile={self.profile}",
            "以下历史块已按当前 Skill 过滤：只保留与该 Skill 当前决策直接相关的条目；"
            "当前图像、当前用户指令中的车辆状态优先于历史。",
        ]
        pose = self.current_task.get("pose")
        if spec.get("keep_pose") and isinstance(pose, Mapping):
            lines.append(
                "当前位姿（来自本轮 Kernel 请求 domain，不是历史）："
                f"x={pose.get('x')}, y={pose.get('y')}, yaw={pose.get('yaw')}；"
                f"frame_id={self.current_task.get('frame_id')}；"
                f"sim_time={self.current_task.get('sim_time')}；"
                f"image_sha256={self.current_task.get('image_sha256')}"
            )
        if self.profile == PROFILE_TARGET_VERIFICATION:
            lines.append(
                "目标证据：本轮多视角证据及其冲突由当前提示词中的证据块给出；"
                "历史条目不得替代当前视角的独立判断，也不得把未确认证据当作已确认目标。"
            )
        if self.excluded_by_kind:
            excluded = "；".join(
                f"{kind}={count}"
                f"（{_EXCLUSION_REASONS.get(kind, '不属于当前 Skill 的决策输入')}）"
                for kind, count in self.excluded_by_kind
            )
            lines.append(f"已排除条目：{excluded}")
        else:
            lines.append("已排除条目：无")
        return "\n".join(lines)

    def to_metadata(self) -> dict:
        return {
            "source": _SOURCE,
            "session_id": self.session_id,
            "context_revision": self.revision,
            "turn": self.turn,
            "phase": self.phase,
            "status": self.status,
            "current_task": dict(self.current_task),
            "progress": dict(self.progress),
            "selected_entries": [entry.to_metadata() for entry in self.entries],
            "selected_count": len(self.entries),
            "stale_count": self.stale_count,
            "omitted_count": self.omitted_count,
            "truncated": self.truncated,
            "max_chars": self.max_chars,
            "projection": {
                "profile": self.profile,
                "skill": self.skill,
                "stage": self.stage,
                "excluded_by_kind": dict(self.excluded_by_kind),
                "excluded_reasons": {
                    kind: _EXCLUSION_REASONS.get(kind, "不属于当前 Skill 的决策输入")
                    for kind, _count in self.excluded_by_kind
                },
            },
            "historical_experience": (
                None
                if self.historical_experience is None
                else self.historical_experience.to_metadata()
            ),
        }

    def render(self) -> str:
        target = self.current_task.get("target")
        target_kind = self.current_task.get("target_kind")
        goal = self.current_task.get("route_goal_node_id")
        round_index = self.current_task.get("round")
        task_line = "当前任务："
        if target is not None:
            task_line += f"目标 {target}"
            if target_kind:
                task_line += f"（{target_kind}）"
            task_line += "；"
        if goal is not None:
            task_line += f"路线目标节点 {goal}；"
        if round_index is not None:
            task_line += f"当前轮次 {round_index}；"
        task_line = task_line.rstrip("；") + "。"

        completed = self.progress.get("completed_executions")
        total_moved = self.progress.get("total_moved_m")
        last_target = self.progress.get("last_execution_target_node_id")
        progress_line = (
            f"任务进度：已完成执行 {completed} 次，累计位移 "
            f"{total_moved} m；最近执行目标节点 {last_target}。"
        )

        header = (
            "【Kernel 持久上下文（历史记录，不是当前图像证据）】\n"
            f"上下文来源：{_SOURCE}（session={self.session_id}, "
            f"revision={self.revision}, turn={self.turn}, phase={self.phase}, "
            f"status={self.status}）\n"
            f"{task_line}\n"
            f"{progress_line}\n"
            "历史条目（旧 → 新；planning 为未验证模型候选，execution 为真实执行反馈）："
        )
        projection_header = self._render_projection_header()
        if projection_header:
            header = projection_header + "\n" + header

        footer = (
            "【上下文使用规则】\n"
            "1. 当前图像和用户指令中的当前车辆状态优先于以上历史。\n"
            "2. planning 条目只是未经验证的模型候选，不得当作已确认事实或当前可见证据。\n"
            "3. execution 条目是真实执行反馈，但不证明目标当前可见、身份仍然成立。\n"
            "4. 当前图像与历史冲突时以当前图像为准，并如实输出本轮结论块。\n"
            "5. 以上历史不得替代本轮的目标身份、可见性和证据验证。"
        )
        if self.stale_count:
            header += (
                f"\n（已排除 {self.stale_count} 条超出最近轮次窗口的 stale 条目，"
                "不得作为当前状态使用）"
            )
        if self.omitted_count:
            header += (
                f"\n（因长度限制省略 {self.omitted_count} 条较早的有效条目）"
            )
        if not self.entries:
            header += "\n- 当前没有可用的历史条目。"

        budget = max(0, self.max_chars - len(header) - len(footer) - 2)
        lines: list[str] = []
        used = 0
        for entry in self.entries:
            line = entry.render()
            if used + len(line) + 1 > budget:
                remaining = budget - used - 1
                if remaining > 32:
                    lines.append(line[: remaining - 1] + "…")
                break
            lines.append(line)
            used += len(line) + 1

        body = "\n".join(lines) if lines else "- 无。"
        rendered = f"{header}\n{body}\n{footer}"
        if self.historical_experience is not None:
            rendered += "\n\n" + self.historical_experience.render()
        return rendered


def _entry_from_history(
    entry: Mapping[str, Any],
    *,
    index: int,
    session_id: str,
    previous_turn: int,
    previous_revision: int | None,
    context_revision: int,
    context_turn: int,
) -> SelectedContextEntry:
    kind = entry.get("kind")
    if kind not in _ENTRY_KINDS:
        raise ContextPromptError(
            f"history[{index}].kind must be one of {sorted(_ENTRY_KINDS)}"
        )
    turn = _required_int(entry.get("turn"), f"history[{index}].turn")
    if turn > context_turn:
        raise ContextPromptError(
            f"history[{index}].turn {turn} exceeds context turn {context_turn}"
        )
    if turn <= previous_turn:
        raise ContextPromptError(
            f"history[{index}].turn {turn} is not strictly increasing"
        )
    revision = entry.get("revision")
    if revision is not None:
        revision = _required_int(revision, f"history[{index}].revision")
        if revision > context_revision:
            raise ContextPromptError(
                f"history[{index}].revision {revision} exceeds context "
                f"revision {context_revision}"
            )
        if previous_revision is not None and revision <= previous_revision:
            raise ContextPromptError(
                f"history[{index}].revision {revision} is not increasing"
            )

    status = entry.get("status")
    if not _non_blank(status):
        raise ContextPromptError(f"history[{index}].status must be a non-blank str")
    domain = _optional_mapping(entry.get("domain"), f"history[{index}].domain")
    error = _optional_mapping(entry.get("error"), f"history[{index}].error")
    post_state = _optional_mapping(
        entry.get("post_state"), f"history[{index}].post_state"
    )

    error_type = None if error is None else error.get("type") or error.get("code")
    error_message = None if error is None else error.get("message")
    raw_preview = _short(entry.get("raw_output_preview"), 240)
    moved_m = entry.get("moved_m")
    stop_reason = entry.get("stop_reason")
    domain_target = _domain_field(domain, "target")
    route_goal = _domain_field(domain, "route_goal_node_id")
    target_node = _domain_field(domain, "target_node_id")

    if kind == "planning":
        verified = False
        pieces = []
        if domain_target is not None:
            pieces.append(f"目标={domain_target}")
        if route_goal is not None:
            pieces.append(f"路线目标节点={route_goal}")
        if raw_preview:
            pieces.append(f"模型输出预览={raw_preview!r}")
        if status == "failed" and (error_type or error_message):
            pieces.append(f"失败原因={error_type}: {error_message}")
        summary = "；".join(pieces) if pieces else "无摘要"
    elif kind == "stage_transition":
        verified = True
        parking = (
            domain.get("parking") if isinstance(domain, Mapping) else None
        )
        parking = parking if isinstance(parking, Mapping) else {}
        parking_target = parking.get("target")
        if isinstance(parking_target, Mapping):
            domain_target = (
                parking_target.get("bay_id")
                or parking_target.get("target_id")
                or domain_target
            )
        pieces = []
        if parking.get("current_stage") is not None:
            pieces.append(f"current_stage={parking.get('current_stage')}")
        if parking.get("completed_stages") is not None:
            pieces.append(
                "completed_stages="
                f"{list(parking.get('completed_stages') or ())}"
            )
        if domain_target is not None:
            pieces.append(f"目标={domain_target}")
        summary = "；".join(pieces) if pieces else "领域状态已记录"
    elif kind == "experience_retrieval":
        verified = True
        parking = (
            domain.get("parking") if isinstance(domain, Mapping) else None
        )
        parking = parking if isinstance(parking, Mapping) else {}
        historical = parking.get("historical_experience")
        historical = historical if isinstance(historical, Mapping) else {}
        experiences = historical.get("experiences")
        experiences = experiences if isinstance(experiences, list) else []
        experience_ids = [
            item.get("experience_id")
            for item in experiences
            if isinstance(item, Mapping) and item.get("experience_id")
        ]
        pieces = [
            "retrieval_status="
            f"{historical.get('retrieval_status')}",
            f"injected_count={len(experience_ids)}",
        ]
        if experience_ids:
            pieces.append("experience_ids=" + ",".join(experience_ids))
        summary = "；".join(pieces)
    else:
        verified = True
        pieces = []
        if domain_target is not None:
            pieces.append(f"目标={domain_target}")
        if route_goal is not None:
            pieces.append(f"路线目标节点={route_goal}")
        if target_node is not None:
            pieces.append(f"执行目标节点={target_node}")
        if moved_m is not None:
            pieces.append(f"位移={moved_m} m")
        if stop_reason is not None:
            pieces.append(f"停止原因={stop_reason}")
        if post_state:
            pieces.append(
                "post_state=("
                f"x={post_state.get('x')}, y={post_state.get('y')}, "
                f"yaw={post_state.get('yaw')}, speed={post_state.get('speed')})"
            )
        if status == "failed" and (error_type or error_message):
            pieces.append(f"失败原因={error_type}: {error_message}")
        summary = "；".join(pieces) if pieces else "无摘要"

    return SelectedContextEntry(
        turn=turn,
        kind=str(kind),
        status=str(status),
        source=_SOURCE,
        verified=verified,
        revision=revision,
        summary=summary,
        domain_target=domain_target,
        route_goal_node_id=route_goal,
        target_node_id=target_node,
        moved_m=moved_m,
        stop_reason=stop_reason,
        post_state=post_state,
        error_type=error_type,
        error_message=error_message,
        raw_preview=raw_preview,
    )


def _select_historical_experience(
    domain: object,
) -> HistoricalExperienceSelection | None:
    if not isinstance(domain, Mapping):
        return None
    parking = domain.get("parking")
    if not isinstance(parking, Mapping):
        return None
    raw = parking.get("historical_experience")
    if raw is None:
        return None
    if not isinstance(raw, Mapping):
        raise ContextPromptError(
            "domain.parking.historical_experience must be an object"
        )
    if raw.get("schema_version") != _HISTORICAL_SCHEMA_VERSION:
        raise ContextPromptError(
            "historical_experience.schema_version is unsupported"
        )
    if raw.get("source") != _HISTORICAL_SOURCE:
        raise ContextPromptError(
            "historical_experience.source is not agent_kernel_memory"
        )
    retrieval_status = raw.get("retrieval_status")
    if not _non_blank(retrieval_status):
        raise ContextPromptError(
            "historical_experience.retrieval_status must be non-blank"
        )
    # Only a matched block may influence the decision prompt. A no-match or
    # unavailable-memory block is informational and must not change the
    # original planning prompt.
    if retrieval_status != "matched":
        return None
    retrieved_at = raw.get("retrieved_at")
    if not _non_blank(retrieved_at):
        raise ContextPromptError(
            "historical_experience.retrieved_at must be non-blank"
        )
    applicability = raw.get("applicability")
    if applicability != _HISTORICAL_APPLICABILITY:
        raise ContextPromptError(
            "historical_experience.applicability must be "
            "historical_reference_only"
        )
    scene_query = raw.get("scene_query")
    if not isinstance(scene_query, Mapping):
        raise ContextPromptError(
            "historical_experience.scene_query must be an object"
        )
    raw_experiences = raw.get("experiences")
    if not isinstance(raw_experiences, list):
        raise ContextPromptError(
            "historical_experience.experiences must be an array"
        )
    if len(raw_experiences) > MAX_HISTORICAL_EXPERIENCES:
        raw_experiences = raw_experiences[:MAX_HISTORICAL_EXPERIENCES]

    entries: list[HistoricalExperienceEntry] = []
    for index, item in enumerate(raw_experiences):
        if not isinstance(item, Mapping):
            raise ContextPromptError(
                f"historical_experience.experiences[{index}] must be an object"
            )
        experience_id = item.get("experience_id")
        source_session_id = item.get("source_session_id")
        match_level = item.get("match_level")
        strategy_summary = item.get("strategy_summary")
        execution_result = item.get("execution_result")
        matched_fields = item.get("matched_fields")
        verification = item.get("verification")
        entry_applicability = item.get("applicability")
        if not _non_blank(experience_id) or not experience_id.startswith("pexp-"):
            raise ContextPromptError(
                f"historical_experience.experiences[{index}].experience_id "
                "must be a pexp-* string"
            )
        if not _non_blank(source_session_id):
            raise ContextPromptError(
                f"historical_experience.experiences[{index}].source_session_id "
                "must be non-blank"
            )
        if match_level not in ("exact", "strong"):
            raise ContextPromptError(
                f"historical_experience.experiences[{index}].match_level "
                "must be exact or strong"
            )
        if not isinstance(matched_fields, (list, tuple)) or not matched_fields:
            raise ContextPromptError(
                f"historical_experience.experiences[{index}].matched_fields "
                "must be a non-empty array"
            )
        if not all(_non_blank(field) for field in matched_fields):
            raise ContextPromptError(
                f"historical_experience.experiences[{index}].matched_fields "
                "must contain non-blank strings"
            )
        if not _non_blank(strategy_summary) or not _non_blank(execution_result):
            raise ContextPromptError(
                f"historical_experience.experiences[{index}] summaries "
                "must be non-blank"
            )
        if not isinstance(verification, Mapping):
            raise ContextPromptError(
                f"historical_experience.experiences[{index}].verification "
                "must be an object"
            )
        if verification.get("status") != "verified":
            raise ContextPromptError(
                f"historical_experience.experiences[{index}] is not verified"
            )
        verifier_hash = verification.get("verifier_hash")
        gate_decision_id = verification.get("gate_decision_id")
        if not _non_blank(verifier_hash) or not _non_blank(gate_decision_id):
            raise ContextPromptError(
                f"historical_experience.experiences[{index}] verification "
                "source is incomplete"
            )
        if entry_applicability != _HISTORICAL_APPLICABILITY:
            raise ContextPromptError(
                f"historical_experience.experiences[{index}].applicability "
                "must be historical_reference_only"
            )
        entries.append(
            HistoricalExperienceEntry(
                experience_id=str(experience_id),
                source_session_id=str(source_session_id),
                match_level=str(match_level),
                matched_fields=tuple(str(field) for field in matched_fields),
                strategy_summary=str(strategy_summary),
                execution_result=str(execution_result),
                verification_status="verified",
                verifier_hash=str(verifier_hash),
                gate_decision_id=str(gate_decision_id),
                applicability=str(entry_applicability),
            )
        )

    if not entries:
        return None

    return HistoricalExperienceSelection(
        schema_version=_HISTORICAL_SCHEMA_VERSION,
        source=_HISTORICAL_SOURCE,
        retrieval_status=str(retrieval_status),
        retrieved_at=str(retrieved_at),
        scene_query=dict(scene_query),
        experiences=tuple(entries),
        applicability=str(applicability),
        max_chars=MAX_HISTORICAL_CHARS,
    )


def select_context(
    context: object,
    *,
    request_revision: object = None,
    request_session_id: object = None,
    current_domain: Mapping[str, Any] | None = None,
    max_entries: int = MAX_CONTEXT_ENTRIES,
    max_turns: int = MAX_CONTEXT_TURNS,
    max_chars: int = MAX_CONTEXT_CHARS,
    skill: object = None,
    stage: object = None,
) -> ContextSelection:
    """Validate one Kernel Context and select the entries to render.

    Raises :class:`ContextPromptError` for a missing/malformed Context, a
    revision mismatch, or an inconsistent history. Never silently substitutes a
    previous Context for the current one.

    ``skill`` and ``stage`` come from the Kernel planner request ``domain``.
    They only choose a projection profile over the validated history; they
    never relax validation and never change the upstream Context.
    """

    if not isinstance(context, Mapping):
        raise ContextPromptError("context must be an object")
    if type(max_entries) is not int or max_entries < 1:
        raise ContextPromptError("max_entries must be a positive int")
    if type(max_turns) is not int or max_turns < 0:
        raise ContextPromptError("max_turns must be a non-negative int")
    if type(max_chars) is not int or max_chars < 512:
        raise ContextPromptError("max_chars must be an int >= 512")

    session_id = context.get("session_id")
    if not _non_blank(session_id):
        raise ContextPromptError("context.session_id must be a non-blank str")
    revision = _required_int(
        context.get("context_revision"), "context.context_revision"
    )
    turn = _required_int(context.get("turn"), "context.turn")
    phase = context.get("phase", "unknown")
    status = context.get("status", "unknown")
    if not _non_blank(phase):
        raise ContextPromptError("context.phase must be a non-blank str")
    if not _non_blank(status):
        raise ContextPromptError("context.status must be a non-blank str")

    if request_session_id is not None and request_session_id != session_id:
        raise ContextPromptError(
            "request session_id does not match the Context session_id"
        )
    if request_revision is not None and request_revision != revision:
        raise ContextPromptError(
            f"context revision mismatch: request={request_revision}, "
            f"context={revision}"
        )

    raw_history = context.get("history")
    if raw_history is None:
        raw_history = []
    if not isinstance(raw_history, list):
        raise ContextPromptError("context.history must be an array")

    parsed: list[SelectedContextEntry] = []
    previous_turn = -1
    previous_revision: int | None = None
    for index, item in enumerate(raw_history):
        if not isinstance(item, Mapping):
            raise ContextPromptError(f"history[{index}] must be an object")
        parsed_entry = _entry_from_history(
            item,
            index=index,
            session_id=session_id,
            previous_turn=previous_turn,
            previous_revision=previous_revision,
            context_revision=revision,
            context_turn=turn,
        )
        parsed.append(parsed_entry)
        previous_turn = parsed_entry.turn
        if parsed_entry.revision is not None:
            previous_revision = parsed_entry.revision

    if parsed and parsed[-1].turn != turn:
        raise ContextPromptError(
            f"context history ends at turn {parsed[-1].turn}, but Context turn "
            f"is {turn}; the Context is inconsistent"
        )

    profile = resolve_projection_profile(skill, stage)
    expected_skill = None if skill is None else str(skill)
    expected_stage = None if stage is None else str(stage)
    spec = _PROFILES[profile]
    allowed_kinds = spec["allowed_kinds"]
    keep_failed_any = bool(spec["keep_failed_any"])
    if allowed_kinds is None:
        projected = list(parsed)
        excluded_by_kind: dict[str, int] = {}
    else:
        allowed = set(allowed_kinds)
        projected = []
        excluded_by_kind = {}
        for entry in parsed:
            if entry.kind in allowed or (
                keep_failed_any and entry.status == "failed"
            ):
                projected.append(entry)
            else:
                excluded_by_kind[entry.kind] = (
                    excluded_by_kind.get(entry.kind, 0) + 1
                )

    cutoff = turn - max_turns
    recent = [entry for entry in projected if entry.turn >= cutoff]
    stale_count = len(projected) - len(recent)
    selected = recent[-max_entries:]
    omitted_count = len(recent) - len(selected)

    completed_executions = sum(
        1
        for entry in parsed
        if entry.kind == "execution" and entry.status == "completed"
    )
    total_moved = 0.0
    for entry in parsed:
        if entry.kind == "execution" and isinstance(entry.moved_m, (int, float)):
            total_moved += float(entry.moved_m)
    last_execution = next(
        (entry for entry in reversed(parsed) if entry.kind == "execution"), None
    )

    current_task: dict[str, Any] = {}
    if isinstance(current_domain, Mapping):
        for key in (
            "target",
            "target_kind",
            "route_goal_node_id",
            "round",
            "intent_id",
            "frame_id",
            "trigger",
        ):
            if key in current_domain:
                current_task[key] = current_domain.get(key)
        if spec.get("keep_pose"):
            for key in ("pose", "sim_time", "image_sha256"):
                if key in current_domain:
                    current_task[key] = current_domain.get(key)
    progress = {
        "completed_executions": completed_executions,
        "total_moved_m": round(total_moved, 3),
        "last_execution_target_node_id": (
            None
            if last_execution is None
            else (
                last_execution.target_node_id
                if last_execution.target_node_id is not None
                else last_execution.route_goal_node_id
            )
        ),
    }

    historical_experience = _select_historical_experience(
        context.get("domain")
    )

    return ContextSelection(
        session_id=str(session_id),
        revision=revision,
        turn=turn,
        phase=str(phase),
        status=str(status),
        current_task=current_task,
        progress=progress,
        entries=tuple(selected),
        stale_count=stale_count,
        omitted_count=omitted_count,
        max_chars=max_chars,
        historical_experience=historical_experience,
        profile=profile,
        skill=expected_skill,
        stage=expected_stage,
        excluded_by_kind=tuple(sorted(excluded_by_kind.items())),
    )


def compose_prompt(instruction: str, selection: ContextSelection) -> str:
    """Append the bounded historical block to the caller's current prompt."""

    if type(instruction) is not str or not instruction.strip():
        raise ContextPromptError("instruction must be a non-blank str")
    if not isinstance(selection, ContextSelection):
        raise ContextPromptError("selection must be a ContextSelection")
    return f"{instruction.rstrip()}\n\n{selection.render()}"
