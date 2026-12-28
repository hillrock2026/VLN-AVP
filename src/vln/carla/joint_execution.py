"""Execution adapter for one jointly feasible parking candidate.

The joint planner already evaluated the exact connector primitives. This
module turns that evaluated trajectory into the two inputs the existing live
navigation entry already understands:

* ``approach_endpoint_plan.json`` (the selected staging pose), and
* a fixed connector path consumed by the navigator's fixed-route mode.

No planner is called here. The path is the same sampled trajectory that the
production evaluator audited, so execution cannot silently replace it with a
fresh endpoint-based route.
"""

from __future__ import annotations

import json
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Mapping, Optional, Sequence

from vln.carla.alignment_reachability import terminal_kind_from_path
from vln.carla.approach_endpoint_execution import (
    ApproachExecutionTarget,
    ApproachTerminalError,
    TerminalFailureCode,
)
from vln.carla.route_arbitration import (
    RouteArbitrationResult,
    RouteArbitrationStatus,
    RouteCandidate,
)
from vln.carla.parking_verdict import (
    BAY11_SLOT_NODE_ID,
    PARKING_SLOT_NODE_ID,
)
from vln.carla.target_profiles import resolve_target_profile
from vln.parking.alignment import _point_in_polygon

__all__ = [
    "STATIC_PARKING_SLOT_NODE_IDS",
    "DynamicJointOnlyAdmission",
    "JointConnectorExecutionPlan",
    "validate_dynamic_joint_only_admission",
    "fixed_route_arbitration",
    "fixed_route_from_plan",
    "approach_stop_pose",
    "fixed_route_handler_kwargs",
    "fixed_route_permit_fields",
    "fixed_route_stop_from_plan",
    "joint_connector_plan_from_candidate",
    "load_joint_connector_plan",
    "require_live_start",
    "write_approach_endpoint_plan",
    "write_joint_connector_plan",
]

SCHEMA = "vln.carla.joint_connector_execution.v1"
_START_TOLERANCE_M = 0.05
_START_HEADING_TOLERANCE_DEG = 1.0
_END_TOLERANCE_M = 0.05
_END_HEADING_TOLERANCE_DEG = 1.0
_LIVE_START_TOLERANCE_M = 0.10
_LIVE_START_HEADING_TOLERANCE_DEG = 2.0
_STOPPED_SPEED_MPS = 0.05


def _finite(value: object, name: str) -> float:
    if type(value) is not int and type(value) is not float:
        raise ValueError(f"{name} must be a number")
    number = float(value)
    if not math.isfinite(number):
        raise ValueError(f"{name} must be finite")
    return number


def _wrap_deg(value: float) -> float:
    return (value + 180.0) % 360.0 - 180.0


@dataclass(frozen=True)
class JointConnectorExecutionPlan:
    """The evaluated connector trajectory plus its identity and endpoint."""

    candidate_id: str
    start_pose: tuple[float, float, float]
    staging_pose: tuple[float, float, float]
    endpoint_id: str
    connector_planner: str
    poses: tuple[tuple[float, float, float], ...]
    terminal_kind: str = ""
    source: str = "joint_candidate"

    def __post_init__(self) -> None:
        if type(self.candidate_id) is not str or not self.candidate_id.strip():
            raise ValueError("candidate_id must be a non-blank string")
        for name in ("start_pose", "staging_pose"):
            pose = getattr(self, name)
            if len(pose) != 3:
                raise ValueError(f"{name} must contain x, y and yaw_rad")
            for value in pose:
                _finite(value, name)
        if len(self.poses) < 2:
            raise ValueError("the connector trajectory needs at least two poses")
        first = self.poses[0]
        last = self.poses[-1]
        if math.hypot(first[0] - self.start_pose[0], first[1] - self.start_pose[1]) > _START_TOLERANCE_M:
            raise ValueError("the trajectory does not start at the recorded vehicle pose")
        if abs(_wrap_deg(math.degrees(first[2] - self.start_pose[2]))) > _START_HEADING_TOLERANCE_DEG:
            raise ValueError("the trajectory start heading differs from the recorded start")
        if math.hypot(last[0] - self.staging_pose[0], last[1] - self.staging_pose[1]) > _END_TOLERANCE_M:
            raise ValueError("the trajectory does not end at the staging pose")
        if abs(_wrap_deg(math.degrees(last[2] - self.staging_pose[2]))) > _END_HEADING_TOLERANCE_DEG:
            raise ValueError("the trajectory end heading differs from the staging heading")
        declared = self.terminal_kind
        if declared not in ("LINE", "ARC"):
            raise ValueError(
                "the joint plan must declare terminal_kind LINE or ARC; "
                "a missing or unknown kind has no Alignment margin"
            )
        evaluated = str(terminal_kind_from_path(self.poses).get("kind"))
        if evaluated != declared:
            raise ValueError(
                f"declared terminal_kind {declared} does not match the "
                f"evaluated trajectory terminal {evaluated}"
            )

    @property
    def path_xy(self) -> tuple[tuple[float, float], ...]:
        return tuple((pose[0], pose[1]) for pose in self.poses)

    def to_metadata(self) -> dict:
        return {
            "schema": SCHEMA,
            "candidate_id": self.candidate_id,
            "endpoint_id": self.endpoint_id,
            "connector_planner": self.connector_planner,
            "terminal_kind": self.terminal_kind,
            "start_pose": {
                "x": round(self.start_pose[0], 6),
                "y": round(self.start_pose[1], 6),
                "yaw_rad": round(self.start_pose[2], 9),
            },
            "staging_pose": {
                "x": round(self.staging_pose[0], 6),
                "y": round(self.staging_pose[1], 6),
                "yaw_rad": round(self.staging_pose[2], 9),
            },
            "poses": [
                [round(x, 6), round(y, 6), round(yaw, 9)]
                for x, y, yaw in self.poses
            ],
            "source": self.source,
        }


def _pose_from_mapping(
    value: Mapping[str, Any], *, name: str
) -> tuple[float, float, float]:
    if not isinstance(value, Mapping):
        raise ValueError(f"{name} must be an object")
    if "yaw_rad" in value:
        yaw = _finite(value["yaw_rad"], f"{name}.yaw_rad")
    elif "yaw_deg" in value:
        yaw = math.radians(_finite(value["yaw_deg"], f"{name}.yaw_deg"))
    else:
        raise ValueError(f"{name} has no yaw")
    return (
        _finite(value.get("x"), f"{name}.x"),
        _finite(value.get("y"), f"{name}.y"),
        yaw,
    )


def joint_connector_plan_from_candidate(candidate: Any) -> JointConnectorExecutionPlan:
    """Build the execution plan from one already-validated joint candidate."""

    metadata = (
        candidate if isinstance(candidate, Mapping) else candidate.to_metadata()
    )
    if not isinstance(metadata, Mapping):
        raise TypeError("candidate must be a joint candidate or its metadata")
    if not bool(metadata.get("feasible")):
        raise ValueError("only a feasible joint candidate can be executed")
    connector = metadata.get("connector")
    if not isinstance(connector, Mapping):
        raise ValueError("candidate has no connector result")
    terminal = connector.get("terminal")
    if not isinstance(terminal, Mapping):
        raise ValueError(
            "candidate connector has no terminal classification; the joint "
            "plan cannot define its Alignment margin"
        )
    terminal_kind = terminal.get("kind")
    if terminal_kind not in ("LINE", "ARC"):
        raise ValueError(
            "candidate connector terminal kind must be LINE or ARC, got "
            f"{terminal_kind!r}"
        )
    raw_poses = connector.get("path")
    if not isinstance(raw_poses, Sequence) or len(raw_poses) < 2:
        raise ValueError("candidate connector has no execution trajectory")
    poses: list[tuple[float, float, float]] = []
    for index, item in enumerate(raw_poses):
        if not isinstance(item, Sequence) or len(item) not in (2, 3):
            raise ValueError(f"trajectory pose {index} must be [x, y, yaw]")
        x = _finite(item[0], "trajectory.x")
        y = _finite(item[1], "trajectory.y")
        yaw = _finite(item[2], "trajectory.yaw_rad") if len(item) == 3 else 0.0
        poses.append((x, y, yaw))
    staging = metadata.get("staging_pose")
    if not isinstance(staging, Mapping):
        raise ValueError("candidate has no staging pose")
    staging_pose = _pose_from_mapping(staging, name="staging_pose")
    # The candidate's declared start pose is the provenance record captured
    # from the real vehicle. It is always read from the candidate, never
    # inferred from the evaluated path, so the plan keeps an independent
    # start-pose check.
    start = metadata.get("start_pose")
    if not isinstance(start, Mapping):
        raise ValueError("candidate has no start pose")
    start_pose = _pose_from_mapping(start, name="start_pose")
    # A two-component trajectory carries position only; its yaw is completed
    # from the declared pose. A three-component trajectory is kept verbatim:
    # the constructor below validates it against the declared pose, so a
    # mismatch is refused instead of being silently overwritten.
    if len(raw_poses[0]) == 2:
        poses[0] = (poses[0][0], poses[0][1], start_pose[2])
    if len(raw_poses[-1]) == 2:
        poses[-1] = (poses[-1][0], poses[-1][1], staging_pose[2])
    return JointConnectorExecutionPlan(
        candidate_id=str(metadata.get("candidate_id")),
        start_pose=start_pose,
        staging_pose=staging_pose,
        endpoint_id=str(staging.get("endpoint_id") or ""),
        connector_planner=str(
            metadata.get("connector_planner") or "vln.connector.analytic"
        ),
        poses=tuple(poses),
        terminal_kind=str(terminal_kind),
        source="joint_candidate",
    )


def fixed_route_from_plan(
    plan: JointConnectorExecutionPlan, *, start_node_id: str, goal_node_id: str
) -> tuple[list[str], list[list[float]]]:
    """The ``(node_ids, points)`` pair the production navigator consumes."""

    if not isinstance(plan, JointConnectorExecutionPlan):
        raise TypeError("plan must be a JointConnectorExecutionPlan")
    return (
        [str(start_node_id), str(goal_node_id)],
        [[pose[0], pose[1]] for pose in plan.poses],
    )


def write_approach_endpoint_plan(
    plan: JointConnectorExecutionPlan, path: str | Path
) -> Path:
    """Write the existing endpoint-plan schema consumed by live Approach."""

    if not isinstance(plan, JointConnectorExecutionPlan):
        raise TypeError("plan must be a JointConnectorExecutionPlan")
    payload = {
        "schema": "vln.carla.approach_feasibility.v1",
        "status": "selected",
        "selected": {
            "endpoint": {
                "endpoint_id": plan.endpoint_id,
                "x": round(plan.staging_pose[0], 6),
                "y": round(plan.staging_pose[1], 6),
                "yaw_rad": round(plan.staging_pose[2], 9),
                "source": "joint_candidate",
            },
            "joint_candidate_id": plan.candidate_id,
            "connector_planner": plan.connector_planner,
        },
    }
    target = Path(path)
    target.parent.mkdir(parents=True, exist_ok=True)
    target.write_text(
        json.dumps(payload, indent=2, sort_keys=True) + "\n", encoding="utf-8"
    )
    return target


def write_joint_connector_plan(
    plan: JointConnectorExecutionPlan, path: str | Path
) -> Path:
    target = Path(path)
    target.parent.mkdir(parents=True, exist_ok=True)
    target.write_text(
        json.dumps(plan.to_metadata(), indent=2, sort_keys=True) + "\n",
        encoding="utf-8",
    )
    return target


def load_joint_connector_plan(path: str | Path) -> JointConnectorExecutionPlan:
    try:
        payload = json.loads(Path(path).read_text(encoding="utf-8"))
    except (OSError, ValueError, TypeError) as error:
        raise ApproachTerminalError(
            TerminalFailureCode.ROUTE_PLANNING_FAILED,
            f"cannot read joint connector plan: {type(error).__name__}: {error}",
        ) from None
    if not isinstance(payload, Mapping) or payload.get("schema") != SCHEMA:
        raise ApproachTerminalError(
            TerminalFailureCode.ROUTE_PLANNING_FAILED,
            "joint connector plan has an unknown schema",
        )
    raw_poses = payload.get("poses")
    if not isinstance(raw_poses, Sequence) or len(raw_poses) < 2:
        raise ApproachTerminalError(
            TerminalFailureCode.ROUTE_PLANNING_FAILED,
            "joint connector plan has no trajectory",
        )
    poses = tuple(
        (
            _finite(item[0], "pose.x"),
            _finite(item[1], "pose.y"),
            _finite(item[2], "pose.yaw_rad"),
        )
        for item in raw_poses
    )
    terminal_kind = payload.get("terminal_kind")
    if terminal_kind not in ("LINE", "ARC"):
        raise ApproachTerminalError(
            TerminalFailureCode.ROUTE_PLANNING_FAILED,
            "joint connector plan has no terminal_kind LINE/ARC; the live "
            "Alignment margin is undefined",
        )
    try:
        return JointConnectorExecutionPlan(
            candidate_id=str(payload.get("candidate_id")),
            start_pose=_pose_from_mapping(payload.get("start_pose"), name="start_pose"),
            staging_pose=_pose_from_mapping(
                payload.get("staging_pose"), name="staging_pose"
            ),
            endpoint_id=str(payload.get("endpoint_id") or ""),
            connector_planner=str(
                payload.get("connector_planner") or "vln.connector.analytic"
            ),
            poses=poses,
            terminal_kind=str(terminal_kind),
            source=str(payload.get("source") or "joint_candidate"),
        )
    except ValueError as error:
        raise ApproachTerminalError(
            TerminalFailureCode.ROUTE_PLANNING_FAILED, str(error)
        ) from None

def require_live_start(
    plan: JointConnectorExecutionPlan,
    *,
    x: float,
    y: float,
    yaw_rad: float,
    speed_mps: float,
    position_tolerance_m: float = _LIVE_START_TOLERANCE_M,
    heading_tolerance_deg: float = _LIVE_START_HEADING_TOLERANCE_DEG,
    stopped_speed_mps: float = _STOPPED_SPEED_MPS,
) -> dict:
    """Refuse execution unless the live pose still matches the candidate start.

    The candidate was evaluated from a specific measured start pose. If the
    live vehicle has moved (or a different spawn was used), the evaluated
    connector is no longer the actual path, so the plan is refused instead of
    being re-planned. Returns the recorded check for the evidence bundle.
    """

    if not isinstance(plan, JointConnectorExecutionPlan):
        raise TypeError("plan must be a JointConnectorExecutionPlan")
    live = (_finite(x, "x"), _finite(y, "y"), _finite(yaw_rad, "yaw_rad"))
    speed = _finite(speed_mps, "speed_mps")
    position_error = math.hypot(
        live[0] - plan.start_pose[0], live[1] - plan.start_pose[1]
    )
    heading_error = abs(_wrap_deg(math.degrees(live[2] - plan.start_pose[2])))
    reasons: list[str] = []
    if position_error > float(position_tolerance_m) + 1e-9:
        reasons.append(
            f"live_start_position_error:{position_error:.4f}>"
            f"{float(position_tolerance_m):.4f}"
        )
    if heading_error > float(heading_tolerance_deg) + 1e-9:
        reasons.append(
            f"live_start_heading_error:{heading_error:.3f}>"
            f"{float(heading_tolerance_deg):.3f}"
        )
    if speed > float(stopped_speed_mps) + 1e-9:
        reasons.append(
            f"live_start_not_stopped:{speed:.3f}>{float(stopped_speed_mps):.3f}"
        )
    metadata = {
        "candidate_id": plan.candidate_id,
        "candidate_start_pose": {
            "x": round(plan.start_pose[0], 6),
            "y": round(plan.start_pose[1], 6),
            "yaw_rad": round(plan.start_pose[2], 9),
        },
        "live_pose": {
            "x": round(live[0], 6),
            "y": round(live[1], 6),
            "yaw_rad": round(live[2], 9),
            "speed_mps": round(speed, 6),
        },
        "position_error_m": round(position_error, 6),
        "heading_error_deg": round(heading_error, 6),
        "position_tolerance_m": float(position_tolerance_m),
        "heading_tolerance_deg": float(heading_tolerance_deg),
        "stopped_speed_mps": float(stopped_speed_mps),
        "ok": not reasons,
        "reasons": reasons,
    }
    if reasons:
        raise ApproachTerminalError(
            TerminalFailureCode.TERMINAL_START_INFEASIBLE,
            "live vehicle pose does not match the joint candidate start: "
            + "; ".join(reasons),
        )
    return metadata


#: The parking slots that own static measured graph approach nodes. A bound
#: slot outside this set is a dynamically bridged target: it has no static
#: graph route and may only run in dynamic joint-only mode.
STATIC_PARKING_SLOT_NODE_IDS = frozenset(
    {PARKING_SLOT_NODE_ID, BAY11_SLOT_NODE_ID}
)


@dataclass(frozen=True)
class DynamicJointOnlyAdmission:
    """The validated dynamic-target chain that replaces graph admission.

    Carries only measured or evaluated data: the bound dynamic identity, the
    registered production profile's approach/entry geometry and the evaluated
    joint connector plan. No static graph node is referenced or invented; the
    static graph keeps no role as this target's execution-eligibility proxy.
    """

    bay_id: str
    slot_node_id: str
    approach_node_id: str
    candidate_id: str
    endpoint_id: str
    start_pose: tuple[float, float, float]
    staging_pose: tuple[float, float, float]
    entry_xy: tuple[float, float]
    pose_count: int
    path_length_m: float
    checks: tuple[str, ...]

    def to_metadata(self) -> dict:
        return {
            "schema": "vln.carla.dynamic_joint_only_admission.v1",
            "mode": "dynamic_joint_only",
            "bay_id": self.bay_id,
            "slot_node_id": self.slot_node_id,
            "approach_node_id": self.approach_node_id,
            "candidate_id": self.candidate_id,
            "endpoint_id": self.endpoint_id,
            "start_pose": {
                "x": round(self.start_pose[0], 6),
                "y": round(self.start_pose[1], 6),
                "yaw_rad": round(self.start_pose[2], 9),
            },
            "staging_pose": {
                "x": round(self.staging_pose[0], 6),
                "y": round(self.staging_pose[1], 6),
                "yaw_rad": round(self.staging_pose[2], 9),
            },
            "entry_xy": [round(self.entry_xy[0], 6), round(self.entry_xy[1], 6)],
            "pose_count": self.pose_count,
            "path_length_m": round(self.path_length_m, 6),
            "checks": list(self.checks),
            "semantics": (
                "no static graph route is planned or consulted for this "
                "target; the evaluated joint connector trajectory is the "
                "executed route and the pre-execution safety gate, the "
                "single-use Kernel permit and parking.move remain the only "
                "motion authority"
            ),
        }


def validate_dynamic_joint_only_admission(
    *,
    binding: Any,
    plan: JointConnectorExecutionPlan,
    task_start_pose: Optional[Sequence[Optional[float]]] = None,
    start_position_tolerance_m: float = _LIVE_START_TOLERANCE_M,
    start_heading_tolerance_deg: float = _LIVE_START_HEADING_TOLERANCE_DEG,
) -> DynamicJointOnlyAdmission:
    """Admission control for the dynamic joint-only navigation mode.

    Every condition is checked fail-closed with a specific reason; there is
    no fallback to a static identity and no silent acceptance:

    * the binding is ``bound`` on a dynamically registered slot (a static
      slot is rejected: it owns a graph route and must use it);
    * the joint plan was built for exactly this bound target;
    * a measured production profile is registered for the identity and
      carries a finite Entry point;
    * the evaluated staging pose lies outside the measured bay polygon;
    * the plan's recorded start pose matches the task's declared start
      (position always; heading when the task declares one). The live
      vehicle is still checked separately by :func:`require_live_start`.
    """

    checks: list[str] = []
    status = getattr(binding, "status", None)
    bay_id = getattr(binding, "bay_id", None)
    slot_node_id = getattr(binding, "slot_node_id", None)
    if status != "bound":
        raise ValueError(f"binding status {status!r} is not bound")
    if type(bay_id) is not str or not bay_id.strip():
        raise ValueError("bound binding must carry bay_id")
    if type(slot_node_id) is not str or not slot_node_id.strip():
        raise ValueError("bound binding must carry slot_node_id")
    if slot_node_id in STATIC_PARKING_SLOT_NODE_IDS:
        raise ValueError(
            f"slot {slot_node_id!r} owns a static graph approach; static "
            "targets must use the static graph route, not dynamic joint-only "
            "mode"
        )
    checks.append("binding_bound_dynamic_slot")
    if not isinstance(plan, JointConnectorExecutionPlan):
        raise TypeError("plan must be a JointConnectorExecutionPlan")
    plan_bay_id = plan.candidate_id.split(":", 1)[0]
    if plan_bay_id != bay_id:
        raise ValueError(
            f"joint plan {plan.candidate_id!r} was not built for the bound "
            f"target {bay_id!r}"
        )
    checks.append("plan_identity_matches_binding")
    profile = resolve_target_profile(bay_id, slot_node_id)
    if profile is None:
        raise ValueError(
            "no measured production target profile registered for "
            f"{bay_id!r}/{slot_node_id!r}"
        )
    approach_node_id = str(profile.approach_node_id)
    if not approach_node_id.strip():
        raise ValueError("registered profile has no approach node id")
    checks.append("measured_profile_registered")
    staging_xy = (plan.staging_pose[0], plan.staging_pose[1])
    if _point_in_polygon(staging_xy[0], staging_xy[1], profile.bay_polygon):
        raise ValueError(
            "joint plan staging pose is inside the measured bay polygon"
        )
    checks.append("staging_outside_bay_polygon")
    entry_xy = (
        _finite(profile.entry_xy[0], "profile.entry_xy.x"),
        _finite(profile.entry_xy[1], "profile.entry_xy.y"),
    )
    checks.append("entry_geometry_finite")
    poses = plan.poses
    path_length_m = float(
        sum(
            math.hypot(
                poses[index + 1][0] - poses[index][0],
                poses[index + 1][1] - poses[index][1],
            )
            for index in range(len(poses) - 1)
        )
    )
    if task_start_pose is not None:
        task_x = _finite(task_start_pose[0], "task_start_pose.x")
        task_y = _finite(task_start_pose[1], "task_start_pose.y")
        position_error = math.hypot(
            plan.start_pose[0] - task_x, plan.start_pose[1] - task_y
        )
        if position_error > start_position_tolerance_m:
            raise ValueError(
                "joint plan start pose is "
                f"{position_error:.3f} m from the task start "
                f"(tolerance {start_position_tolerance_m:.3f} m)"
            )
        checks.append("plan_start_matches_task_start_position")
        task_yaw = (
            task_start_pose[2]
            if len(task_start_pose) > 2 and task_start_pose[2] is not None
            else None
        )
        if task_yaw is not None:
            task_yaw = _finite(task_yaw, "task_start_pose.yaw_rad")
            heading_error = abs(
                _wrap_deg(
                    math.degrees(plan.start_pose[2] - float(task_yaw))
                )
            )
            if heading_error > start_heading_tolerance_deg:
                raise ValueError(
                    "joint plan start heading differs from the task start "
                    f"by {heading_error:.3f} deg (tolerance "
                    f"{start_heading_tolerance_deg:.3f} deg)"
                )
            checks.append("plan_start_matches_task_start_heading")
    return DynamicJointOnlyAdmission(
        bay_id=bay_id,
        slot_node_id=slot_node_id,
        approach_node_id=approach_node_id,
        candidate_id=plan.candidate_id,
        endpoint_id=plan.endpoint_id,
        start_pose=tuple(float(value) for value in plan.start_pose),
        staging_pose=tuple(float(value) for value in plan.staging_pose),
        entry_xy=entry_xy,
        pose_count=len(poses),
        path_length_m=path_length_m,
        checks=tuple(checks),
    )


def fixed_route_arbitration(
    *,
    start_node_id: str,
    goal_node_id: str,
    points: Sequence[Sequence[float]],
    direction: str = "fixed_joint_connector",
) -> RouteArbitrationResult:
    """Wrap an evaluated joint connector as a selected execution route.

    The joint candidate is the authority. This result carries the node
    identity and the verbatim point sequence into the existing execution
    entry; it selects no new edge and does not consult the graph.
    """

    checked = tuple((float(point[0]), float(point[1])) for point in points)
    if len(checked) < 2:
        raise ValueError("a joint connector needs at least two points")
    distance = sum(
        math.hypot(
            checked[index + 1][0] - checked[index][0],
            checked[index + 1][1] - checked[index][1],
        )
        for index in range(len(checked) - 1)
    )
    bearing = math.atan2(
        checked[1][1] - checked[0][1], checked[1][0] - checked[0][0]
    )
    candidate = RouteCandidate(
        from_node_id=str(start_node_id),
        to_node_id=str(goal_node_id),
        distance_m=distance,
        bearing_rad=bearing,
        relative_turn_rad=0.0,
        turn_class="STRAIGHT",
        reachable=True,
        matches_direction=True,
        route_node_ids=(str(goal_node_id),),
        rejection_reason=None,
    )
    return RouteArbitrationResult(
        status=RouteArbitrationStatus.SELECTED,
        reason="joint candidate: evaluated connector executed verbatim",
        model_direction=direction,
        pose=None,
        matched_node_id=str(start_node_id),
        matched_node_distance_m=0.0,
        candidates=(candidate,),
        selected=candidate,
        route_node_ids=(str(start_node_id), str(goal_node_id)),
        route_points=checked,
    )


def fixed_route_permit_fields(
    *,
    fixed_route=None,
    fixed_target_pose=None,
    skip_terminal_suffix: bool = False,
    terminal_fine: bool = False,
) -> dict:
    """Serialize the fixed-route fields carried by the single-use permit.

    The Kernel-invoked handler runs in the navigator process and receives the
    permit context verbatim. Keeping the conversion in one tested helper makes
    it impossible to authorize the route intent while dropping the evaluated
    trajectory on the way to the controller.
    """

    return {
        "fixed_route": (
            None
            if fixed_route is None
            else (
                [str(node) for node in fixed_route[0]],
                [
                    [float(point[0]), float(point[1])]
                    for point in fixed_route[1]
                ],
            )
        ),
        "fixed_target_pose": (
            None
            if fixed_target_pose is None
            else [float(value) for value in fixed_target_pose]
        ),
        "skip_terminal_suffix": bool(skip_terminal_suffix),
        "terminal_fine": bool(terminal_fine),
    }


def fixed_route_handler_kwargs(context: Mapping[str, Any]) -> dict:
    """Read the fixed-route fields from a permit context for ``_drive_segment``."""

    if not isinstance(context, Mapping):
        raise TypeError("permit context must be a mapping")
    raw_route = context.get("fixed_route")
    fixed_route = None
    if raw_route is not None:
        if (
            not isinstance(raw_route, Sequence)
            or len(raw_route) != 2
        ):
            raise ValueError("permit fixed_route must be (node_ids, points)")
        nodes, points = raw_route
        fixed_route = ([str(node) for node in nodes], [list(point) for point in points])
    raw_target = context.get("fixed_target_pose")
    fixed_target_pose = (
        None if raw_target is None else [float(value) for value in raw_target]
    )
    return {
        "fixed_route": fixed_route,
        "fixed_target_pose": fixed_target_pose,
        "skip_terminal_suffix": bool(context.get("skip_terminal_suffix")),
        "terminal_fine": bool(context.get("terminal_fine")),
    }


def approach_stop_pose(
    plan: JointConnectorExecutionPlan, *, offset_m: float
) -> tuple[float, float, float]:
    """The point ``offset_m`` before the evaluated staging pose.

    This is a point on the candidate's own trajectory, not a re-planned
    endpoint. The production Alignment stage finishes the exact staging pose
    from here; the connector therefore stops at the Alignment envelope edge.
    """

    if not isinstance(plan, JointConnectorExecutionPlan):
        raise TypeError("plan must be a JointConnectorExecutionPlan")
    offset = _finite(offset_m, "offset_m")
    if offset < 0.0:
        raise ValueError("offset_m must be non-negative")
    points = [(pose[0], pose[1]) for pose in plan.poses]
    lengths = [
        math.hypot(
            points[index + 1][0] - points[index][0],
            points[index + 1][1] - points[index][1],
        )
        for index in range(len(points) - 1)
    ]
    total = sum(lengths)
    if offset >= total:
        raise ValueError("offset_m must be shorter than the connector")
    remaining = total - offset
    travelled = 0.0
    for index, length in enumerate(lengths):
        if travelled + length >= remaining - 1e-12:
            fraction = (remaining - travelled) / length if length > 0.0 else 0.0
            x0, y0 = points[index]
            x1, y1 = points[index + 1]
            x = x0 + (x1 - x0) * fraction
            y = y0 + (y1 - y0) * fraction
            yaw = math.atan2(y1 - y0, x1 - x0)
            return (x, y, yaw)
        travelled += length
    return plan.poses[-1]


def fixed_route_stop_from_plan(
    plan: JointConnectorExecutionPlan,
    *,
    start_node_id: str,
    goal_node_id: str,
    stop_offset_m: float,
) -> tuple[list[str], list[list[float]], tuple[float, float, float]]:
    """The truncated ``(node_ids, points, stop_pose)`` for the joint Approach."""

    stop_pose = approach_stop_pose(plan, offset_m=stop_offset_m)
    source = [(pose[0], pose[1]) for pose in plan.poses]
    lengths = [
        math.hypot(
            source[index + 1][0] - source[index][0],
            source[index + 1][1] - source[index][1],
        )
        for index in range(len(source) - 1)
    ]
    remaining = sum(lengths) - _finite(stop_offset_m, "stop_offset_m")
    points: list[list[float]] = [[source[0][0], source[0][1]]]
    travelled = 0.0
    for index, length in enumerate(lengths):
        if travelled + length >= remaining - 1e-12:
            fraction = (remaining - travelled) / length if length > 0.0 else 0.0
            x0, y0 = source[index]
            x1, y1 = source[index + 1]
            points.append(
                [x0 + (x1 - x0) * fraction, y0 + (y1 - y0) * fraction]
            )
            return [str(start_node_id), str(goal_node_id)], points, stop_pose
        travelled += length
        points.append([source[index + 1][0], source[index + 1][1]])
    return [str(start_node_id), str(goal_node_id)], points, stop_pose
