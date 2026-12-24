#!/usr/bin/env python3
"""CAP-SIM-LOOP-13-C1-R4-RUN-04: offline replay of RUN-03 phase 0.

Reads the archived real CARLA RUN-03 staging transaction/phase input, builds a
fake-world ground probe session from the recorded NONE-labelled floor hits,
and re-evaluates the original 0.1148 m action with the current action-aware
ground probe logic.  This is OFFLINE REPLAY over a FAKE WORLD: it does not
connect to CARLA, the Agent-Kernel, or execute any vehicle motion.
"""

from __future__ import annotations

import argparse
import json
import math
import sys
from datetime import datetime, timezone
from pathlib import Path
from types import SimpleNamespace

REPO_ROOT = Path(__file__).resolve().parents[1]
if str(REPO_ROOT / "src") not in sys.path:
    sys.path.insert(0, str(REPO_ROOT / "src"))

from vln.carla import reposition_safety as rs  # noqa: E402
from vln.carla.parking_verdict import PARKING_FOOTPRINT  # noqa: E402
from vln.carla.route_control import MAX_GROUND_Z  # noqa: E402

DEFAULT_RUN03_DIR = (
    REPO_ROOT
    / "artifacts"
    / "cap-sim-loop-13-c1-r4-run-03"
    / "run-20261222T011024Z"
)
DEFAULT_OUTPUT_DIR = (
    REPO_ROOT / "artifacts" / "cap-sim-loop-13-c1-r4-run-04-offline-replay"
)


class _FakeLocation:
    def __init__(self, x=0.0, y=0.0, z=0.0):
        self.x, self.y, self.z = float(x), float(y), float(z)


_FAKE_CARLA = SimpleNamespace(Location=_FakeLocation)


class _FakeWorldSession:
    """Offline fake world: no CARLA server, no motion, no Kernel calls."""

    def __init__(self, *, hit_z=5.8012, hit_label="none", floor_z=None):
        self.hit_z = float(hit_z)
        self.hit_label = hit_label
        self.legacy_floor_z = floor_z
        self.ray_calls = 0
        self.floor_calls = 0

    def ray_hit(self, start, end):
        self.ray_calls += 1
        return None

    def floor_at(self, x, y, z=7.0):
        self.floor_calls += 1
        return self.legacy_floor_z

    def floor_hit(self, x, y, z=7.0):
        self.floor_calls += 1
        return {
            "hit_position": [float(x), float(y), self.hit_z],
            "label": self.hit_label,
        }


def _target():
    return SimpleNamespace(
        bay_id="bay03",
        slot_node_id="park_slot",
        footprint=PARKING_FOOTPRINT,
        obstacle_points=((100.0, 100.0),),
        bay_polygon=((90.0, 90.0), (95.0, 90.0), (95.0, 95.0), (90.0, 95.0)),
        tolerances=SimpleNamespace(
            stop_speed_mps=0.05,
            obstacle_clearance_m=0.20,
            boundary_clearance_m=0.10,
        ),
    )


def _ego_geometry():
    return {
        "location": {"x": 0.0, "y": 0.0, "z": 0.0},
        "rotation_deg": {"pitch": 0.0, "yaw": 0.0, "roll": 0.0},
        "extent": {
            "x": PARKING_FOOTPRINT.half_length,
            "y": PARKING_FOOTPRINT.half_width,
            "z": 0.7702,
        },
    }


def _command(*, steer, reverse):
    return SimpleNamespace(
        steer=float(steer),
        reverse=bool(reverse),
        throttle=0.0,
        brake=0.0,
        done=False,
        to_metadata=lambda: {
            "steer": round(float(steer), 4),
            "reverse": bool(reverse),
            "done": False,
        },
    )


def _load_phase0(run_dir: Path):
    tx_path = run_dir / "alignment" / "kernel_bridge_transactions.jsonl"
    staging_path = run_dir / "alignment" / "calibration_staging.json"
    transactions = [
        json.loads(line)
        for line in tx_path.read_text(encoding="utf-8").splitlines()
        if line.strip()
    ]
    tx = next(
        item
        for item in transactions
        if str(item.get("request_id", "")).startswith(
            "cap07b-03-calstage-p00-req"
        )
    )
    vehicle = tx["vehicle"]
    record = next(
        item
        for item in vehicle["records"]
        if item.get("record_kind") == "dynamic_safety_stop"
    )
    staging = json.loads(staging_path.read_text(encoding="utf-8"))
    phase_meta = staging["execution"]["record"]["phases"][0]
    return tx, vehicle, record, phase_meta


def _check(session, *, state, phase, command, action_distance_m):
    return rs.check_reposition_dynamic_safety(
        session=session,
        target=_target(),
        phase=phase,
        current_state=state,
        command=command,
        carla_module=_FAKE_CARLA,
        stop_distance_m=1.0,
        obstacle_clearance_m=0.20,
        floor_probe_z=7.0,
        max_ground_z=MAX_GROUND_Z,
        ego_geometry=_ego_geometry(),
        ego_hull_margin_m=0.0,
        action_distance_m=action_distance_m,
    )


def _result_summary(result):
    metadata = result.metadata
    return {
        "status": result.status,
        "reason_code": result.reason_code,
        "reasons": list(result.reasons),
        "ground_probe_mode": metadata.get("ground_probe_mode"),
        "action_distance_m": metadata.get("action_distance_m"),
        "stopping_extension_m": metadata.get("stopping_extension_m"),
        "action_reachable_distance_m": metadata.get(
            "action_reachable_distance_m"
        ),
        "max_ground_z": metadata.get("max_ground_z"),
        "ground_geometry_corroboration": metadata.get(
            "ground_geometry_corroboration"
        ),
        "ground_probes": metadata.get("ground_probes"),
        "ground_probe_diagnostics": metadata.get(
            "ground_probe_diagnostics"
        ),
        "unknowns": metadata.get("unknowns"),
        "violations": metadata.get("violations"),
        "errors": metadata.get("errors"),
    }


def replay(run_dir: Path) -> dict:
    tx, vehicle, record, phase_meta = _load_phase0(run_dir)
    original_safety = record["dynamic_safety"]
    points = tuple(
        tuple(float(v) for v in point) for point in phase_meta["points"]
    )
    cumulative = [0.0]
    for (x0, y0), (x1, y1) in zip(points, points[1:]):
        cumulative.append(
            cumulative[-1] + math.hypot(x1 - x0, y1 - y0)
        )
    control_length = cumulative[-1]
    phase = SimpleNamespace(
        phase_index=int(phase_meta["phase_index"]),
        direction=str(phase_meta["direction"]),
        reverse=bool(phase_meta["reverse"]),
        points=points,
        length_m=float(phase_meta["length_m"]),
        start_station_m=float(phase_meta["start_station_m"]),
        end_station_m=float(phase_meta["end_station_m"]),
        start_pose=tuple(phase_meta["start_pose"]),
        end_pose=tuple(phase_meta["end_pose"]),
        to_metadata=lambda: phase_meta,
    )
    pose = record["pose"]
    state = {
        "x": float(pose["x"]),
        "y": float(pose["y"]),
        "z": float(pose["z"]),
        "yaw_deg": float(pose["yaw_deg"]),
        "yaw_rad": float(pose["yaw_rad"]),
        "speed": float(pose["speed_mps"]),
        "frame": int(pose.get("frame") or 1),
        "sim_time": 1.0,
    }
    command_meta = record["command_not_applied"]
    command = _command(
        steer=float(command_meta["steer"]),
        reverse=bool(command_meta["reverse"]),
    )
    s_at_stop = float(record.get("route_s") or 0.0)
    remaining_action = max(0.0, control_length - s_at_stop)

    clear_session = _FakeWorldSession(hit_z=5.8012, hit_label="none")
    clear = _check(
        clear_session,
        state=state,
        phase=phase,
        command=command,
        action_distance_m=remaining_action,
    )

    elevated_state = dict(state, z=5.99)
    elevated = _check(
        _FakeWorldSession(hit_z=6.0, hit_label="none"),
        state=elevated_state,
        phase=phase,
        command=command,
        action_distance_m=remaining_action,
    )

    structure = _check(
        _FakeWorldSession(hit_z=6.8, hit_label="none"),
        state=state,
        phase=phase,
        command=command,
        action_distance_m=remaining_action,
    )
    unknown_label = _check(
        _FakeWorldSession(hit_z=5.8012, hit_label="MysterySurface"),
        state=state,
        phase=phase,
        command=command,
        action_distance_m=remaining_action,
    )

    leading = (
        PARKING_FOOTPRINT.half_length + PARKING_FOOTPRINT.front_margin
    )
    return {
        "schema": "vln.cap-sim-loop-13-c1-r4.run04_offline_replay.v1",
        "generated_utc": datetime.now(timezone.utc).isoformat(),
        "classification": {
            "kind": "OFFLINE_REPLAY",
            "fake_world": True,
            "real_carla_execution": False,
            "note": (
                "Archived RUN-03 real CARLA input replayed with a fake "
                "CARLA session; no CARLA/Kernel/Session/Permit or motion."
            ),
        },
        "source_run_dir": str(run_dir),
        "original_transaction": {
            "request_id": tx.get("request_id"),
            "status": vehicle.get("status"),
            "moved_m": vehicle.get("moved_m"),
            "stop_verified": vehicle.get("stop_verified"),
            "stop_reason": vehicle.get("stop_reason"),
            "ground_probe_mode": original_safety.get("ground_probe_mode"),
            "action_distance_m": original_safety.get("action_distance_m"),
            "ground_evidence_status": [
                probe.get("ground_evidence_status")
                for probe in original_safety.get("ground_probes", [])
            ],
            "predicted_distances_m": [
                diagnostic.get("predicted_distance")
                for diagnostic in original_safety.get(
                    "ground_probe_diagnostics", []
                )
            ],
            "hit_z": [
                probe.get("hit_z")
                for probe in original_safety.get("ground_probes", [])
            ],
            "hit_label": [
                probe.get("hit_label")
                for probe in original_safety.get("ground_probes", [])
            ],
        },
        "reconstructed_action": {
            "phase_index": phase.phase_index,
            "direction": phase.direction,
            "control_length_m": round(control_length, 6),
            "s_at_stop_m": s_at_stop,
            "remaining_action_distance_m": round(remaining_action, 6),
            "leading_extent_m": round(leading, 4),
            "stopping_extension_m": round(
                rs.stopping_extension_for_speed(state["speed"]), 6
            ),
            "state": state,
            "command": {"steer": command.steer, "reverse": command.reverse},
        },
        "replay_cases": {
            "run03_none_floor_original_phase0": {
                "clarification": (
                    "same archived pose/phase/command with action_distance_m="
                    "control_length-s; fake NONE floor at recorded z=5.8012"
                ),
                **_result_summary(clear),
            },
            "none_corroborated_plane_above_max_ground_z": {
                "clarification": (
                    "elevated support plane z=5.99 with corroborated NONE hit "
                    "z=6.0 > MAX_GROUND_Z=5.95"
                ),
                **_result_summary(elevated),
            },
            "none_structure_far_above_support_plane": {
                "clarification": "NONE hit z=6.8 vs support z=5.7908",
                **_result_summary(structure),
            },
            "unknown_label_counterexample": {
                "clarification": "unrecognised label still fails closed",
                **_result_summary(unknown_label),
            },
        },
        "thresholds": {
            "max_ground_z": MAX_GROUND_Z,
            "obstacle_clearance_m": 0.20,
            "probe_distance_m": rs.DEFAULT_PROBE_DISTANCE_M,
            "ground_offsets_m": list(rs.DEFAULT_GROUND_OFFSETS_M),
            "unlabeled_reference_tolerance_m": (
                rs.DEFAULT_UNLABELED_REFERENCE_TOL_M
            ),
            "unlabeled_height_spread_tolerance_m": (
                rs.DEFAULT_UNLABELED_HEIGHT_SPREAD_TOL_M
            ),
            "unlabeled_probe_xy_tolerance_m": (
                rs.DEFAULT_UNLABELED_PROBE_XY_TOL_M
            ),
            "unlabeled_min_fresh_probes": (
                rs.DEFAULT_UNLABELED_MIN_FRESH_PROBES
            ),
        },
    }


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--run-03-dir", default=str(DEFAULT_RUN03_DIR))
    parser.add_argument("--output-dir", default=str(DEFAULT_OUTPUT_DIR))
    args = parser.parse_args(argv)
    payload = replay(Path(args.run_03_dir))
    output_dir = Path(args.output_dir)
    output_dir.mkdir(parents=True, exist_ok=True)
    result_path = output_dir / "result.json"
    result_path.write_text(
        json.dumps(payload, ensure_ascii=False, indent=2) + "\n",
        encoding="utf-8",
    )
    clear = payload["replay_cases"]["run03_none_floor_original_phase0"]
    print(
        json.dumps(
            {
                "result_path": str(result_path),
                "classification": payload["classification"]["kind"],
                "original_status": payload["original_transaction"]["status"],
                "original_reason": payload["original_transaction"][
                    "stop_reason"
                ],
                "reconstructed_remaining_action_m": payload[
                    "reconstructed_action"
                ]["remaining_action_distance_m"],
                "replayed_status": clear["status"],
                "replayed_reason": clear["reason_code"],
                "replayed_mode": clear["ground_probe_mode"],
                "replayed_predicted_distances_m": [
                    diagnostic["predicted_distance"]
                    for diagnostic in clear["ground_probe_diagnostics"]
                ],
                "elevated_plane_status": payload["replay_cases"][
                    "none_corroborated_plane_above_max_ground_z"
                ]["status"],
                "structure_status": payload["replay_cases"][
                    "none_structure_far_above_support_plane"
                ]["status"],
            },
            ensure_ascii=False,
            indent=2,
        )
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
