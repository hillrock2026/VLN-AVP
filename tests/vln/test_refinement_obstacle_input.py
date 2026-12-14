"""Orchestrator-entry tests for refinement obstacle input.

The production ``carla_cap08c02_live_parking`` orchestrator calls
``refine05._callback`` directly, bypassing ``refine05.main``. This module proves
the callback resolves the current scene obstacles itself, passes them to the
per-pose planner, distinguishes a legitimate empty scene from unavailable
data, and never reuses the previous scene's points.

Run in the CARLA venv (pytest is not installed there):

    /home/gaosong/workspace/.venv-carla010/bin/python -m unittest \
        tests.vln.test_refinement_obstacle_input -v
"""

from __future__ import annotations

import json
import math
import sys
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

REPO_ROOT = Path(__file__).resolve().parents[2]
for path in (REPO_ROOT / "src", REPO_ROOT / "scripts"):
    if str(path) not in sys.path:
        sys.path.insert(0, str(path))

try:
    import carla  # type: ignore  # noqa: F401

    import carla_cap07b05_refine as refine05  # type: ignore
    from vln.carla.parking_verdict import (  # type: ignore
        BAY03_CENTER,
        BAY03_POLYGON,
        PARKING_FOOTPRINT,
    )
    from vln.parking.refinement import (  # type: ignore
        RefinementStage,
        RefinementStability,
        measure_refinement,
    )

    CARLA_AVAILABLE = True
except ImportError:  # pragma: no cover - depends on the interpreter
    CARLA_AVAILABLE = False


START = (-9.4857, -21.2494, math.radians(-176.5459))
REAL_BBOX = {
    "clearance_m": 0.051,
    "half_length": 2.503021717071533,
    "half_width": 0.9404758214950562,
    "bbox_offset_x": -0.00623817415907979,
    "bbox_offset_y": 0.0,
    "footprint_inside_bay": True,
    "footprint_corners": (),
    "triggered": False,
    "reason": "ok",
    "frame": 1,
}


class _Extent:
    x = 2.503021717071533
    y = 0.9404758214950562
    z = 0.5


class _Location:
    x = -0.00623817415907979
    y = 0.0
    z = 0.0


class _BoundingBox:
    extent = _Extent()
    location = _Location()


class _Ego:
    id = 7
    type_id = "vehicle.dodge.charger"
    bounding_box = _BoundingBox()


class _FinalVerification:
    stage = "ENTRY_COMPLETED"
    completed = True

    def to_metadata(self):
        return {"stage": self.stage, "completed": self.completed}


class _EntryAuthorization:
    authorization_id = "a" * 64

    def to_metadata(self):
        return {"authorization_id": self.authorization_id}


class _Binding:
    bay_id = "bay03"
    slot_node_id = "park_slot"


class _Route:
    route_hash = "6" * 64


class _FakePlan:
    ok = False
    reasons = ("no_feasible_refinement_candidate",)
    min_boundary_clearance_m = 0.05
    min_obstacle_clearance_m = None
    simulated_poses = ()
    predicted_final = None
    plan_hash = "0" * 64

    def to_metadata(self):
        return {"ok": False, "reasons": list(self.reasons)}


def _measurement():
    return measure_refinement(
        x=START[0],
        y=START[1],
        yaw_rad=START[2],
        speed_mps=0.0,
        stopped=True,
        center=(float(BAY03_CENTER[0]), float(BAY03_CENTER[1])),
        bay_heading_rad=math.pi,
        bay_polygon=tuple((float(x), float(y)) for x, y in BAY03_POLYGON),
        footprint=PARKING_FOOTPRINT,
        obstacle_points=(),
        stability=RefinementStability(5, 0.0, 0.0, True),
        collision_count=0,
    )


@unittest.skipUnless(CARLA_AVAILABLE, "CARLA Python API is not installed")
class RefinementObstacleInputTest(unittest.TestCase):
    def setUp(self) -> None:
        self.current = _measurement()
        self.state = {
            "x": self.current.x,
            "y": self.current.y,
            "z": 5.8,
            "yaw_deg": math.degrees(self.current.yaw_rad),
            "yaw_rad": self.current.yaw_rad,
            "speed": 0.0,
            "frame": 10,
            "sim_time": 1.0,
        }
        self.tmp = tempfile.TemporaryDirectory()
        self.root = Path(self.tmp.name)
        self.planner_calls: list[dict] = []
        self.measure_calls: list[dict] = []

        def planner(*_args, **kwargs):
            self.planner_calls.append(kwargs)
            plan = _FakePlan()
            plan.predicted_final = self.current
            return plan

        def measure(_session, _ego, *, collision_count, obstacle_points=()):
            self.measure_calls.append(
                {
                    "collision_count": collision_count,
                    "obstacle_points": obstacle_points,
                }
            )
            return self.current, self.state, [], self.current.stability

        self._patches = [
            patch.object(refine05, "plan_refinement_path", side_effect=planner),
            patch.object(refine05, "_measure", side_effect=measure),
            patch.object(
                refine05,
                "_measure_real_bbox",
                side_effect=lambda *_args, **_kwargs: dict(REAL_BBOX),
            ),
        ]
        for item in self._patches:
            item.start()
            self.addCleanup(item.stop)

    def tearDown(self) -> None:
        self.tmp.cleanup()

    def _probe(self, name: str, payload) -> Path:
        path = self.root / name
        path.write_text(json.dumps(payload), encoding="utf-8")
        return path

    def _callback(self, **overrides):
        kwargs = {
            "session": None,
            "ego": _Ego(),
            "route": _Route(),
            "completion": None,
            "entry_authorization": _EntryAuthorization(),
            "final_state": {"speed": 0.0},
            "final_measurement": self.current,
            "final_verification": _FinalVerification(),
            "collision_events": [],
            "budget": None,
            "round_records": [],
            "out_dir": self.root / "out",
            "bridge": SimpleNamespace(transactions=[]),
            "host_client": None,
            "binding": _Binding(),
            "collision_monitor": None,
        }
        kwargs.update(overrides)
        return refine05._callback(**kwargs)

    def test_current_scene_obstacles_reach_the_per_pose_planner(self) -> None:
        probe = self._probe(
            "scene_a.json", {"obstacle_points": [[1.5, 2.5], [3.5, 4.5]]}
        )
        outcome = self._callback(geometry_probe=str(probe))

        self.assertEqual(outcome["decision"], RefinementStage.SAFE_STOP)
        self.assertEqual(len(self.planner_calls), 1)
        self.assertEqual(
            self.planner_calls[0]["obstacle_points"], ((1.5, 2.5), (3.5, 4.5))
        )
        self.assertIs(
            self.planner_calls[0]["obstacle_points"],
            self.measure_calls[0]["obstacle_points"],
        )
        self.assertIs(
            self.planner_calls[0]["obstacle_points"], refine05.OBSTACLES
        )
        result = outcome["result"]
        self.assertEqual(result["obstacle_input"]["source"], "geometry_probe")
        self.assertEqual(result["obstacle_input"]["count"], 2)
        self.assertEqual(result["obstacles"], [[1.5, 2.5], [3.5, 4.5]])
        self.assertEqual(refine05.OBSTACLES, ((1.5, 2.5), (3.5, 4.5)))

    def test_explicit_caller_obstacles_are_used(self) -> None:
        outcome = self._callback(obstacle_points=((7.0, 8.0),))

        self.assertEqual(outcome["decision"], RefinementStage.SAFE_STOP)
        self.assertEqual(self.planner_calls[0]["obstacle_points"], ((7.0, 8.0),))
        result = outcome["result"]
        self.assertEqual(result["obstacle_input"]["source"], "caller_obstacle_points")
        self.assertEqual(result["obstacle_input"]["count"], 1)

    def test_legitimate_empty_scene_is_available_and_empty(self) -> None:
        probe = self._probe("empty.json", {"obstacle_points": []})
        outcome = self._callback(geometry_probe=str(probe))

        self.assertEqual(outcome["decision"], RefinementStage.SAFE_STOP)
        self.assertEqual(self.planner_calls[0]["obstacle_points"], ())
        result = outcome["result"]
        self.assertTrue(result["obstacle_input"]["available"])
        self.assertEqual(result["obstacle_input"]["count"], 0)
        self.assertEqual(result["obstacles"], [])

    def test_missing_probe_fails_closed_without_planning(self) -> None:
        outcome = self._callback(geometry_probe=str(self.root / "missing.json"))

        self.assertEqual(outcome["decision"], RefinementStage.SAFE_STOP)
        self.assertEqual(outcome["code"], 3)
        self.assertEqual(len(self.planner_calls), 0)
        self.assertEqual(len(self.measure_calls), 0)
        result = outcome["result"]
        self.assertIn("obstacle_data_unavailable", result["error"])
        self.assertFalse(result["obstacle_input"]["available"])
        self.assertEqual(refine05.OBSTACLES, ())

    def test_missing_obstacle_key_fails_closed(self) -> None:
        probe = self._probe("bad.json", {"other": []})
        outcome = self._callback(geometry_probe=str(probe))

        self.assertEqual(outcome["decision"], RefinementStage.SAFE_STOP)
        self.assertEqual(len(self.planner_calls), 0)
        self.assertIn("no obstacle_points", outcome["result"]["error"])

    def test_malformed_points_fail_closed(self) -> None:
        probe = self._probe("malformed.json", {"obstacle_points": [[1.0]]})
        outcome = self._callback(geometry_probe=str(probe))

        self.assertEqual(outcome["decision"], RefinementStage.SAFE_STOP)
        self.assertEqual(len(self.planner_calls), 0)
        self.assertIn("not an (x, y) pair", outcome["result"]["error"])

    def test_repeated_callbacks_do_not_reuse_the_previous_scene(self) -> None:
        first = self._probe("first.json", {"obstacle_points": [[1.0, 1.0]]})
        second = self._probe("second.json", {"obstacle_points": [[2.0, 2.0], [3.0, 3.0]]})
        self._callback(geometry_probe=str(first))
        self._callback(geometry_probe=str(second))
        self.assertEqual(self.planner_calls[0]["obstacle_points"], ((1.0, 1.0),))
        self.assertEqual(
            self.planner_calls[1]["obstacle_points"], ((2.0, 2.0), (3.0, 3.0))
        )
        self.assertEqual(
            refine05.OBSTACLES, ((2.0, 2.0), (3.0, 3.0))
        )

        outcome = self._callback(geometry_probe=str(self.root / "gone.json"))
        self.assertEqual(outcome["decision"], RefinementStage.SAFE_STOP)
        self.assertEqual(len(self.planner_calls), 2)
        self.assertEqual(refine05.OBSTACLES, ())


if __name__ == "__main__":  # pragma: no cover
    unittest.main()
