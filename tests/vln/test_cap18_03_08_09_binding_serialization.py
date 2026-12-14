"""CAP-18.03-08-09: binding evidence must be JSON-safe in the run result.

Run in an interpreter that has the real ``carla`` module available, e.g.:

    /home/gaosong/anaconda3/envs/LMdrive/bin/python -m unittest \
        tests.vln.test_cap18_03_08_09_binding_serialization -v

Under plain pytest (no ``carla``) the module is skipped; it adds no dependency
to the offline suite.
"""

from __future__ import annotations

import json
import sys
import unittest
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[2]
for path in (REPO_ROOT / "src", REPO_ROOT / "scripts"):
    if str(path) not in sys.path:
        sys.path.insert(0, str(path))

try:
    import carla  # type: ignore  # noqa: F401

    import carla_cap08c02_live_parking as live  # type: ignore
    from vln.nav.binding_recovery import (  # type: ignore
        TargetIdentityObservation,
        TargetOccupancyEvidence,
    )

    CARLA_AVAILABLE = True
except ImportError:  # pragma: no cover - depends on the interpreter
    CARLA_AVAILABLE = False


def _evidence() -> "TargetOccupancyEvidence":
    return TargetOccupancyEvidence(
        observation_id="obs-1",
        frame_id=100,
        timestamp="2026-01-01T00:00:00+00:00",
        parking_bay_id="bay03",
        slot_node_id="park_slot",
        label="A",
        viewpoint="recovery_01",
        camera_pose={"x": 1.0, "y": 2.0, "z": 3.0, "yaw_deg": 0.0},
        image_ref="obs-1.png",
        image_sha256="a" * 64,
        visibility="VISIBLE",
        occupancy="vacant",
        supporting_text="empty",
        model_text="A",
        acceptance_status="ACCEPTED",
        image_quality_status="PASS",
        occlusion_metrics={"verified": True, "critical_occluded_ratio": 0.0},
    )


def _identity() -> "TargetIdentityObservation":
    return TargetIdentityObservation(
        parking_bay_id="bay03",
        slot_node_id="park_slot",
        label="A",
        frame_id=100,
        image_sha256="a" * 64,
        viewpoint="recovery_01",
        identity_status="CONFIRMED",
        all_corners_in_frame=True,
        bearing_deg=12.5,
        distance_m=4.0,
    )


@unittest.skipUnless(CARLA_AVAILABLE, "requires the CARLA python API")
class BindingEvidenceSerializationTest(unittest.TestCase):
    def test_projection_is_json_safe_and_keeps_decision_fields(self):
        projected = live._binding_evidence_metadata(
            [_evidence()], field="target_binding.occupancy_evidence"
        )
        encoded = json.dumps(projected, allow_nan=False)
        decoded = json.loads(encoded)

        self.assertEqual(len(decoded), 1)
        item = decoded[0]
        # Source, identity, freshness, acceptance and decision stay visible.
        for key in (
            "evidence_id",
            "evidence_source",
            "observation_id",
            "frame_id",
            "timestamp",
            "parking_bay_id",
            "slot_node_id",
            "occupancy",
            "identity_status",
            "acceptance_status",
            "image_quality_status",
            "occlusion_metrics",
        ):
            self.assertIn(key, item, key)
        self.assertEqual(item["parking_bay_id"], "bay03")
        self.assertEqual(item["occupancy"], "vacant")
        self.assertEqual(item["acceptance_status"], "ACCEPTED")

    def test_identity_projection_is_json_safe(self):
        projected = live._binding_evidence_metadata(
            [_identity()], field="target_binding.identity_observations"
        )
        decoded = json.loads(json.dumps(projected, allow_nan=False))
        self.assertEqual(decoded[0]["identity_status"], "CONFIRMED")
        self.assertEqual(decoded[0]["bearing_deg"], 12.5)

    def test_raw_objects_are_refused_not_stringified(self):
        with self.assertRaises(TypeError):
            live._binding_evidence_metadata(
                [object()], field="target_binding.occupancy_evidence"
            )

    def test_existing_run_artifacts_remain_readable(self):
        run_02 = REPO_ROOT / "artifacts/cap-18-03-08-08/run-02"
        if not run_02.is_dir():
            self.skipTest("run-02 artifacts are not present")
        for relative in (
            "target_binding/binding.json",
            "target_binding/binding_preflight.json",
            "target_binding/binding_round.json",
            "target_binding/all_evidence.json",
            "target_binding/recovery_summary.json",
        ):
            path = run_02 / relative
            if path.is_file():
                with path.open(encoding="utf-8") as handle:
                    json.load(handle)


if __name__ == "__main__":
    unittest.main()