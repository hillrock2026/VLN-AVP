"""CAP-18.02-06: real after-entry and re-observation evidence lifecycle."""

from __future__ import annotations

from datetime import datetime, timedelta, timezone

from vln.skills.lifecycle_evidence import (
    AFTER_ENTRY_SCHEMA,
    REOBSERVATION_SCHEMA,
    build_after_entry_bundle,
    build_reobservation_bundle,
    validate_after_entry_bundle,
    validate_reobservation_bundle,
)

TARGET = {"bay_id": "bay03", "slot_node_id": "park_slot"}
SCENE = "scene:test"
NOW = datetime(2026, 1, 1, tzinfo=timezone.utc)


def _after_bundle(**overrides):
    kwargs = dict(
        task_id="task",
        target_identity=TARGET,
        scene_id=SCENE,
        session_id="session",
        final_state={"frame": 100, "x": 1.0, "y": 2.0, "yaw": 0.0},
        final_measurement={"x": 1.0, "y": 2.0, "yaw_rad": 0.0},
        final_verification={"decision": "ENTRY_COMPLETED"},
        round_records=(
            {"kernel": {"request_id": "req-1", "execution_status": "completed"}},
        ),
        occupancy={"status": "UNKNOWN", "source": "runtime capture"},
        geometry_probe="probe.json",
        captured_at_utc=NOW.isoformat(),
    )
    kwargs.update(overrides)
    return build_after_entry_bundle(**kwargs)


def test_after_entry_bundle_uses_only_real_executor_feedback():
    bundle = _after_bundle()
    assert bundle["schema"] == AFTER_ENTRY_SCHEMA
    assert bundle["kernel_feedback_present"] is True
    assert bundle["provenance"]["not_simulated_ego"] is True
    assert "parking_completed" not in bundle
    ok, reasons = validate_after_entry_bundle(
        bundle,
        target_identity=TARGET,
        scene_id=SCENE,
        now_utc=NOW + timedelta(seconds=5),
    )
    assert ok, reasons


def test_after_entry_missing_kernel_or_stale_fails_closed():
    no_kernel = _after_bundle(round_records=())
    ok, reasons = validate_after_entry_bundle(
        no_kernel, target_identity=TARGET, scene_id=SCENE, now_utc=NOW
    )
    assert ok is False
    assert "AFTER_ENTRY_KERNEL_FEEDBACK_MISSING" in reasons

    stale = _after_bundle(captured_at_utc=(NOW - timedelta(seconds=301)).isoformat())
    ok, reasons = validate_after_entry_bundle(
        stale,
        target_identity=TARGET,
        scene_id=SCENE,
        now_utc=NOW,
        max_age_s=300,
    )
    assert ok is False
    assert any(reason.startswith("AFTER_ENTRY_EVIDENCE_STALE") for reason in reasons)

    wrong = _after_bundle(target_identity={"bay_id": "bay11", "slot_node_id": "x"})
    ok, reasons = validate_after_entry_bundle(
        wrong, target_identity=TARGET, scene_id=SCENE, now_utc=NOW
    )
    assert ok is False
    assert "AFTER_ENTRY_TARGET_MISMATCH" in reasons


def _reobservation(**overrides):
    kwargs = dict(
        task_id="task",
        target_identity=TARGET,
        scene_id=SCENE,
        frame=200,
        captured_at_utc=NOW.isoformat(),
        images=({"image_id": "new", "image_sha256": "a" * 64},),
        occupancy={"status": "OCCUPIED", "source": "new model views"},
        ego_state={"x": 0.0, "y": 0.0, "yaw_deg": 0.0, "frame": 200},
        provenance={"capture": "real reobservation"},
        depth_available=False,
    )
    kwargs.update(overrides)
    return build_reobservation_bundle(**kwargs)


def test_reobservation_requires_new_images_frame_and_occupancy():
    bundle = _reobservation()
    assert bundle["schema"] == REOBSERVATION_SCHEMA
    ok, reasons = validate_reobservation_bundle(
        bundle,
        target_identity=TARGET,
        scene_id=SCENE,
        now_utc=NOW + timedelta(seconds=1),
    )
    assert ok, reasons

    prior = _reobservation(frame=100, images=({"image_id": "old", "image_sha256": "b" * 64},))
    reused = _reobservation(
        frame=100,
        images=({"image_id": "old", "image_sha256": "b" * 64},),
    )
    ok, reasons = validate_reobservation_bundle(
        reused,
        target_identity=TARGET,
        scene_id=SCENE,
        prior_bundle=prior,
        now_utc=NOW,
    )
    assert ok is False
    assert "REOBSERVATION_REUSED_OLD_IMAGES" in reasons
    assert "REOBSERVATION_REUSED_OLD_FRAME" in reasons


def test_reobservation_stale_or_missing_occupancy_fails_closed():
    stale = _reobservation(captured_at_utc=(NOW - timedelta(seconds=301)).isoformat())
    ok, reasons = validate_reobservation_bundle(
        stale,
        target_identity=TARGET,
        scene_id=SCENE,
        now_utc=NOW,
        max_age_s=300,
    )
    assert ok is False
    assert any(reason.startswith("REOBSERVATION_EVIDENCE_STALE") for reason in reasons)

    missing = dict(_reobservation())
    missing["occupancy"] = {}
    ok, reasons = validate_reobservation_bundle(
        missing, target_identity=TARGET, scene_id=SCENE, now_utc=NOW
    )
    assert ok is False
    assert "REOBSERVATION_OCCUPANCY_MISSING" in reasons


def test_production_contracts_wire_the_post_entry_lifecycle():
    from vln.skills.production_stages import build_production_registry

    registry = build_production_registry()
    entry = registry.get("vln.motion.entry")
    assert entry.output_port("after_entry_bundle") is not None
    assert entry.output_port("after_entry_bundle").type == "object"
    refine = registry.get("vln.motion.refinement")
    assert refine.input_port("after_entry_bundle") is not None
    final = registry.get("vln.verification.final")
    assert final.input_port("after_entry_bundle") is not None
    gate = registry.get("vln.verification.completion_gate")
    assert gate.implementation_reference == "vln.parking.completion:ParkingCompletionGate.submit"
    reobserve = registry.get("vln.scene.reobserve")
    assert reobserve.output_port("observation") is not None
