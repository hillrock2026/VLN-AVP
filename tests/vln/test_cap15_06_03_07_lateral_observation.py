"""CAP-15-06-03-07: multi-direction/multi-height dynamic observation tests."""

from __future__ import annotations

from vln.carla.dynamic_hit_attribution import (
    ATTRIBUTION_EGO_CONFIRMED,
    ATTRIBUTION_INVALID,
    ATTRIBUTION_MIXED,
    ATTRIBUTION_NO_BODY_HIT,
    ATTRIBUTION_UNATTRIBUTED,
    HIT_ENVIRONMENT,
    HIT_INVALID,
    HIT_VALID_ACTOR,
    ActorBox,
    DynamicIdentityEvidence,
    ProbeHit,
    ProbeRigEvidence,
    SemanticLidarIdentityProbe,
    classify_cell_dynamic_attribution,
)

TS = "2026-11-27T00:00:00+00:00"
EGO_BOX = ActorBox(
    actor_id="99",
    type_id="vehicle.test",
    x_span=(-0.94, 0.94),
    y_span=(-2.503, 2.503),
    z_span=(5.77, 7.33),
    is_ego=True,
)
OTHER_BOX = ActorBox(
    actor_id="100",
    type_id="vehicle.test",
    x_span=(1.5, 3.4),
    y_span=(-2.5, 2.5),
    z_span=(5.77, 7.33),
)


def _hit(x, y, z, actor_id, validity=HIT_VALID_ACTOR, idx=None):
    return ProbeHit(
        world_xyz=(x, y, z),
        object_idx=(0 if actor_id is None else int(actor_id)) if idx is None else idx,
        object_tag=14 if actor_id is not None else 0,
        actor_id=actor_id,
        validity=validity,
        cos_inc_angle=0.99,
    )


def _rig(actor_id="99", *, valid=True, mode="lateral_fan:right:z6.4"):
    return ProbeRigEvidence(
        actor_id=actor_id,
        origin_world=(1.9, 0.0, 6.4),
        frames=(10, 11),
        detection_count=100,
        actor_returns=50,
        valid=valid,
        reasons=() if valid else ("TARGET_ACTOR_NOT_OBSERVED",),
        mode=mode,
        config={"side": "right", "height_m": 6.4},
    )


def _evidence(hits, *, boxes=None, rigs=None, valid=True):
    boxes = boxes or {"99": EGO_BOX, "100": OTHER_BOX}
    if rigs is None:
        rigs = (
            _rig("99", mode="vertical_fan"),
            _rig("99"),
            _rig("100"),
        )
    return DynamicIdentityEvidence(
        scene_id="scene-test",
        ego_actor_id=99,
        captured_at_utc=TS,
        frame_before=0,
        frame_after=4,
        rigs=tuple(rigs),
        hits=tuple(hits),
        actor_boxes=boxes,
        valid=valid,
    )


def _classify(evidence, *, overlaps=("99",), x=0.0, y=0.0, live=None):
    return evidence.classify_cell(
        x=x,
        y=y,
        resolution_m=0.4,
        overlap_actor_ids=overlaps,
        live_actor_boxes=live,
        body_lower_m=5.9,
        body_top_m=7.4,
    )


# --------------------------------------------------------------------------- #
# Lateral / multi-height evidence
# --------------------------------------------------------------------------- #


def test_lateral_side_hit_confirms_the_sliver_cell():
    # The ego's side surface lies inside the cell square; the hit is a real
    # actor-id surface hit, not a box inference.
    evidence = _evidence([_hit(0.94, 0.1, 6.4, "99")])
    result = _classify(evidence, x=1.0)
    assert result.classification == ATTRIBUTION_EGO_CONFIRMED
    assert result.ego_hit_count == 1


def test_lateral_hits_at_two_heights_both_count():
    evidence = _evidence(
        [_hit(0.94, 0.0, 6.4, "99"), _hit(0.94, 0.05, 7.0, "99")]
    )
    result = _classify(evidence, x=1.0)
    assert result.classification == ATTRIBUTION_EGO_CONFIRMED
    assert result.ego_hit_count == 2


def test_lateral_hit_below_or_above_the_body_band_is_ignored():
    evidence = _evidence(
        [_hit(0.94, 0.0, 5.8, "99"), _hit(0.94, 0.0, 7.5, "99")]
    )
    result = _classify(evidence, x=1.0)
    assert result.classification == ATTRIBUTION_NO_BODY_HIT
    assert result.ego_hit_count == 0


def test_lateral_hit_outside_the_cell_does_not_clear_it():
    evidence = _evidence(
        [
            _hit(1.0, 0.0, 5.8, None, HIT_ENVIRONMENT, idx=0),
            _hit(1.3, 0.0, 6.4, "99"),
        ]
    )
    result = _classify(evidence, x=1.0)
    assert result.classification == ATTRIBUTION_NO_BODY_HIT
    assert result.ego_hit_count == 0


def test_cell_without_probe_samples_stays_unattributed():
    evidence = _evidence([_hit(5.0, 5.0, 6.4, "99")])
    result = _classify(evidence)
    assert result.classification == ATTRIBUTION_UNATTRIBUTED
    assert "NO_PROBE_SAMPLES_IN_CELL" in result.reasons


def test_lateral_ego_and_non_ego_hits_are_mixed():
    evidence = _evidence(
        [_hit(0.94, 0.0, 6.4, "99"), _hit(0.96, 0.1, 6.5, "100")]
    )
    result = _classify(evidence, overlaps=("99", "100"), x=1.0)
    assert result.classification == ATTRIBUTION_MIXED


def test_lateral_invalid_identity_is_invalid():
    evidence = _evidence([_hit(0.94, 0.0, 6.4, None, HIT_INVALID, idx=123456)])
    result = _classify(evidence, x=1.0)
    assert result.classification == ATTRIBUTION_INVALID


def test_one_valid_lateral_rig_is_enough_for_the_actor():
    rigs = (
        _rig("99", valid=False, mode="vertical_fan"),
        _rig("99", valid=True),
    )
    evidence = _evidence([_hit(0.94, 0.0, 6.4, "99")], rigs=rigs)
    assert _classify(evidence, x=1.0).classification == ATTRIBUTION_EGO_CONFIRMED


def test_all_invalid_rigs_keep_the_cell_invalid():
    rigs = (_rig("99", valid=False),)
    evidence = _evidence([_hit(0.94, 0.0, 6.4, "99")], rigs=rigs)
    assert _classify(evidence, x=1.0).classification == ATTRIBUTION_INVALID


def test_rig_mode_is_recorded_in_metadata():
    metadata = _rig(mode="lateral_fan:left:z6.95").to_metadata()
    assert metadata["mode"] == "lateral_fan:left:z6.95"
    assert metadata["config"]["side"] == "right"


# --------------------------------------------------------------------------- #
# Probe geometry: sides and two heights inside the body band
# --------------------------------------------------------------------------- #


def test_lateral_rigs_require_a_body_band():
    probe = SemanticLidarIdentityProbe(
        None,
        None,
        scene_id="scene",
        ego_actor_id=99,
        captured_at_utc=TS,
    )
    assert probe._lateral_rig_specs(EGO_BOX) == ()


def test_lateral_rigs_cover_four_sides_and_two_heights_in_band():
    probe = SemanticLidarIdentityProbe(
        None,
        None,
        scene_id="scene",
        ego_actor_id=99,
        captured_at_utc=TS,
        body_lower_m=5.9,
        body_top_m=7.4,
    )
    specs = probe._lateral_rig_specs(EGO_BOX)
    assert len(specs) == 8
    sides = {spec[2] for spec in specs}
    assert sides == {"left", "right", "front", "rear"}
    heights = {round(spec[3], 6) for spec in specs}
    assert heights == {6.35, 6.95}
    for (origin, yaw, side, height) in specs:
        assert 5.9 < origin[2] <= 7.4
        assert 0.0 <= yaw < 360.0


def test_lateral_specs_are_outside_the_actor_box():
    probe = SemanticLidarIdentityProbe(
        None,
        None,
        scene_id="scene",
        ego_actor_id=99,
        captured_at_utc=TS,
        body_lower_m=5.9,
        body_top_m=7.4,
    )
    for origin, _yaw, side, _height in probe._lateral_rig_specs(EGO_BOX):
        if side == "left":
            assert origin[0] < EGO_BOX.x_span[0]
        elif side == "right":
            assert origin[0] > EGO_BOX.x_span[1]
        elif side == "front":
            assert origin[1] < EGO_BOX.y_span[0]
        else:
            assert origin[1] > EGO_BOX.y_span[1]


# --------------------------------------------------------------------------- #
# Conservative classifier invariants kept by the new evidence
# --------------------------------------------------------------------------- #


def test_ego_evidence_does_not_clear_a_non_ego_overlap():
    result = classify_cell_dynamic_attribution(
        overlap_actor_ids=("99", "100"),
        ego_actor_id=99,
        ego_hit_count=10,
        non_ego_hit_counts={},
        static_body_hit_count=0,
        unattributed_hit_count=0,
        invalid_hit_count=0,
        sample_count=20,
        rig_valid=True,
        probe_available=True,
    )
    assert result.classification == ATTRIBUTION_MIXED
    assert result.allows_ego_exclusion is False


def test_ego_evidence_does_not_clear_static_body_geometry():
    result = classify_cell_dynamic_attribution(
        overlap_actor_ids=("99",),
        ego_actor_id=99,
        ego_hit_count=10,
        non_ego_hit_counts={},
        static_body_hit_count=1,
        unattributed_hit_count=0,
        invalid_hit_count=0,
        sample_count=20,
        rig_valid=True,
        probe_available=True,
    )
    assert result.classification == "STATIC_BODY_HIT_PRESENT"
    assert result.allows_ego_exclusion is False