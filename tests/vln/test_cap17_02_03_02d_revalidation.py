"""CAP-17.02-03-02D tests: fusion evidence driven graph revalidation.

Real 02C FusionResults and the real 02B source graphs/reports/observations are
the regression inputs. Controlled production-dataclass fixtures (a mutated
scene revision, boundary edge or occupancy cell) isolate a single semantic
branch. No CARLA, Kernel, permit or motion is used.
"""

from __future__ import annotations

import copy
import json
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace

import pytest

from vln.carla import evidence_revalidation as revalidation_module
from vln.carla.evidence_fusion import (
    BoundaryEdgeStatus,
    BoundaryStatus,
    FusionResult,
    FusionStatus,
    OccupancyCellStatus,
    OccupancyFrame,
    occupancy_frame_from_capture,
)
from vln.carla.evidence_revalidation import (
    REVALIDATION_SCHEMA,
    RevalidationStatus,
    SceneRevisionCompatibility,
    _edge_revalidations,
    associate_fusion_to_graph,
    normalize_fusion_evidence,
    revalidate_graph_with_fusion,
)
from vln.skills.builtin import build_default_registry
from vln.skills.evidence_gap import EvidenceGapReport
from vln.skills.evidence_requirement import (
    EvidenceRequirement,
    EvidenceRequirementStatus,
)
from vln.skills.graph import InputBinding, SkillGraph, SkillNode
from vln.skills.reobservation import AssociationStatus, ObservationResult
from vln.skills.validator import (
    NodeReadiness,
    SkillGraphValidator,
    ValidationResult,
)

REPO_ROOT = Path(__file__).resolve().parents[2]
A_DIR = REPO_ROOT / "docs/evidence/cap-17-02-03-02b/experiment-A-boundary"
B_DIR = REPO_ROOT / "docs/evidence/cap-17-02-03-02b/experiment-B-route-unknown"
A_FUSION_DIR = REPO_ROOT / "docs/evidence/cap-17-02-03-02c/fusion-A-boundary"
B_FUSION_DIR = REPO_ROOT / "docs/evidence/cap-17-02-03-02c/fusion-B-occupancy"


def _registry():
    return build_default_registry()


def _json(path: Path) -> dict:
    return json.loads(path.read_text(encoding="utf-8"))


def _load_case(kind: str) -> dict:
    base = A_DIR if kind == "A" else B_DIR
    fusion_dir = A_FUSION_DIR if kind == "A" else B_FUSION_DIR
    graph = SkillGraph.from_dict(_json(base / "source_02a/skill_graph.json"))
    report = EvidenceGapReport.load(
        base / "source_02a/evidence_gap_report.json",
        requests_path=base / "source_02a/reobservation_requests.json",
    )
    observation = ObservationResult.load(base / "observation_result.json")
    fusion = FusionResult.from_metadata(_json(fusion_dir / "fusion_result.json"))
    previous = ValidationResult.from_dict(
        _json(base / "source_02a/validator_result.json")
    )
    frames: tuple[OccupancyFrame, ...] = ()
    if kind == "B":
        frames = (
            occupancy_frame_from_capture(
                base / "source_02a/occupancy.json",
                base / "source_02a/occupancy_capture.json",
                label="02A_SOURCE",
                observation_id="source",
                request_id="",
                associated=True,
                scene_id=report.scene_id,
                scene_revision=report.scene_revision,
            ),
            occupancy_frame_from_capture(
                base / "occupancy.json",
                base / "occupancy_capture.json",
                label="02B_NEW",
                observation_id=observation.observation_id,
                request_id=observation.request_id,
                associated=True,
                scene_id=report.scene_id,
                scene_revision=observation.scene_revision,
            ),
        )
    return {
        "graph": graph,
        "report": report,
        "observation": observation,
        "fusion": fusion,
        "previous": previous,
        "frames": frames,
    }


def _fresh_previous(graph: SkillGraph) -> ValidationResult:
    return SkillGraphValidator(
        _registry(), facts=dict(graph.metadata.get("facts") or {})
    ).validate(graph)


def _find_requirement(result, requirement_id: str):
    for requirement in result.normalization.requirements:
        if requirement.requirement_id == requirement_id:
            return requirement
    raise AssertionError(f"requirement {requirement_id!r} not found")


# ----------------------------------------------------------------------
# Real 02C regression
# ----------------------------------------------------------------------


def test_real_fusion_a_association_and_rejection_preserve_partial_boundary():
    case = _load_case("A")
    result = revalidate_graph_with_fusion(
        graph=case["graph"],
        registry=_registry(),
        report=case["report"],
        fusion=case["fusion"],
        observations=(case["observation"],),
        previous_validation=case["previous"],
    )
    assert result.status == RevalidationStatus.REJECTED
    assert result.applied is False
    assert result.association.chain_valid is True
    assert result.association.scene_revision_compatible is False
    assert result.association.gap_ids == ("gap-be7d65ee179bb609",)
    assert result.association.request_ids == ("req-47cceadae3a53d5f",)
    assert result.association.observation_ids == ("obs-8542e37562d00285",)
    assert result.affected_node_ids == ("plan_approach",)
    assert "plan_approach->verify_target_occupancy" in result.affected_edge_ids

    requirement = _find_requirement(result, "VERIFIED_TARGET_BOUNDARY")
    assert requirement.status == EvidenceRequirementStatus.UNRESOLVED
    assert requirement.node_ids == ("plan_approach",)
    assert any("BOUNDARY_NOT_FULLY_VERIFIED:1/4" in item for item in requirement.reasons)
    assert any("ESTIMATED_BOUNDARY_NOT_PROMOTED" in item for item in requirement.reasons)
    assert requirement.region["boundary"]["verified_edge_indices"] == [0]
    assert requirement.region["boundary"]["unverified_edge_indices"] == [1, 2, 3]
    assert requirement.region["boundary"]["edge_count"] == 4

    conflicts = [
        item
        for item in result.normalization.requirements
        if item.status == EvidenceRequirementStatus.CONFLICT
    ]
    assert {item.requirement_id.split(":", 1)[0] for item in conflicts} == {
        "FUSION_CONFLICT",
        "FUSION_OVERALL_CONFLICT",
    }
    # The historical validation result is preserved byte-for-byte.
    assert result.final_validation.to_dict() == result.previous_validation.to_dict()
    assert result.final_validation.validation_id == result.previous_validation_id
    assert result.final_validation.execution_ready is False


def test_real_fusion_b_association_and_rejection_preserve_cells_and_unknowns():
    case = _load_case("B")
    result = revalidate_graph_with_fusion(
        graph=case["graph"],
        registry=_registry(),
        report=case["report"],
        fusion=case["fusion"],
        observations=(case["observation"],),
        previous_validation=case["previous"],
        occupancy_frames=case["frames"],
    )
    assert result.status == RevalidationStatus.REJECTED
    assert result.applied is False
    assert result.association.chain_valid is True
    assert result.association.scene_revision_compatible is False
    assert result.affected_node_ids == (
        "plan_approach",
        "verify_target_occupancy",
    )
    local = _find_requirement(
        result, "OCCUPANCY_CLEAR_FOR_CANDIDATE_ROUTE"
    )
    global_requirement = _find_requirement(
        result, "CANDIDATE_ROUTE_OBSTACLE_STATUS"
    )
    assert local.status == EvidenceRequirementStatus.UNRESOLVED
    assert local.region["occupancy"]["gap_cell_count"] == 174
    assert local.region["occupancy"]["gap_cells_covered"] == 174
    assert local.region["occupancy"]["gap_cells_clear"] == 174
    assert global_requirement.status == EvidenceRequirementStatus.UNRESOLVED
    assert global_requirement.region["occupancy"]["unknown_preserved"] == 178
    assert result.normalization.occupancy["local"]["inside_status_counts"] == {
        "CLEAR": 174
    }
    assert result.normalization.occupancy["global"]["unknown_preserved"] == 178
    assert result.final_validation.to_dict() == result.previous_validation.to_dict()
    assert result.final_validation.execution_ready is False


def test_real_revalidation_persistence_roundtrip(tmp_path):
    case = _load_case("A")
    result = revalidate_graph_with_fusion(
        graph=case["graph"],
        registry=_registry(),
        report=case["report"],
        fusion=case["fusion"],
        observations=(case["observation"],),
        previous_validation=case["previous"],
        created_at_utc="2026-12-05T00:00:00+00:00",
    )
    path = result.save(tmp_path / "revalidation.json")
    loaded = revalidation_module.GraphRevalidationResult.load(path)

    assert loaded.schema == REVALIDATION_SCHEMA
    assert loaded.revalidation_id == result.revalidation_id
    assert loaded.previous_validation.validation_id == result.previous_validation_id
    assert loaded.final_validation.validation_id == result.final_validation.validation_id
    assert loaded.association.to_metadata() == result.association.to_metadata()
    assert loaded.normalization.to_metadata() == result.normalization.to_metadata()
    assert loaded.sensor_frames == result.sensor_frames
    assert loaded.source_sha256 == result.source_sha256
    assert loaded.affected_node_ids == result.affected_node_ids
    assert loaded.affected_edge_ids == result.affected_edge_ids
    assert loaded.to_metadata()["normalization"]["requirements"]


# ----------------------------------------------------------------------
# Association failure modes
# ----------------------------------------------------------------------


def _associate(case, **overrides):
    return associate_fusion_to_graph(
        graph=overrides.get("graph", case["graph"]),
        report=overrides.get("report", case["report"]),
        fusion=overrides.get("fusion", case["fusion"]),
        observations=overrides.get("observations", (case["observation"],)),
        requests=overrides.get("requests"),
        revision_proofs=overrides.get("revision_proofs", ()),
        verify_files=False,
    )


@pytest.mark.parametrize(
    "mutate,expected",
    [
        (
            lambda c: {
                "fusion": replace(c["fusion"], input_gap_ids=("gap-missing",))
            },
            "FUSION_GAP_NOT_IN_REPORT",
        ),
        (
            lambda c: {
                "observation": replace(
                    c["observation"], request_id="req-missing"
                )
            },
            "OBSERVATION_REQUEST_NOT_IN_REPORT",
        ),
        (
            lambda c: {
                "observation": replace(c["observation"], target_id="other-bay")
            },
            "OBSERVATION_TARGET_MISMATCH",
        ),
        (
            lambda c: {
                "observation": replace(c["observation"], scene_id="other-scene")
            },
            "OBSERVATION_SCENE_ID_MISMATCH",
        ),
        (
            lambda c: {
                "observation": replace(
                    c["observation"],
                    association_status=AssociationStatus.UNASSOCIATED,
                )
            },
            "OBSERVATION_NOT_ASSOCIATED",
        ),
        (
            lambda c: {
                "observation": replace(
                    c["observation"],
                    source_frame=10,
                    captured_frames=tuple(
                        dict(item, sim_frame=5)
                        for item in c["observation"].captured_frames
                    ),
                )
            },
            "OBSERVATION_STALE",
        ),
        (
            lambda c: {
                "observation": replace(
                    c["observation"],
                    captured_frames=tuple(
                        dict(item, sha256="", file_sha256="")
                        for item in c["observation"].captured_frames
                    ),
                )
            },
            "OBSERVATION_FRAME_SHA256_MISSING",
        ),
        (
            lambda c: {
                "fusion": replace(
                    c["fusion"],
                    input_observation_ids=(
                        *c["fusion"].input_observation_ids,
                        c["fusion"].input_observation_ids[0],
                    ),
                )
            },
            "DUPLICATE_FUSION_OBSERVATION_ID",
        ),
        (
            lambda c: {"fusion": replace(c["fusion"], fusion_id="")},
            "FUSION_ID_MISSING",
        ),
        (
            lambda c: {
                "fusion": replace(
                    c["fusion"],
                    source_report_fingerprint="not-the-report-fingerprint",
                )
            },
            "FUSION_REPORT_FINGERPRINT_MISMATCH",
        ),
        (
            lambda c: {
                "fusion": replace(c["fusion"], candidate_id="another-candidate")
            },
            "FUSION_CANDIDATE_MISMATCH",
        ),
    ],
)
def test_association_rejects_missing_or_conflicting_links(mutate, expected):
    case = _load_case("A")
    changed = mutate(case)
    association = _associate(
        case,
        graph=changed.get("graph", case["graph"]),
        report=changed.get("report", case["report"]),
        fusion=changed.get("fusion", case["fusion"]),
        observations=(
            (changed["observation"],)
            if "observation" in changed
            else (case["observation"],)
        ),
    )
    assert association.chain_valid is False
    assert any(expected in item for item in association.issues)


def test_association_rejects_wrong_graph_and_duplicate_observations():
    case = _load_case("A")
    wrong_graph = replace(case["graph"], graph_id="sg-not-the-report")
    association = _associate(case, graph=wrong_graph)
    assert association.chain_valid is False
    assert any("GRAPH_ID_MISMATCH" in item for item in association.issues)

    duplicate = _associate(
        case,
        observations=(case["observation"], case["observation"]),
    )
    assert duplicate.chain_valid is False
    assert any("DUPLICATE_OBSERVATION_ID" in item for item in duplicate.issues)


# ----------------------------------------------------------------------
# Compatible boundary fixtures
# ----------------------------------------------------------------------


def _compatible_a(
    *,
    all_verified: bool,
    source_verified: bool = True,
) -> dict:
    case = _load_case("A")
    observation = replace(
        case["observation"], scene_revision=case["report"].scene_revision
    )
    boundary = case["fusion"].boundary
    if all_verified:
        edges = tuple(
            replace(
                edge,
                status=BoundaryEdgeStatus.VERIFIED,
                new_verified_frame_ids=(1,),
                occlusion_verified=True,
            )
            for edge in boundary.edges
        )
        boundary = replace(
            boundary,
            status=(
                BoundaryStatus.VERIFIED
                if source_verified
                else BoundaryStatus.PARTIAL
            ),
            source_verified_boundary=source_verified,
            edges=edges,
            verified_edge_indices=tuple(range(len(edges))),
            partial_edge_indices=(),
            unverified_edge_indices=(),
            conflict_edge_indices=(),
        )
    else:
        edges = boundary.edges
    fusion = replace(
        case["fusion"],
        status=FusionStatus.COMPLETE,
        scene_revisions=(case["report"].scene_revision,),
        boundary=boundary,
        conflicts=(),
        unresolved=(),
    )
    return {
        **case,
        "observation": observation,
        "fusion": fusion,
        "previous": _fresh_previous(case["graph"]),
    }


def test_four_of_four_verified_boundary_is_applied_by_production_validator(
    monkeypatch,
):
    case = _compatible_a(all_verified=True, source_verified=True)
    calls: list[SkillGraph] = []

    class SpyValidator(SkillGraphValidator):
        def validate(self, graph):
            result = super().validate(graph)
            calls.append(graph)
            return result

    monkeypatch.setattr(
        revalidation_module, "SkillGraphValidator", SpyValidator
    )
    result = revalidate_graph_with_fusion(
        graph=case["graph"],
        registry=_registry(),
        report=case["report"],
        fusion=case["fusion"],
        observations=(case["observation"],),
        previous_validation=case["previous"],
    )
    assert result.status == RevalidationStatus.APPLIED
    assert result.applied is True
    assert _find_requirement(
        result, "VERIFIED_TARGET_BOUNDARY"
    ).status == EvidenceRequirementStatus.SATISFIED
    assert calls, "the production SkillGraphValidator was not called"
    assert isinstance(result.final_validation, ValidationResult)
    assert result.final_validation is not result.previous_validation
    assert "evidence_requirements" in result.final_validation.checks
    # A locally READY node does not make the whole graph execution-ready.
    assert (
        result.final_validation.node_statuses.get("plan_approach")
        == NodeReadiness.READY
    )
    assert result.final_validation.execution_ready is False


def test_one_of_four_verified_boundary_stays_partial_and_blocks_the_node():
    case = _compatible_a(all_verified=False)
    result = revalidate_graph_with_fusion(
        graph=case["graph"],
        registry=_registry(),
        report=case["report"],
        fusion=case["fusion"],
        observations=(case["observation"],),
        previous_validation=case["previous"],
    )
    requirement = _find_requirement(result, "VERIFIED_TARGET_BOUNDARY")
    assert requirement.status == EvidenceRequirementStatus.UNRESOLVED
    assert any("1/4" in item for item in requirement.reasons)
    assert result.status == RevalidationStatus.PARTIAL
    assert (
        result.final_validation.node_statuses.get("plan_approach")
        == NodeReadiness.BLOCKED_EVIDENCE
    )
    assert result.final_validation.execution_ready is False


def test_four_of_four_but_estimated_boundary_is_not_promoted():
    case = _compatible_a(all_verified=True, source_verified=False)
    result = revalidate_graph_with_fusion(
        graph=case["graph"],
        registry=_registry(),
        report=case["report"],
        fusion=case["fusion"],
        observations=(case["observation"],),
        previous_validation=case["previous"],
    )
    requirement = _find_requirement(result, "VERIFIED_TARGET_BOUNDARY")
    assert requirement.status == EvidenceRequirementStatus.UNRESOLVED
    assert any("ESTIMATED_BOUNDARY_NOT_PROMOTED" in item for item in requirement.reasons)
    assert result.status == RevalidationStatus.PARTIAL


def test_unverified_boundary_never_upgrades():
    case = _compatible_a(all_verified=False)
    boundary = case["fusion"].boundary
    edges = tuple(
        replace(
            edge,
            status=BoundaryEdgeStatus.UNVERIFIED,
            new_verified_frame_ids=(),
            occlusion_verified=False,
        )
        for edge in boundary.edges
    )
    boundary = replace(
        boundary,
        status=BoundaryStatus.UNVERIFIED,
        source_verified_boundary=False,
        edges=edges,
        verified_edge_indices=(),
        partial_edge_indices=(),
        unverified_edge_indices=tuple(range(len(edges))),
        conflict_edge_indices=(),
    )
    fusion = replace(case["fusion"], boundary=boundary)
    result = revalidate_graph_with_fusion(
        graph=case["graph"],
        registry=_registry(),
        report=case["report"],
        fusion=fusion,
        observations=(case["observation"],),
        previous_validation=case["previous"],
    )
    requirement = _find_requirement(result, "VERIFIED_TARGET_BOUNDARY")
    assert requirement.status == EvidenceRequirementStatus.UNRESOLVED
    assert any("0/4" in item for item in requirement.reasons)
    assert result.final_validation.execution_ready is False


def test_unrelated_nodes_are_not_touched_by_boundary_evidence():
    case = _compatible_a(all_verified=True)
    result = revalidate_graph_with_fusion(
        graph=case["graph"],
        registry=_registry(),
        report=case["report"],
        fusion=case["fusion"],
        observations=(case["observation"],),
        previous_validation=case["previous"],
    )
    assert set(result.affected_node_ids) == {"plan_approach"}
    assert {
        item.node_id for item in result.node_revalidations
    } == {"plan_approach"}
    for requirement in result.normalization.requirements:
        assert "verify_final" not in requirement.node_ids
        assert "completion_gate" not in requirement.node_ids


# ----------------------------------------------------------------------
# Compatible occupancy fixtures
# ----------------------------------------------------------------------


def _compatible_b() -> dict:
    case = _load_case("B")
    observation = replace(
        case["observation"], scene_revision=case["report"].scene_revision
    )
    fusion = replace(
        case["fusion"],
        status=FusionStatus.COMPLETE,
        scene_revisions=(case["report"].scene_revision,),
        conflicts=(),
        unresolved=(),
    )
    frames = (
        case["frames"][0],
        replace(
            case["frames"][1],
            scene_revision=case["report"].scene_revision,
        ),
    )
    return {
        **case,
        "observation": observation,
        "fusion": fusion,
        "frames": frames,
        "previous": _fresh_previous(case["graph"]),
    }


def _occ_cell_id(gap) -> str:
    for region in gap.affected_regions:
        for item in region.get("clearance_unknown_cell_ids", ()) or ():
            return str(item)
    raise AssertionError("no clearance cell id")


def _gap_for(case, gap_type: str):
    for gap in (*case["report"].gaps, *case["report"].unresolvable_gaps):
        if gap.gap_type == gap_type:
            return gap
    raise AssertionError(f"gap {gap_type!r} not found")


def _set_cell_status(fusion, cell_id: str, status: str):
    occupancy = fusion.occupancy
    cells = tuple(
        replace(cell, status=status)
        if f"x{cell.ix}_y{cell.iy}" == cell_id
        else cell
        for cell in occupancy.cells
    )
    return replace(fusion, occupancy=replace(occupancy, cells=cells))


def test_trusted_clear_applies_only_inside_the_associated_cells():
    case = _compatible_b()
    result = revalidate_graph_with_fusion(
        graph=case["graph"],
        registry=_registry(),
        report=case["report"],
        fusion=case["fusion"],
        observations=(case["observation"],),
        previous_validation=case["previous"],
        occupancy_frames=case["frames"],
    )
    local = _find_requirement(
        result, "OCCUPANCY_CLEAR_FOR_CANDIDATE_ROUTE"
    )
    assert local.status == EvidenceRequirementStatus.SATISFIED
    assert local.region["occupancy"]["gap_cells_clear"] == 174
    global_requirement = _find_requirement(
        result, "CANDIDATE_ROUTE_OBSTACLE_STATUS"
    )
    assert global_requirement.status == EvidenceRequirementStatus.UNRESOLVED
    assert global_requirement.region["occupancy"]["unknown_preserved"] == 178
    assert result.status == RevalidationStatus.PARTIAL
    assert (
        result.final_validation.node_statuses.get("verify_target_occupancy")
        == NodeReadiness.BLOCKED_EVIDENCE
    )
    assert result.final_validation.execution_ready is False


def test_occupied_cell_is_preserved_and_blocks_the_route_requirement():
    case = _compatible_b()
    gap = _gap_for(case, "OCCUPANCY_UNKNOWN")
    cell_id = _occ_cell_id(gap)
    fusion = _set_cell_status(
        case["fusion"], cell_id, OccupancyCellStatus.OCCUPIED
    )
    result = revalidate_graph_with_fusion(
        graph=case["graph"],
        registry=_registry(),
        report=case["report"],
        fusion=fusion,
        observations=(case["observation"],),
        previous_validation=case["previous"],
        occupancy_frames=case["frames"],
    )
    local = _find_requirement(
        result, "OCCUPANCY_CLEAR_FOR_CANDIDATE_ROUTE"
    )
    assert local.status == EvidenceRequirementStatus.UNRESOLVED
    assert any("OCCUPIED_CELLS_PRESENT" in item for item in local.reasons)
    assert local.region["occupancy"]["gap_cells_occupied"] == 1
    assert local.region["occupancy"]["gap_cells_occupied_ids"] == [cell_id]


def test_unknown_cell_stays_unknown_and_is_not_converted_to_clear():
    case = _compatible_b()
    gap = _gap_for(case, "OCCUPANCY_UNKNOWN")
    cell_id = _occ_cell_id(gap)
    fusion = _set_cell_status(
        case["fusion"], cell_id, OccupancyCellStatus.UNKNOWN
    )
    result = revalidate_graph_with_fusion(
        graph=case["graph"],
        registry=_registry(),
        report=case["report"],
        fusion=fusion,
        observations=(case["observation"],),
        previous_validation=case["previous"],
        occupancy_frames=case["frames"],
    )
    local = _find_requirement(
        result, "OCCUPANCY_CLEAR_FOR_CANDIDATE_ROUTE"
    )
    assert local.status == EvidenceRequirementStatus.UNRESOLVED
    assert any("UNKNOWN_CELLS_PRESENT" in item for item in local.reasons)
    assert local.region["occupancy"]["gap_cells_unknown"] == 1
    assert local.region["occupancy"]["gap_cells_unknown_ids"] == [cell_id]


def test_cell_conflict_is_preserved_as_conflict():
    case = _compatible_b()
    gap = _gap_for(case, "OCCUPANCY_UNKNOWN")
    cell_id = _occ_cell_id(gap)
    fusion = _set_cell_status(
        case["fusion"], cell_id, OccupancyCellStatus.CONFLICT
    )
    result = revalidate_graph_with_fusion(
        graph=case["graph"],
        registry=_registry(),
        report=case["report"],
        fusion=fusion,
        observations=(case["observation"],),
        previous_validation=case["previous"],
        occupancy_frames=case["frames"],
    )
    local = _find_requirement(
        result, "OCCUPANCY_CLEAR_FOR_CANDIDATE_ROUTE"
    )
    assert local.status == EvidenceRequirementStatus.CONFLICT
    assert result.status == RevalidationStatus.CONFLICT


def test_overall_fusion_conflict_is_not_eliminated_by_local_completeness():
    case = _compatible_b()
    fusion = replace(
        case["fusion"],
        status=FusionStatus.CONFLICT,
        conflicts=case["fusion"].conflicts,
    )
    # Re-add one real source conflict from the original 02C artifact.
    original = _load_case("B")["fusion"]
    fusion = replace(
        fusion,
        conflicts=original.conflicts,
        unresolved=original.unresolved,
    )
    result = revalidate_graph_with_fusion(
        graph=case["graph"],
        registry=_registry(),
        report=case["report"],
        fusion=fusion,
        observations=(case["observation"],),
        previous_validation=case["previous"],
        occupancy_frames=case["frames"],
    )
    local = _find_requirement(
        result, "OCCUPANCY_CLEAR_FOR_CANDIDATE_ROUTE"
    )
    assert local.status == EvidenceRequirementStatus.SATISFIED
    assert any(
        item.requirement_id.startswith("FUSION_OVERALL_CONFLICT")
        and item.status == EvidenceRequirementStatus.CONFLICT
        for item in result.normalization.requirements
    )
    assert result.status == RevalidationStatus.CONFLICT
    assert result.final_validation.ok is False


# ----------------------------------------------------------------------
# Occupancy geometry compatibility
# ----------------------------------------------------------------------


@pytest.mark.parametrize(
    "mutator,reason",
    [
        (
            lambda frame: replace(frame, origin_xy=(0.0, 0.0)),
            "OCCUPANCY_ORIGIN_MISMATCH",
        ),
        (
            lambda frame: replace(frame, step_m=frame.step_m + 0.1),
            "OCCUPANCY_STEP_MISMATCH",
        ),
        (
            lambda frame: replace(frame, nx=frame.nx + 1),
            "OCCUPANCY_NX_MISMATCH",
        ),
        (
            lambda frame: replace(frame, ny=frame.ny + 1),
            "OCCUPANCY_NY_MISMATCH",
        ),
        (
            lambda frame: replace(
                frame,
                provenance={
                    **frame.provenance,
                    "coordinate_frame": "a different coordinate frame",
                },
            ),
            "OCCUPANCY_COORDINATE_FRAME_MISMATCH",
        ),
    ],
)
def test_incompatible_occupancy_geometry_is_refused(mutator, reason):
    case = _compatible_b()
    frames = (case["frames"][0], mutator(case["frames"][1]))
    association = associate_fusion_to_graph(
        graph=case["graph"],
        report=case["report"],
        fusion=case["fusion"],
        observations=(case["observation"],),
        verify_files=True,
    )
    normalized = normalize_fusion_evidence(
        graph=case["graph"],
        report=case["report"],
        fusion=case["fusion"],
        observations=(case["observation"],),
        association=association,
        occupancy_frames=frames,
    )
    assert normalized.geometry["consistent"] is False
    assert any(reason in item for item in normalized.geometry["reasons"])
    local = next(
        item
        for item in normalized.requirements
        if item.requirement_id == "OCCUPANCY_CLEAR_FOR_CANDIDATE_ROUTE"
    )
    assert local.status != EvidenceRequirementStatus.SATISFIED
    assert any(reason in item for item in local.reasons)


# ----------------------------------------------------------------------
# GRID_FALLBACK provenance
# ----------------------------------------------------------------------


def test_grid_fallback_provenance_is_propagated_and_never_trusted():
    case = _compatible_b()
    gap = _gap_for(case, "OCCUPANCY_UNKNOWN")
    cell_id = _occ_cell_id(gap)
    ix, iy = (int(part[1:]) for part in cell_id.split("_"))
    new_frame = case["frames"][1]
    cells = dict(new_frame.cells)
    cells[(ix, iy)] = replace(
        cells[(ix, iy)],
        capture_status="GRID_FALLBACK",
        cause="fallback_outside_scan",
    )
    fallback_frame = replace(
        new_frame,
        cells=cells,
        provenance={
            **new_frame.provenance,
            "grid_fallback_source": "test_grid",
            "grid_fallback_reason": "outside_scan",
            "grid_fallback_trusted": True,
        },
    )
    frames = (case["frames"][0], fallback_frame)
    association = associate_fusion_to_graph(
        graph=case["graph"],
        report=case["report"],
        fusion=case["fusion"],
        observations=(case["observation"],),
        verify_files=True,
    )
    normalized = normalize_fusion_evidence(
        graph=case["graph"],
        report=case["report"],
        fusion=case["fusion"],
        observations=(case["observation"],),
        association=association,
        occupancy_frames=frames,
    )
    fallback = normalized.fallback
    assert fallback["attested"] is True
    assert fallback["fallback_cell_count"] == 1
    assert fallback["trusted"] is False
    record = next(
        item for item in fallback["frames"] if item["fallback_cell_count"]
    )
    assert record["fallback_source"] == "test_grid"
    assert record["fallback_reason"] == "outside_scan"
    assert record["declared_trusted"] is True
    assert record["trust_state"] == "UNTRUSTED"
    assert record["allowed_into_validator"] is False
    assert record["fallback_cells"][0]["capture_status"] == "GRID_FALLBACK"
    local = next(
        item
        for item in normalized.requirements
        if item.requirement_id == "OCCUPANCY_CLEAR_FOR_CANDIDATE_ROUTE"
    )
    assert local.status == EvidenceRequirementStatus.UNTRUSTED_CLEAR
    assert any("GRID_FALLBACK_UNTRUSTED" in item for item in local.reasons)


# ----------------------------------------------------------------------
# Scene revision proof
# ----------------------------------------------------------------------


def test_explicit_scene_revision_proof_allows_evidence_within_its_scope():
    case = _compatible_a(all_verified=True)
    # Restore a new observation revision and relax the request criterion; the
    # explicit proof must cover the source -> observed transition.
    observation = replace(
        observation := _load_case("A")["observation"],
        scene_revision="cap17-02b:new-revision",
    )
    report = case["report"]
    request = report.reobservation_requests[0]
    request = replace(
        request,
        completion_criteria={
            **request.completion_criteria,
            "requires_scene_revision_match": False,
        },
    )
    report = replace(report, reobservation_requests=(request,))
    fusion = replace(
        case["fusion"],
        scene_revisions=(
            report.scene_revision,
            "cap17-02b:new-revision",
        ),
    )
    proof = SceneRevisionCompatibility(
        scene_id=report.scene_id,
        source_revision=report.scene_revision,
        observed_revision="cap17-02b:new-revision",
        proof="test-only explicit compatibility proof",
        trusted=True,
        scope=("all",),
    )
    result = revalidate_graph_with_fusion(
        graph=case["graph"],
        registry=_registry(),
        report=report,
        fusion=fusion,
        observations=(observation,),
        previous_validation=case["previous"],
        revision_proofs=(proof,),
    )
    assert result.association.scene_revision_compatible is True
    assert result.applied is True
    assert result.status in (
        RevalidationStatus.APPLIED,
        RevalidationStatus.PARTIAL,
    )
    assert result.normalization.scene_revision["compatible"] is True


def test_missing_scene_revision_proof_rejects_cross_revision_evidence():
    case = _compatible_a(all_verified=True)
    observation = replace(
        _load_case("A")["observation"],
        scene_revision="cap17-02b:new-revision",
    )
    report = case["report"]
    request = report.reobservation_requests[0]
    request = replace(
        request,
        completion_criteria={
            **request.completion_criteria,
            "requires_scene_revision_match": False,
        },
    )
    report = replace(report, reobservation_requests=(request,))
    fusion = replace(
        case["fusion"],
        scene_revisions=(
            report.scene_revision,
            "cap17-02b:new-revision",
        ),
    )
    result = revalidate_graph_with_fusion(
        graph=case["graph"],
        registry=_registry(),
        report=report,
        fusion=fusion,
        observations=(observation,),
        previous_validation=case["previous"],
    )
    assert result.association.scene_revision_compatible is False
    assert any(
        "SCENE_REVISION_PROOF_MISSING" in item
        for item in result.association.scene_revision_reasons
    )
    assert result.status == RevalidationStatus.REJECTED
    assert result.final_validation.to_dict() == result.previous_validation.to_dict()


# ----------------------------------------------------------------------
# Production validator extension and edge checks
# ----------------------------------------------------------------------


def _minimal_graph() -> SkillGraph:
    node = SkillNode(
        node_id="plan_approach",
        skill_id="vln.approach.scene_plan",
        skill_version="1.0.0",
        inputs=(InputBinding.from_context("scene", "scene.approach_scene"),),
        metadata={"execution_mode": "compute"},
    )
    return SkillGraph(
        graph_id="sg-minimal",
        task_id="task-minimal",
        scene_id="scene-minimal",
        nodes=(node,),
        terminal_node_ids=("plan_approach",),
        entry_node_ids=("plan_approach",),
    )


def test_production_validator_accepts_scoped_evidence_requirements():
    graph = _minimal_graph()
    registry = _registry()
    facts = {
        "occupancy_grid_available": "SATISFIED",
        "entry_geometry_resolved": "SATISFIED",
    }
    context_types = {"scene.approach_scene": "approach_scene"}
    baseline = SkillGraphValidator(
        registry,
        context_types=context_types,
        facts=facts,
        require_completion_gate=False,
    ).validate(graph)
    assert baseline.ok is True
    assert baseline.execution_ready is True

    unresolved = EvidenceRequirement(
        requirement_id="VERIFIED_TARGET_BOUNDARY",
        status=EvidenceRequirementStatus.UNRESOLVED,
        node_ids=("plan_approach",),
        reasons=("BOUNDARY_PARTIAL",),
    )
    blocked = SkillGraphValidator(
        registry,
        context_types=context_types,
        facts=facts,
        evidence_requirements=(unresolved,),
        require_completion_gate=False,
    ).validate(graph)
    assert blocked.ok is False
    assert blocked.execution_ready is False
    assert (
        blocked.node_statuses["plan_approach"]
        == NodeReadiness.BLOCKED_EVIDENCE
    )
    assert blocked.checks["evidence_requirements"] is False

    satisfied = replace(
        unresolved, status=EvidenceRequirementStatus.SATISFIED, reasons=()
    )
    ready = SkillGraphValidator(
        registry,
        context_types=context_types,
        facts=facts,
        evidence_requirements=(satisfied,),
        require_completion_gate=False,
    ).validate(graph)
    assert ready.ok is True
    assert ready.execution_ready is True


def test_entry_edge_never_cleared_by_local_occupancy_evidence():
    plan = SkillNode(
        node_id="plan_approach",
        skill_id="vln.approach.scene_plan",
        skill_version="1.0.0",
    )
    entry = SkillNode(
        node_id="execute_entry",
        skill_id="vln.motion.entry",
        skill_version="1.0.0",
        depends_on=("plan_approach",),
    )
    graph = SkillGraph(
        graph_id="sg-entry",
        task_id="task-entry",
        scene_id="scene-entry",
        nodes=(plan, entry),
        terminal_node_ids=("execute_entry",),
        entry_node_ids=("plan_approach",),
    )
    satisfied = EvidenceRequirement(
        requirement_id="OCCUPANCY_CLEAR_FOR_CANDIDATE_ROUTE",
        status=EvidenceRequirementStatus.SATISFIED,
        node_ids=("plan_approach",),
    )
    final = ValidationResult(
        graph_id=graph.graph_id,
        ok=True,
        execution_ready=True,
        issues=(),
        node_statuses={
            "plan_approach": NodeReadiness.READY,
            "execute_entry": NodeReadiness.READY,
        },
        checks={},
        context_types_checked=True,
        graph_fingerprint=graph.fingerprint(),
    )
    association = SimpleNamespace(
        edge_records=(
            {
                "edge_id": "plan_approach->execute_entry",
                "source_node_id": "plan_approach",
                "target_node_id": "execute_entry",
                "kind": "dependency",
                "ports": (),
            },
        )
    )
    edges = _edge_revalidations(
        graph=graph,
        association=association,
        final_validation=final,
        requirements=(satisfied,),
    )
    assert len(edges) == 1
    assert edges[0].status == "BLOCKED_SAFETY"
    assert "SWEPT_PATH_CLEARANCE_NOT_EVIDENCED" in edges[0].reasons


# ----------------------------------------------------------------------
# Persistence failure
# ----------------------------------------------------------------------


def test_persistence_failure_is_not_reported_as_success(tmp_path):
    case = _compatible_a(all_verified=True)
    result = revalidate_graph_with_fusion(
        graph=case["graph"],
        registry=_registry(),
        report=case["report"],
        fusion=case["fusion"],
        observations=(case["observation"],),
        previous_validation=case["previous"],
    )
    blocker = tmp_path / "blocker"
    blocker.write_text("not a directory", encoding="utf-8")
    with pytest.raises(OSError):
        result.save(blocker / "revalidation.json")
    assert not (blocker / "revalidation.json").exists()