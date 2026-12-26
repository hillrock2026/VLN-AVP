"""CAP-16-01-02A: requirement-mode report path regression tests.

CAP-16-01-01 run-04 executed the real chain and then crashed while reporting:
the requirement-mode branch dereferenced ``RequirementComposition.to_dict()``,
but the class only exposes ``to_metadata()``. The blocked path additionally
dereferenced a missing graph/validation. These tests cover the shared
serialiser for a validated and a blocked composition.
"""

from __future__ import annotations

from dataclasses import replace

from vln.skills import (
    CAPABILITY_ENTRY,
    RequirementBlockingState,
    RequirementCompositionStatus,
    RequirementExtractionStatus,
    RequirementStatus,
    compose_requirement_graph,
)
from vln.skills.requirement_composition import (
    RequirementComposition,
    requirement_report_composition,
    requirement_report_payloads,
)

import test_cap15_03_02_skill_composition as composition_fixture


def _validated_composition() -> RequirementComposition:
    requirements, dependencies = composition_fixture._full_requirements()
    extraction = composition_fixture._extraction(
        requirements, dependencies
    )
    return compose_requirement_graph(
        extraction,
        composition_fixture._registry(),
        facts=composition_fixture._facts(),
    )


def _blocked_composition() -> RequirementComposition:
    requirements, dependencies = composition_fixture._full_requirements()
    requirements = tuple(
        replace(
            item,
            status=RequirementStatus.REQUIRED_BLOCKED,
            blocking_state=RequirementBlockingState.UNKNOWN,
            unresolved_reasons=("ENTRY_EVIDENCE_PENDING",),
        )
        if item.capability == CAPABILITY_ENTRY
        else item
        for item in requirements
    )
    extraction = composition_fixture._extraction(
        requirements,
        dependencies,
        status=RequirementExtractionStatus.EVIDENCE_PENDING,
    )
    return compose_requirement_graph(
        extraction,
        composition_fixture._registry(),
        facts=composition_fixture._facts(),
    )


def test_requirement_composition_has_no_to_dict():
    # The original crash was a wrong-method dereference; keep the real surface
    # explicit so a future edit cannot reintroduce it.
    assert hasattr(RequirementComposition, "to_metadata")
    assert not hasattr(RequirementComposition, "to_dict")


def test_validated_report_path_serialises_composition_and_graph():
    composition = _validated_composition()
    assert composition.status == RequirementCompositionStatus.VALIDATED
    payloads = requirement_report_payloads(
        composition, composition.validation
    )
    assert payloads["composition"]["status"] == composition.status
    assert payloads["composition"]["graph"]["graph_id"] == (
        composition.graph.graph_id
    )
    assert payloads["graph"]["graph_id"] == composition.graph.graph_id
    assert payloads["validation"]["ok"] is True
    assert requirement_report_composition(composition) == (
        composition.to_metadata()
    )


def test_blocked_report_path_reports_status_without_a_graph():
    composition = _blocked_composition()
    assert composition.graph is None
    assert composition.status != RequirementCompositionStatus.VALIDATED
    payloads = requirement_report_payloads(composition, None)
    assert payloads["graph"] is None
    assert payloads["validation"] is None
    assert payloads["composition"]["graph"] is None
    assert payloads["composition"]["status"] == composition.status
    assert requirement_report_composition(composition)["graph"] is None


def test_missing_composition_is_reported_not_dereferenced():
    payloads = requirement_report_payloads(None, None)
    assert payloads == {
        "graph": None,
        "validation": None,
        "composition": None,
    }