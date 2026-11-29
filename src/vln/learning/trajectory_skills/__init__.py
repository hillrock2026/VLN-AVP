"""LEARN-04: continuous trajectory-to-skill learning for VLN-AVP.

The package turns archived CARLA parking executions into a validated,
versioned, reusable Skill candidate. It never starts CARLA, opens an
Agent-Kernel session, calls the VLM or moves a vehicle.
"""

from __future__ import annotations

from .analysis import analyze_output, cluster_analyses
from .discovery import discover_pattern
from .generation import generate_candidate
from .ingest import ingest_evidence
from .library import LearnedSkillLibrary
from .pipeline import run_pipeline
from .retrieval import (
    compose_planning_graph,
    evidence_from_analysis,
    load_measured_evidence,
    retrieve,
)
from .validation import validate_candidate

__all__ = [
    "LearnedSkillLibrary",
    "analyze_output",
    "cluster_analyses",
    "compose_planning_graph",
    "discover_pattern",
    "evidence_from_analysis",
    "generate_candidate",
    "ingest_evidence",
    "load_measured_evidence",
    "retrieve",
    "run_pipeline",
    "validate_candidate",
]