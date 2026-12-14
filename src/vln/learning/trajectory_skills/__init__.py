"""LEARN-04: continuous trajectory-to-skill learning for VLN-AVP.

The package turns archived CARLA parking executions into a validated,
versioned, reusable Skill candidate. It never starts CARLA, opens an
Agent-Kernel session, calls the VLM or moves a vehicle.
"""

from __future__ import annotations

from .analysis import analyze_output, cluster_analyses
from .behavior_discovery import (
    DiscoveryInputError,
    discover_from_dataset,
    run_behavior_discovery,
)
from .candidate_generation import (
    CandidateGenerationError,
    generate_contract_candidate,
    generate_contract_candidates,
    load_discovery_bundle,
)
from .contract_validation import (
    ContractValidationError,
    contract_from_candidate_spec,
    load_contract_candidates,
    validate_candidate_record,
    validate_contract_candidates,
)
from .discovery import discover_pattern
from .features import (
    CanonicalDataError,
    extract_behavior_features,
    extract_dataset_features,
)
from .generation import generate_candidate
from .ingest import (
    EpisodeArchive,
    discover_episode_archives,
    discover_episode_roots,
    ingest_canonical,
    ingest_evidence,
    normalize_episode,
)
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
    "CandidateGenerationError",
    "CanonicalDataError",
    "ContractValidationError",
    "DiscoveryInputError",
    "EpisodeArchive",
    "LearnedSkillLibrary",
    "analyze_output",
    "cluster_analyses",
    "compose_planning_graph",
    "contract_from_candidate_spec",
    "discover_episode_archives",
    "discover_episode_roots",
    "discover_from_dataset",
    "discover_pattern",
    "evidence_from_analysis",
    "extract_behavior_features",
    "extract_dataset_features",
    "generate_candidate",
    "generate_contract_candidate",
    "generate_contract_candidates",
    "ingest_canonical",
    "ingest_evidence",
    "load_contract_candidates",
    "load_discovery_bundle",
    "load_measured_evidence",
    "normalize_episode",
    "retrieve",
    "run_behavior_discovery",
    "run_pipeline",
    "validate_candidate",
    "validate_candidate_record",
    "validate_contract_candidates",
]