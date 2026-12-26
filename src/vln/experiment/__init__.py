"""AB-03-06 automated experiment loop.

The package composes existing production capabilities; it does not own a
runtime, a second Kernel session or a second completion authority.
"""

from .archive import (
    ARTIFACT_MANIFEST_SCHEMA,
    CAMPAIGN_SUMMARY_SCHEMA,
    EXPERIMENT_EPISODE_SCHEMA,
    EXPERIMENT_STATUS_SCHEMA,
    ExperimentIdConflict,
    ExperimentPaths,
    build_artifact_manifest,
    build_reproducibility_record,
    capture_git_state,
    load_json,
    sha256_file,
    write_json_atomic,
)
from .classify import Classification, classify_run, scan_token_usage
from .config import (
    CAMPAIGN_CONFIG_SCHEMA,
    EXPERIMENT_CONFIG_SCHEMA,
    SUPPORTED_MAPS,
    ExperimentCampaign,
    ExperimentConfig,
    ExperimentConfigError,
    ExperimentTask,
)
from .episode import build_episode, write_episode
from .report import (
    build_episode_report,
    compare_episodes,
    load_episodes,
    summarize_episodes,
    write_episode_report,
    write_experiment_summary,
)
from .runner import (
    CampaignRunner,
    ExperimentRun,
    ExperimentRunner,
    InvocationOutcome,
    ProductionCommand,
    ProductionRunRequest,
    SubprocessInvoker,
    build_production_command,
)
from .stages import (
    StageName,
    StageRecord,
    StageStatus,
    TerminalState,
    last_completed_stage,
)

__all__ = [
    "ARTIFACT_MANIFEST_SCHEMA",
    "CAMPAIGN_CONFIG_SCHEMA",
    "CAMPAIGN_SUMMARY_SCHEMA",
    "CampaignRunner",
    "Classification",
    "EXPERIMENT_CONFIG_SCHEMA",
    "EXPERIMENT_EPISODE_SCHEMA",
    "EXPERIMENT_STATUS_SCHEMA",
    "ExperimentCampaign",
    "ExperimentConfig",
    "ExperimentConfigError",
    "ExperimentIdConflict",
    "ExperimentPaths",
    "ExperimentRun",
    "ExperimentRunner",
    "ExperimentTask",
    "InvocationOutcome",
    "ProductionCommand",
    "ProductionRunRequest",
    "SUPPORTED_MAPS",
    "StageName",
    "StageRecord",
    "StageStatus",
    "SubprocessInvoker",
    "TerminalState",
    "build_artifact_manifest",
    "build_episode",
    "build_episode_report",
    "build_production_command",
    "build_reproducibility_record",
    "capture_git_state",
    "classify_run",
    "compare_episodes",
    "last_completed_stage",
    "load_episodes",
    "load_json",
    "scan_token_usage",
    "sha256_file",
    "summarize_episodes",
    "write_episode",
    "write_episode_report",
    "write_experiment_summary",
    "write_json_atomic",
]