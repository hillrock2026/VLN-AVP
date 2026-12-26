"""CAP-18.03-07-00: normal production Entry must not require the experiment key.

The experimental signer configuration (``VLN_KERNEL_AUTHORIZATION_KEY`` /
``VLN_KERNEL_AUTHORIZATION_KEY_ID``) is isolated to experiment mode.  The
normal Entry/Alignment bridge must still use the standard Kernel Permit/HMAC
path when the experiment variables are absent or malformed.
"""

from __future__ import annotations

from pathlib import Path

import pytest

from vln.carla.authorization import (
    AuthorizationConfigError,
    load_authorization_config_from_env,
    optional_authorization_config_from_env,
)

REPO_ROOT = Path(__file__).resolve().parents[2]
ENTRY_SCRIPT = REPO_ROOT / "scripts/carla_cap07b04_entry.py"
ALIGN_SCRIPT = REPO_ROOT / "scripts/carla_cap07b03_align.py"
VALID_KEY = "hex:" + "00" * 32


def test_optional_loader_without_experiment_config_returns_none() -> None:
    assert optional_authorization_config_from_env({}) == (None, None)


def test_optional_loader_ignores_a_partial_experiment_config() -> None:
    assert optional_authorization_config_from_env(
        {"VLN_KERNEL_AUTHORIZATION_KEY": VALID_KEY}
    ) == (None, None)
    assert optional_authorization_config_from_env(
        {"VLN_KERNEL_AUTHORIZATION_KEY_ID": "test-key"}
    ) == (None, None)


def test_strict_loader_still_requires_the_experiment_key() -> None:
    with pytest.raises(AuthorizationConfigError):
        load_authorization_config_from_env(
            {"VLN_KERNEL_AUTHORIZATION_KEY": VALID_KEY}
        )
    with pytest.raises(AuthorizationConfigError):
        load_authorization_config_from_env(
            {"VLN_KERNEL_AUTHORIZATION_KEY_ID": "test-key"}
        )


def test_both_experiment_variables_still_load_for_experiment_mode() -> None:
    key, key_id = optional_authorization_config_from_env(
        {
            "VLN_KERNEL_AUTHORIZATION_KEY": VALID_KEY,
            "VLN_KERNEL_AUTHORIZATION_KEY_ID": "test-key",
        }
    )
    assert key == bytes(32)
    assert key_id == "test-key"


def _normal_bridge_block(text: str) -> str:
    start = text.index("Normal production Entry must not depend")
    end = text.index("bridge.start()", start)
    return text[start:end]


def test_normal_entry_bridge_uses_local_signer_configuration() -> None:
    text = ENTRY_SCRIPT.read_text(encoding="utf-8")
    block = _normal_bridge_block(text)
    assert "resolve_local_authorization_config" in block
    assert "load_authorization_config_from_env()" not in block
    experiment_block = text[
        text.index("if args.experiment_spec is not None"):
        text.index("experiment authorization configuration invalid")
    ]
    assert "resolve_local_authorization_config" in experiment_block


def test_normal_alignment_bridge_uses_local_signer_configuration() -> None:
    text = ALIGN_SCRIPT.read_text(encoding="utf-8")
    start = text.index("Normal Alignment must not depend")
    end = text.index("bridge.start()", start)
    block = text[start:end]
    assert "resolve_local_authorization_config" in block
    assert "load_authorization_config_from_env()" not in block
    experiment_block = text[
        text.index("if args.experiment_spec is not None"):
        text.index("experiment authorization configuration invalid")
    ]
    assert "resolve_local_authorization_config" in experiment_block