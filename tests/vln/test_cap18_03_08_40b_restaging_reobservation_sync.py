"""CAP-18.03-08-40B: Restaging -> fresh Reobservation handoff contracts.

Offline only: no CARLA server, Agent-Kernel session/permit, Taichu call or
vehicle motion is created.
"""

from __future__ import annotations

import importlib.util
import json
import sys
import types
from contextlib import contextmanager
from pathlib import Path
from types import SimpleNamespace

import pytest

from vln.carla import entry_maneuvers as em  # noqa: F401 - import-order anchor
from vln.parking.alignment import AlignmentAuthorization
from vln.parking.autonomous import (
    AutonomousParkingStage,
    TargetVerificationResult,
    authorize_entry,
)

REPO_ROOT = Path(__file__).resolve().parents[2]
SCRIPTS = REPO_ROOT / "scripts"


def _load_module(name: str, path: Path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module
    spec.loader.exec_module(module)
    return module


R1 = _load_module(
    "cap40b_r1_fixtures",
    REPO_ROOT / "tests" / "vln" / "test_cap18_03_08_40a_r1_authorization_boundary.py",
)
CAP08 = R1.CAP08


def _sync_authorization_metadata(target) -> dict:
    return R1._metadata(target)


class _SessionControl:
    def __init__(self, *, accepted=True, revision=10, error=None, raise_error=None):
        self.accepted = accepted
        self.revision = revision
        self.error = error
        self.raise_error = raise_error
        self.calls = []

    def __call__(
        self,
        host_client,
        capability,
        payload,
        request_id,
        *,
        session_id=None,
        expected_revision=None,
        payload_text=None,
    ):
        self.calls.append(
            {
                "capability": capability,
                "payload": dict(payload),
                "request_id": request_id,
                "session_id": session_id,
                "expected_revision": expected_revision,
            }
        )
        if self.raise_error is not None:
            raise self.raise_error
        return {
            "request_id": request_id,
            "capability_id": capability,
            "accepted": self.accepted,
            "submission_status": "completed" if self.accepted else "failed",
            "observation_status": "success" if self.accepted else "failure",
            "session_id": session_id,
            "session_state": "IDLE",
            "context_revision": self.revision,
            "turn": 1,
            "context_before": None,
            "context_after": None,
            "error": self.error,
            "output": None,
        }


def _run_restaging_after_recovery(
    monkeypatch,
    tmp_path,
    *,
    revision_response: _SessionControl,
    host_client=SimpleNamespace(),
):
    with CAP08._load_align("cap40b_recovery_sync") as align03:
        with R1._load_live_parking() as live:
            target = CAP08._RelocatableTarget()
            capture = {}

            live.align03 = align03
            live.carla = SimpleNamespace(Transform=lambda: object())
            live.session01 = SimpleNamespace(
                _write_json=lambda path, payload: path.write_text(
                    json.dumps(payload), encoding="utf-8"
                ),
                _context_payload=lambda state: {"state": dict(state)},
                _session_control=revision_response,
            )
            live.entry04.CONTEXT_REVISION = 7
            live.entry04.PARKING_CONTEXT = None

            def fake_recovery(**kwargs):
                # Real restaging phases advance the Kernel Session revision.
                align03.CONTEXT_REVISION = 10
                capture["recovery_authorization"] = kwargs["authorization"]
                capture["recovery_calls"] = capture.get("recovery_calls", 0) + 1
                return {
                    "ok": True,
                    "record": {
                        "ok": True,
                        "executed": True,
                        "reason": None,
                    },
                    "target": target,
                    "measurement": SimpleNamespace(to_metadata=lambda: {}),
                    "state": {
                        "x": 0.0,
                        "y": 0.0,
                        "yaw_deg": 0.0,
                        "yaw_rad": 0.0,
                        "speed": 0.0,
                        "frame": 50,
                    },
                    "samples": [],
                }

            def fake_verify(target_arg, **kwargs):
                return SimpleNamespace(
                    completed=True,
                    reasons=(),
                    to_metadata=lambda: {"completed": True},
                )

            def fake_reobservation(**kwargs):
                capture["reobservation_revision"] = live.entry04.CONTEXT_REVISION
                capture["reobservation_align_revision"] = (
                    align03.CONTEXT_REVISION
                )
                capture["reobservation_calls"] = (
                    capture.get("reobservation_calls", 0) + 1
                )
                return {
                    "ok": False,
                    "status": "SAFE_STOP",
                    "reasons": ["fixture_reobservation_failed"],
                    "stages": [],
                }

            monkeypatch.setattr(align03, "_measure", lambda *a, **kw: (
                SimpleNamespace(to_metadata=lambda: {"pose": "fixture"}),
                {
                    "x": 0.0,
                    "y": 0.0,
                    "yaw_deg": 0.0,
                    "yaw_rad": 0.0,
                    "speed": 0.0,
                    "frame": 40,
                },
                [],
            ))
            monkeypatch.setattr(
                align03, "make_alignment_handler", lambda **kwargs: (lambda p: {})
            )
            monkeypatch.setattr(
                align03, "_execute_wide_reposition_recovery", fake_recovery
            )
            monkeypatch.setattr(align03, "verify_alignment", fake_verify)
            monkeypatch.setattr(
                live, "_run_restaging_reobservation", fake_reobservation
            )
            monkeypatch.setattr(
                live.entry04,
                "main",
                lambda *a, **kw: capture.setdefault("entry_main_calls", 0) + 1,
                raising=False,
            )

            record = live._run_entry_restaging(
                session=R1._Session(),
                ego=object(),
                host_client=host_client,
                bridge=None,
                binding=None,
                binding_path="",
                target=target,
                entry_result=R1._eligible_entry_result(),
                entry_dir=tmp_path / "entry",
                host_session_id="cap40b-session",
                host_context_revision=7,
                collision_events=[],
                state={"x": 0.0, "y": 0.0, "yaw_rad": 0.0, "speed": 0.0},
                approach_live={},
                out_dir=tmp_path / "restaging",
                authorization_metadata=_sync_authorization_metadata(target),
                args=SimpleNamespace(host="127.0.0.1", port=2000),
                kernel_host="kernel_host",
                after_entry=None,
            )
            return record, capture


def test_restaging_syncs_context_revision_before_fresh_reobservation(
    monkeypatch, tmp_path
):
    control = _SessionControl(accepted=True, revision=10)
    record, capture = _run_restaging_after_recovery(
        monkeypatch, tmp_path, revision_response=control
    )
    assert capture["recovery_calls"] == 1
    assert isinstance(capture["recovery_authorization"], AlignmentAuthorization)
    assert control.calls == [
        {
            "capability": "session.get",
            "payload": {"session_id": "cap40b-session"},
            "request_id": "cap08c-02-entry-restaging-session-get",
            "session_id": "cap40b-session",
            "expected_revision": None,
        }
    ]
    assert capture["reobservation_revision"] == 10
    assert capture["reobservation_align_revision"] == 10
    assert record["post_restaging_context_revision"] == {
        "context_revision": 10,
        "request_id": "cap08c-02-entry-restaging-session-get",
    }
    assert record["status"] == "SAFE_STOP"
    assert record["failure_class"] == "REOBSERVATION"


@pytest.mark.parametrize(
    "control",
    [
        _SessionControl(
            accepted=False,
            revision=10,
            error={"code": "ERR_SESSION", "message": "session unavailable"},
        ),
        _SessionControl(raise_error=RuntimeError("host transport down")),
    ],
    ids=["rejected", "exception"],
)
def test_restaging_session_revision_sync_failure_fails_closed(
    monkeypatch, tmp_path, control
):
    record, capture = _run_restaging_after_recovery(
        monkeypatch, tmp_path, revision_response=control
    )
    assert capture["recovery_calls"] == 1
    assert "reobservation_calls" not in capture
    assert "entry_main_calls" not in capture
    assert record["ok"] is False
    assert record["status"] == "SAFE_STOP"
    assert record["failure_class"] == "EXECUTION"
    assert str(record["reason"]).startswith(
        "entry_restaging_session_revision_sync_failed:"
    )


def test_restaging_sync_failure_without_host_client_blocks_successful_recovery(
    monkeypatch, tmp_path
):
    control = _SessionControl(accepted=True, revision=10)
    record, capture = _run_restaging_after_recovery(
        monkeypatch, tmp_path, revision_response=control, host_client=None
    )
    assert control.calls == []
    assert "reobservation_calls" not in capture
    assert record["ok"] is False
    assert record["status"] == "SAFE_STOP"
    assert record["failure_class"] == "EXECUTION"
    assert record["reason"] == (
        "entry_restaging_session_revision_sync_failed:host_client_unavailable"
    )


def _confirmed_verification(task_id="cap07b-02"):
    return TargetVerificationResult(
        stage=AutonomousParkingStage.TARGET_CONFIRMED,
        task_id=task_id,
        target_id="bay03",
        bay_id="bay03",
        slot_node_id="park_slot",
        approach_node_id="park_entry",
        observation_ids=("fresh_a", "fresh_b"),
        observation_image_hashes=("sha_a", "sha_b"),
        identity_verified=True,
        occupancy_verified=True,
        evidence_sufficient=True,
        target_confirmed=True,
        reasons=(),
        stage_history=(
            AutonomousParkingStage.APPROACH_COMPLETED,
            AutonomousParkingStage.VERIFYING_TARGET,
            AutonomousParkingStage.TARGET_CONFIRMED,
        ),
    )


@pytest.mark.parametrize(
    "frame_ids,expected_ok,expected_status",
    [
        ([201, 202], True, "RESTAGING_REOBSERVED"),
        ([200, 201], False, "SAFE_STOP"),
        ([], False, "SAFE_STOP"),
    ],
)
def test_restaging_reobservation_requires_fresh_frames_after_restaging(
    tmp_path, frame_ids, expected_ok, expected_status
):
    with R1._load_live_parking() as live:
        live.session01._context_payload = lambda state: {}
        live.session01._write_json = lambda path, payload: path.write_text(
            json.dumps(payload), encoding="utf-8"
        )
        verification_object = _confirmed_verification() if frame_ids else None
        live.session01._run_verification_attempts = lambda **kwargs: {
            "ok": bool(frame_ids),
            "attempts": [
                {
                    "requests": [
                        {
                            "frame_id": frame,
                            "observation_id": f"obs_{frame}",
                        }
                        for frame in frame_ids
                    ]
                }
            ],
            "result_object": verification_object,
            "reasons": [] if frame_ids else ["no_observation"],
        }
        result = live._run_restaging_reobservation(
            session=SimpleNamespace(),
            ego=SimpleNamespace(),
            out_dir=tmp_path,
            binding=SimpleNamespace(bay_id="bay03", slot_node_id="park_slot"),
            approach_live=SimpleNamespace(),
            host_client=SimpleNamespace(),
            session_id="cap40b-session",
            state={"x": 0.0, "y": 0.0},
            collision_count=0,
            restaging_final_state={
                "x": 0.0,
                "y": 0.0,
                "yaw_rad": 0.0,
                "speed": 0.0,
                "frame": 200,
            },
        )
    assert result["ok"] is expected_ok
    assert result["status"] == expected_status
    if not expected_ok:
        assert result["reasons"]
        if frame_ids:
            assert any(
                "post_alignment_frame_not_after_alignment" in reason
                for reason in result["reasons"]
            )
    else:
        assert result["authorization"]["decision"] == "ENTRY_AUTHORIZED"
        assert result["frame_ids"] == frame_ids
