"""Phase D: a versioned, stateful library of learned skill candidates.

States and transitions are explicit. A generated candidate starts at
``DISCOVERED``; only a passing held-out validation may move it to ``ACCEPTED``.
``PRODUCTION_READY`` requires a separate authorization record with real motion
evidence and is never inferred from offline validation.
"""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from typing import Any, Iterable, Mapping, Optional

from vln.skills.contract import (
    PortSpec,
    Requirement,
    SkillContract,
    SkillMode,
    SkillStatus,
    TerminalRole,
    validate_version,
)
from vln.skills.registry import SkillRegistry

from .interpreter import instantiate_entry_maneuver_profile
from .schema import (
    SCHEMA_LIBRARY,
    SKILL_STATES,
    read_json,
    utc_now,
    write_json_atomic,
)

TRANSITIONS = {
    "DISCOVERED": {"GENERATED", "DEPRECATED"},
    "GENERATED": {"VALIDATING", "DEPRECATED"},
    "VALIDATING": {"ACCEPTED", "GENERATED", "DEPRECATED"},
    "ACCEPTED": {"PRODUCTION_READY", "DEPRECATED"},
    "PRODUCTION_READY": {"DEPRECATED"},
    "DEPRECATED": set(),
}


class LibraryError(ValueError):
    pass


class LibraryConflict(LibraryError):
    pass


class TransitionError(LibraryError):
    pass


def _version_key(version: str) -> tuple[int, int, int]:
    return validate_version(version)


def _port(payload: Mapping[str, Any]) -> PortSpec:
    return PortSpec(
        name=str(payload["name"]),
        type=str(payload["type"]),
        required=bool(payload.get("required", True)),
        description=str(payload.get("description", "")),
    )


def contract_from_spec(spec: Mapping[str, Any]) -> SkillContract:
    implementation_reference = str(spec.get("implementation_reference", ""))
    if implementation_reference.rsplit(":", 1)[-1] != instantiate_entry_maneuver_profile.__name__:
        raise LibraryError(
            "candidate implementation must be the trusted maneuver interpreter"
        )
    return SkillContract(
        skill_id=str(spec["skill_id"]),
        name=str(spec["name"]),
        version=str(spec["version"]),
        description=str(spec["description"]),
        input_schema=tuple(_port(item) for item in spec.get("input_schema", [])),
        output_schema=tuple(_port(item) for item in spec.get("output_schema", [])),
        preconditions=tuple(
            Requirement(
                code=str(item["code"]),
                description=str(item.get("description", "")),
            )
            for item in spec.get("preconditions", [])
        ),
        postconditions=tuple(
            Requirement(
                code=str(item["code"]),
                description=str(item.get("description", "")),
            )
            for item in spec.get("postconditions", [])
        ),
        failure_states=frozenset(str(item) for item in spec.get("failure_states", [])),
        required_capabilities=tuple(str(item) for item in spec.get("required_capabilities", [])),
        execution_mode=str(spec.get("execution_mode", SkillMode.COMPUTE)),
        implementation_reference=implementation_reference,
        implementation=instantiate_entry_maneuver_profile,
        status=str(spec.get("status", SkillStatus.IMPLEMENTED)),
        existing_stage=spec.get("existing_stage"),
        terminal_role=str(spec.get("terminal_role", TerminalRole.NONE)),
        kernel_capability=spec.get("kernel_capability"),
        metadata=dict(spec.get("metadata") or {}),
    )


def _key(skill_id: str, version: str) -> str:
    return f"{skill_id}@{version}"


def _authorization_ok(authorization: Any) -> tuple[bool, list[str]]:
    if not isinstance(authorization, Mapping):
        return False, ["authorization_record_missing"]
    problems = []
    if not isinstance(authorization.get("authorized_by"), str) or not authorization["authorized_by"].strip():
        problems.append("authorized_by_missing")
    if not isinstance(authorization.get("authorization_ref"), str) or not authorization["authorization_ref"].strip():
        problems.append("authorization_ref_missing")
    if authorization.get("human_approved") is not True:
        problems.append("human_approval_missing")
    refs = authorization.get("real_motion_evidence_refs")
    if not isinstance(refs, list) or not refs:
        problems.append("real_motion_evidence_missing")
    if authorization.get("different_target_geometry_verified") is not True:
        problems.append("different_target_geometry_not_verified")
    return not problems, problems


@dataclass
class LearnedSkillLibrary:
    path: Path
    data: dict

    @classmethod
    def create(cls, path: str | Path) -> "LearnedSkillLibrary":
        target = Path(path)
        payload = {
            "schema": SCHEMA_LIBRARY,
            "created_at_utc": utc_now(),
            "updated_at_utc": utc_now(),
            "skills": {},
        }
        return cls(path=target, data=payload)

    @classmethod
    def load(cls, path: str | Path) -> "LearnedSkillLibrary":
        target = Path(path)
        payload = read_json(target)
        if not isinstance(payload, Mapping) or payload.get("schema") != SCHEMA_LIBRARY:
            raise LibraryError(f"not a learned skill library: {target}")
        return cls(path=target, data=dict(payload))

    @classmethod
    def open_or_create(cls, path: str | Path) -> "LearnedSkillLibrary":
        target = Path(path)
        if target.is_file():
            return cls.load(target)
        return cls.create(target)

    def save(self) -> Path:
        self.data["updated_at_utc"] = utc_now()
        return write_json_atomic(self.path, self.data)

    # -- registration ---------------------------------------------------

    def add_candidate(self, candidate: Mapping[str, Any], *, state: str = "DISCOVERED") -> dict:
        if state not in SKILL_STATES:
            raise LibraryError(f"unknown state {state!r}")
        if state != "DISCOVERED":
            raise LibraryError("a newly generated candidate must start at DISCOVERED")
        skill_id = str(candidate.get("skill_id"))
        version = str(candidate.get("version"))
        digest = str(candidate.get("candidate_sha256"))
        key = _key(skill_id, version)
        existing = self.data["skills"].get(key)
        if existing is not None:
            if existing.get("candidate_sha256") == digest:
                return existing
            raise LibraryConflict(
                f"{key} already exists with a different candidate hash; bump the version"
            )
        entry = {
            "key": key,
            "skill_id": skill_id,
            "version": version,
            "state": state,
            "candidate_sha256": digest,
            "candidate": dict(candidate),
            "state_history": [
                {
                    "state": state,
                    "at_utc": utc_now(),
                    "reason": "candidate_generated",
                    "evidence_refs": list(candidate.get("source_episodes") or []),
                }
            ],
            "validation": None,
            "production_authorization": None,
        }
        self.data["skills"][key] = entry
        return entry

    def transition(
        self,
        key: str,
        new_state: str,
        *,
        reason: str,
        evidence_refs: Iterable[str] = (),
        validation_report: Optional[Mapping[str, Any]] = None,
        authorization: Optional[Mapping[str, Any]] = None,
    ) -> dict:
        if new_state not in SKILL_STATES:
            raise TransitionError(f"unknown state {new_state!r}")
        entry = self.data["skills"].get(key)
        if entry is None:
            raise LibraryError(f"unknown skill key {key!r}")
        current = entry["state"]
        if new_state == current:
            return entry
        if new_state not in TRANSITIONS.get(current, set()):
            raise TransitionError(f"illegal transition {current} -> {new_state} for {key}")
        if new_state == "ACCEPTED":
            if not isinstance(validation_report, Mapping) or validation_report.get("ok") is not True:
                raise TransitionError("ACCEPTED requires a passing validation report")
            if validation_report.get("candidate_sha256") != entry.get("candidate_sha256"):
                raise TransitionError("validation report does not match the candidate hash")
            entry["validation"] = {
                "validation_sha256": validation_report.get("validation_sha256"),
                "ok": validation_report.get("ok"),
                "validation_scope": validation_report.get("validation_scope"),
                "held_out": validation_report.get("held_out"),
                "production_ready": validation_report.get("production_ready"),
                "production_blockers": validation_report.get("production_blockers"),
                "report": dict(validation_report),
            }
        if new_state == "PRODUCTION_READY":
            ok, problems = _authorization_ok(authorization)
            if not ok:
                raise TransitionError(
                    "PRODUCTION_READY requires authorization: " + ", ".join(problems)
                )
            if not isinstance(entry.get("validation"), Mapping) or entry["validation"].get("ok") is not True:
                raise TransitionError("PRODUCTION_READY requires a passing ACCEPTED validation")
            entry["production_authorization"] = dict(authorization)
        entry["state"] = new_state
        entry["state_history"].append(
            {
                "state": new_state,
                "from": current,
                "at_utc": utc_now(),
                "reason": reason,
                "evidence_refs": list(evidence_refs),
                "authorization": dict(authorization) if isinstance(authorization, Mapping) else None,
            }
        )
        return entry

    # -- queries --------------------------------------------------------

    def get(self, skill_id: str, version: str) -> dict:
        entry = self.data["skills"].get(_key(skill_id, version))
        if entry is None:
            raise LibraryError(f"unknown skill {skill_id}@{version}")
        return entry

    def entries(self) -> list[dict]:
        return list(self.data["skills"].values())

    def by_state(self, *states: str) -> list[dict]:
        allowed = set(states)
        return [entry for entry in self.entries() if entry["state"] in allowed]

    def latest(self, skill_id: str, *, states: Iterable[str] = ("ACCEPTED", "PRODUCTION_READY")) -> Optional[dict]:
        allowed = set(states)
        candidates = [
            entry
            for entry in self.entries()
            if entry["skill_id"] == skill_id and entry["state"] in allowed
        ]
        if not candidates:
            return None
        return max(candidates, key=lambda entry: _version_key(entry["version"]))

    def contract(self, entry: Mapping[str, Any]) -> SkillContract:
        return contract_from_spec(entry["candidate"]["contract_spec"])

    def bind_into(
        self,
        registry: SkillRegistry,
        *,
        states: Iterable[str] = ("ACCEPTED",),
    ) -> SkillRegistry:
        allowed = set(states)
        bound = registry.clone()
        latest: dict[str, dict] = {}
        for entry in self.entries():
            if entry["state"] not in allowed:
                continue
            current = latest.get(entry["skill_id"])
            if current is None or _version_key(entry["version"]) > _version_key(current["version"]):
                latest[entry["skill_id"]] = entry
        for entry in latest.values():
            if entry["skill_id"] in bound:
                raise LibraryConflict(
                    f"skill {entry['skill_id']!r} already exists in the target registry"
                )
            bound.register(self.contract(entry))
        return bound

    def summary(self) -> dict:
        counts = {state: 0 for state in SKILL_STATES}
        for entry in self.entries():
            counts[entry["state"]] = counts.get(entry["state"], 0) + 1
        return {
            "schema": self.data.get("schema"),
            "updated_at_utc": self.data.get("updated_at_utc"),
            "skill_count": len(self.entries()),
            "state_counts": counts,
            "skills": [
                {
                    "key": entry["key"],
                    "state": entry["state"],
                    "candidate_sha256": entry["candidate_sha256"],
                    "source_episode_count": len(entry["candidate"].get("source_episodes") or []),
                    "validation_sha256": (
                        entry["validation"].get("validation_sha256")
                        if isinstance(entry.get("validation"), Mapping)
                        else None
                    ),
                    "production_authorized": entry.get("production_authorization") is not None,
                }
                for entry in sorted(self.entries(), key=lambda item: item["key"])
            ],
        }