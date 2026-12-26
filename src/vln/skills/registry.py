"""In-process skill registry and capability discovery.

The registry is deliberately small: a dict of contracts plus queries by
capability, execution mode and port types. It is *not* a plugin system and has
no external service dependency.

Two discovery rules matter for the automatic composer:

* a query over an output type finds every skill that can produce it, without
  the caller naming a fixed list;
* ``executable_only`` filters out ``DECLARED``/``UNAVAILABLE`` contracts, so an
  algorithm that only exists in the repository cannot masquerade as callable.
"""

from __future__ import annotations

from typing import Iterable, Optional, Sequence

from .contract import (
    SkillContract,
    SkillContractError,
    SkillMode,
    SkillStatus,
    UnknownSkillError,
    VersionMismatchError,
    types_compatible,
    validate_version,
)

__all__ = ["SkillRegistry"]


def _version_satisfies(version: str, constraint: str) -> bool:
    if constraint in ("", "*"):
        return True
    if constraint.startswith(">="):
        return validate_version(version) >= validate_version(constraint[2:].strip())
    if constraint.startswith("=="):
        return validate_version(version) == validate_version(constraint[2:].strip())
    return version == constraint


class SkillRegistry:
    """A queryable set of skill contracts."""

    def __init__(self) -> None:
        self._contracts: dict[str, SkillContract] = {}

    def register(self, contract: SkillContract, *, replace: bool = False) -> SkillContract:
        if not isinstance(contract, SkillContract):
            raise TypeError("contract must be a SkillContract")
        existing = self._contracts.get(contract.skill_id)
        if existing is not None and not replace:
            raise SkillContractError(
                f"skill {contract.skill_id!r} is already registered "
                f"(version {existing.version})"
            )
        if existing is not None and existing.version == contract.version and not replace:
            raise SkillContractError(
                f"skill {contract.skill_id!r} version {contract.version} already exists"
            )
        self._contracts[contract.skill_id] = contract
        return contract

    def register_all(
        self, contracts: Iterable[SkillContract], *, replace: bool = False
    ) -> "SkillRegistry":
        for contract in contracts:
            self.register(contract, replace=replace)
        return self

    def get(self, skill_id: str, *, version: Optional[str] = None) -> SkillContract:
        contract = self._contracts.get(skill_id)
        if contract is None:
            raise UnknownSkillError(f"unknown skill {skill_id!r}")
        if version is not None and not _version_satisfies(contract.version, version):
            raise VersionMismatchError(
                f"skill {skill_id!r} version is {contract.version}, "
                f"requested {version!r}"
            )
        return contract

    def try_get(self, skill_id: str) -> Optional[SkillContract]:
        return self._contracts.get(skill_id)

    def __contains__(self, skill_id: object) -> bool:
        return isinstance(skill_id, str) and skill_id in self._contracts

    def __len__(self) -> int:
        return len(self._contracts)

    @property
    def skill_ids(self) -> tuple[str, ...]:
        return tuple(sorted(self._contracts))

    # -- discovery -----------------------------------------------------

    def query(
        self,
        *,
        capability: Optional[str] = None,
        execution_mode: Optional[str] = None,
        output_type: Optional[str] = None,
        input_type: Optional[str] = None,
        terminal_role: Optional[str] = None,
        executable_only: bool = False,
        statuses: Optional[Sequence[str]] = None,
    ) -> tuple[SkillContract, ...]:
        """Return contracts matching every supplied constraint.

        Results are sorted by ``skill_id`` so composition is deterministic.
        """

        if execution_mode is not None and execution_mode not in SkillMode.ALL:
            raise ValueError(f"unknown execution_mode {execution_mode!r}")
        allowed_statuses = set(statuses) if statuses is not None else None
        matches: list[SkillContract] = []
        for skill_id in sorted(self._contracts):
            contract = self._contracts[skill_id]
            if executable_only and contract.status not in SkillStatus.EXECUTABLE:
                continue
            if allowed_statuses is not None and contract.status not in allowed_statuses:
                continue
            if capability is not None and capability not in contract.required_capabilities:
                continue
            if execution_mode is not None and contract.execution_mode != execution_mode:
                continue
            if output_type is not None and not any(
                types_compatible(port.type, output_type)
                for port in contract.output_schema
            ):
                continue
            if input_type is not None and not any(
                types_compatible(input_type, port.type)
                for port in contract.input_schema
            ):
                continue
            if terminal_role is not None and contract.terminal_role != terminal_role:
                continue
            matches.append(contract)
        return tuple(matches)

    def discover_for_output(
        self, output_type: str, *, executable_only: bool = False
    ) -> tuple[SkillContract, ...]:
        return self.query(output_type=output_type, executable_only=executable_only)

    def discover_for_capability(
        self, capability: str, *, executable_only: bool = False
    ) -> tuple[SkillContract, ...]:
        return self.query(capability=capability, executable_only=executable_only)

    def supports_version(self, skill_id: str, version: str) -> bool:
        contract = self._contracts.get(skill_id)
        if contract is None:
            return False
        try:
            return _version_satisfies(contract.version, version)
        except ValueError:
            return False

    # -- execution status ---------------------------------------------

    def is_executable(self, skill_id: str) -> bool:
        contract = self._contracts.get(skill_id)
        return contract is not None and contract.status in SkillStatus.EXECUTABLE

    def verify_implementations(self) -> tuple[str, ...]:
        """Import every implemented reference; return human-readable problems.

        This is the guard against a contract that claims an implementation but
        points at a module/function that does not exist.
        """

        problems: list[str] = []
        for skill_id in sorted(self._contracts):
            contract = self._contracts[skill_id]
            if contract.status != SkillStatus.IMPLEMENTED:
                continue
            try:
                resolved = contract.resolve_implementation()
            except Exception as error:  # import errors are contract problems
                problems.append(
                    f"{skill_id}: cannot resolve {contract.implementation_reference!r}: "
                    f"{type(error).__name__}: {error}"
                )
                continue
            if contract.implementation is not None and resolved is not contract.implementation:
                problems.append(
                    f"{skill_id}: implementation_reference resolves to a "
                    "different callable than the registered implementation"
                )
        return tuple(problems)

    def manifests(self) -> tuple[dict, ...]:
        return tuple(
            self._contracts[skill_id].to_manifest()
            for skill_id in sorted(self._contracts)
        )

    def clone(self) -> "SkillRegistry":
        clone = SkillRegistry()
        for contract in self._contracts.values():
            clone.register(contract)
        return clone
