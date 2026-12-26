"""CAP-15-03-04-02-02: production entry wiring (static structure).

The entry script imports CARLA, so this test inspects its AST instead of
importing it. It asserts the factual wiring claims:

* the LIVE planner output goes through the requirement chain;
* ``compose_planner_graph`` is only reachable behind ``not requirement_mode``;
* every motion stage goes through ``execute_production_requirement_graph``;
* completion is read from the existing completion gate, not from the graph.
"""

from __future__ import annotations

import ast
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
SCRIPT = ROOT / "scripts/cap130102_graph_parking.py"


def _tree() -> ast.Module:
    return ast.parse(SCRIPT.read_text(encoding="utf-8"))


def _function(tree: ast.Module, name: str) -> ast.FunctionDef:
    for node in ast.walk(tree):
        if isinstance(node, ast.FunctionDef) and node.name == name:
            return node
    raise AssertionError(f"function {name!r} not found")


def _call_names(node: ast.AST) -> set[str]:
    names: set[str] = set()
    for item in ast.walk(node):
        if isinstance(item, ast.Call):
            target = item.func
            if isinstance(target, ast.Name):
                names.add(target.id)
            elif isinstance(target, ast.Attribute):
                names.add(target.attr)
    return names


def _string_constants(node: ast.AST) -> set[str]:
    return {
        item.value
        for item in ast.walk(node)
        if isinstance(item, ast.Constant) and isinstance(item.value, str)
    }


def test_requirement_path_uses_the_real_planner_output_chain() -> None:
    tree = _tree()
    helper = _function(tree, "_run_requirement_production_path")
    calls = _call_names(helper)

    assert "build_production_scene_plan" in calls
    assert "build_requirement_context" in calls
    assert "execute_production_requirement_graph" in calls
    assert "plan_trust" in calls
    assert "upstream_evidence" in calls

    constants = _string_constants(helper)
    assert "vln.task.understanding" in constants
    assert "vln.binding.scene" in constants
    assert "vln.approach.endpoint_plan" in constants
    assert "vln.verification.live_target" in constants
    assert "vln.verification.final" in constants
    assert "vln.verification.completion_gate" in constants


def test_main_selects_the_requirement_path_for_live_planner_output() -> None:
    tree = _tree()
    main = _function(tree, "main")
    source = ast.get_source_segment(SCRIPT.read_text(encoding="utf-8"), main)
    assert source is not None
    assert "requirement_mode = bool(" in source
    assert 'planner_source == "LIVE"' in source
    assert "_run_requirement_production_path(" in source


def test_compose_planner_graph_is_not_the_live_execution_path() -> None:
    tree = _tree()
    main = _function(tree, "main")
    parents: dict[ast.AST, ast.AST] = {}
    for parent in ast.walk(main):
        for child in ast.iter_child_nodes(parent):
            parents[child] = parent

    guarded = 0
    for node in ast.walk(main):
        if not isinstance(node, ast.Call):
            continue
        target = node.func
        is_composer = (
            isinstance(target, ast.Name) and target.id == "compose_planner_graph"
        ) or (
            isinstance(target, ast.Attribute)
            and target.attr == "compose_planner_graph"
        )
        if not is_composer:
            continue
        current: ast.AST = node
        found = False
        while current in parents:
            current = parents[current]
            if isinstance(current, ast.If):
                test = current.test
                if (
                    isinstance(test, ast.UnaryOp)
                    and isinstance(test.op, ast.Not)
                    and isinstance(test.operand, ast.Name)
                    and test.operand.id == "requirement_mode"
                ):
                    found = True
                    break
        assert found, (
            "compose_planner_graph is called outside a `not requirement_mode` "
            "guard, so it would remain the live execution path"
        )
        guarded += 1
    assert guarded == 1


def test_requirement_completion_does_not_write_parking_completed_directly() -> None:
    tree = _tree()
    helper = _function(tree, "_run_requirement_production_path")
    source = ast.get_source_segment(SCRIPT.read_text(encoding="utf-8"), helper)
    assert source is not None
    # The gate is the only source of the completion flag in the helper.
    assert "gate_completed = bool(" in source
    assert 'gate_out.get("parking_completed") is True' in source
    assert "ProductionRequirementStatus.COMPLETED" in source
    assert "parking_completed=gate_completed" in source
    # The requirement result itself never carries a completion flag.
    assert "requirement.parking_completed" not in source