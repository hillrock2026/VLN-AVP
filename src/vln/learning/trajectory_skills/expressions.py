"""A deliberately small expression language for learned parameter specs.

Generated skills never contain executable Python. They contain arithmetic,
comparisons and calls to a fixed set of numeric functions. This module parses
the expression with :mod:`ast` and evaluates only whitelisted node types.
Attribute access, subscripting, comprehensions, lambdas and imports are
rejected.
"""

from __future__ import annotations

import ast
import math
from typing import Any, Mapping, Optional

__all__ = [
    "ExpressionError",
    "MissingVariable",
    "expression_names",
    "evaluate_expression",
    "evaluate_condition",
]


class ExpressionError(ValueError):
    pass


class MissingVariable(ExpressionError):
    def __init__(self, name: str) -> None:
        super().__init__(f"missing variable {name!r}")
        self.name = name


def _clip(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


_FUNCTIONS = {
    "min": min,
    "max": max,
    "abs": abs,
    "clip": _clip,
    "sqrt": math.sqrt,
    "round": round,
    "wrap180": lambda value: (float(value) + 180.0) % 360.0 - 180.0,
    "radians": math.radians,
    "degrees": math.degrees,
}
_CONSTANTS = {"pi": math.pi, "e": math.e}


def _parse(expression: str) -> ast.Expression:
    if not isinstance(expression, str) or not expression.strip():
        raise ExpressionError("expression must be a non-blank string")
    try:
        return ast.parse(expression, mode="eval")
    except SyntaxError as error:
        raise ExpressionError(f"invalid expression {expression!r}: {error}") from error


def expression_names(expression: str) -> set[str]:
    tree = _parse(expression)
    names: set[str] = set()
    for node in ast.walk(tree):
        if isinstance(node, ast.Name):
            if node.id in _FUNCTIONS or node.id in _CONSTANTS:
                continue
            names.add(node.id)
    return names


def _eval(node: ast.AST, variables: Mapping[str, Any]) -> Any:
    if isinstance(node, ast.Expression):
        return _eval(node.body, variables)
    if isinstance(node, ast.Constant):
        if isinstance(node.value, (int, float, bool)):
            return node.value
        raise ExpressionError(f"unsupported constant {node.value!r}")
    if isinstance(node, ast.Name):
        if node.id in _CONSTANTS:
            return _CONSTANTS[node.id]
        if node.id not in variables:
            raise MissingVariable(node.id)
        value = variables[node.id]
        if value is None:
            raise MissingVariable(node.id)
        if isinstance(value, bool):
            return value
        if isinstance(value, (int, float)):
            return float(value)
        raise ExpressionError(f"variable {node.id!r} is not numeric")
    if isinstance(node, ast.BinOp):
        left = _eval(node.left, variables)
        right = _eval(node.right, variables)
        if isinstance(node.op, ast.Add):
            return left + right
        if isinstance(node.op, ast.Sub):
            return left - right
        if isinstance(node.op, ast.Mult):
            return left * right
        if isinstance(node.op, ast.Div):
            return left / right
        if isinstance(node.op, ast.Pow):
            return left ** right
        if isinstance(node.op, ast.Mod):
            return left % right
        raise ExpressionError(f"unsupported operator {type(node.op).__name__}")
    if isinstance(node, ast.UnaryOp):
        operand = _eval(node.operand, variables)
        if isinstance(node.op, ast.USub):
            return -operand
        if isinstance(node.op, ast.UAdd):
            return +operand
        if isinstance(node.op, ast.Not):
            return not operand
        raise ExpressionError(f"unsupported unary operator {type(node.op).__name__}")
    if isinstance(node, ast.BoolOp):
        values = [_eval(item, variables) for item in node.values]
        if isinstance(node.op, ast.And):
            return all(bool(item) for item in values)
        if isinstance(node.op, ast.Or):
            return any(bool(item) for item in values)
        raise ExpressionError("unsupported boolean operator")
    if isinstance(node, ast.Compare):
        left = _eval(node.left, variables)
        for operator, comparator in zip(node.ops, node.comparators):
            right = _eval(comparator, variables)
            if isinstance(operator, ast.Lt):
                ok = left < right
            elif isinstance(operator, ast.LtE):
                ok = left <= right
            elif isinstance(operator, ast.Gt):
                ok = left > right
            elif isinstance(operator, ast.GtE):
                ok = left >= right
            elif isinstance(operator, ast.Eq):
                ok = left == right
            elif isinstance(operator, ast.NotEq):
                ok = left != right
            else:
                raise ExpressionError(
                    f"unsupported comparison {type(operator).__name__}"
                )
            if not ok:
                return False
            left = right
        return True
    if isinstance(node, ast.IfExp):
        return _eval(node.body if _eval(node.test, variables) else node.orelse, variables)
    if isinstance(node, ast.Call):
        if not isinstance(node.func, ast.Name) or node.func.id not in _FUNCTIONS:
            raise ExpressionError("only whitelisted functions may be called")
        if node.keywords:
            raise ExpressionError("keyword arguments are not allowed")
        args = [_eval(argument, variables) for argument in node.args]
        return _FUNCTIONS[node.func.id](*args)
    raise ExpressionError(f"unsupported expression node {type(node).__name__}")


def evaluate_expression(expression: str, variables: Mapping[str, Any]) -> float:
    value = _eval(_parse(expression), variables)
    if isinstance(value, bool):
        return 1.0 if value else 0.0
    try:
        number = float(value)
    except (TypeError, ValueError) as error:
        raise ExpressionError(f"expression is not numeric: {expression!r}") from error
    if not math.isfinite(number):
        raise ExpressionError(f"expression is not finite: {expression!r}")
    return number


def evaluate_condition(expression: str, variables: Mapping[str, Any]) -> Optional[bool]:
    """Evaluate a boolean condition.

    ``None`` means the condition could not be evaluated because evidence is
    missing. It is never coerced to ``False`` or ``True``.
    """

    try:
        value = _eval(_parse(expression), variables)
    except MissingVariable:
        return None
    return bool(value)