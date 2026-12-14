"""A deliberately small expression language for learned parameter specs.

Generated skills never contain executable Python. They contain arithmetic,
comparisons and calls to a fixed set of numeric functions. This module parses
the expression with :mod:`ast` and evaluates only whitelisted node types.
Attribute access, subscripting, comprehensions, lambdas and imports are
rejected.

Evaluation is also resource-bounded: expression length, AST size and depth,
integer size and exponent magnitude are checked before any arithmetic that
could be expensive is performed. Every numeric failure (zero division,
overflow, domain errors, non-finite results, illegal operand types) is turned
into :class:`ExpressionError` so the learning pipeline never sees an internal
interpreter exception.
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

#: Hard limits applied before evaluation. They are far above anything the
#: generated specification needs, and they bound the work a malicious or
#: corrupted expression can request.
MAX_EXPRESSION_LENGTH = 4096
MAX_AST_NODES = 256
MAX_AST_DEPTH = 32
MAX_INTEGER_BITS = 512
MAX_POW_EXPONENT = 64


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


def _check_limits(tree: ast.AST) -> None:
    """Bound AST size and depth before any node is evaluated."""

    count = 0
    stack: list[tuple[ast.AST, int]] = [(tree, 1)]
    while stack:
        node, depth = stack.pop()
        count += 1
        if count > MAX_AST_NODES:
            raise ExpressionError(
                f"expression has more than {MAX_AST_NODES} syntax nodes"
            )
        if depth > MAX_AST_DEPTH:
            raise ExpressionError(
                f"expression nesting depth exceeds {MAX_AST_DEPTH}"
            )
        for child in ast.iter_child_nodes(node):
            stack.append((child, depth + 1))


def _parse(expression: str) -> ast.Expression:
    if not isinstance(expression, str) or not expression.strip():
        raise ExpressionError("expression must be a non-blank string")
    if len(expression) > MAX_EXPRESSION_LENGTH:
        raise ExpressionError(
            f"expression length exceeds {MAX_EXPRESSION_LENGTH} characters"
        )
    try:
        tree = ast.parse(expression, mode="eval")
    except (SyntaxError, ValueError, TypeError, RecursionError, MemoryError) as error:
        raise ExpressionError(f"invalid expression {expression!r}: {error}") from error
    _check_limits(tree)
    return tree


def expression_names(expression: str) -> set[str]:
    tree = _parse(expression)
    names: set[str] = set()
    for node in ast.walk(tree):
        if isinstance(node, ast.Name):
            if node.id in _FUNCTIONS or node.id in _CONSTANTS:
                continue
            names.add(node.id)
    return names


def _require_number(value: Any, context: str) -> Any:
    """Validate an intermediate result before it can feed another operation."""

    if isinstance(value, bool):
        return value
    if isinstance(value, int):
        if abs(value).bit_length() > MAX_INTEGER_BITS:
            raise ExpressionError(
                f"{context} produced an integer larger than {MAX_INTEGER_BITS} bits"
            )
        return value
    if isinstance(value, float):
        if not math.isfinite(value):
            raise ExpressionError(f"{context} produced a non-finite number")
        return value
    if isinstance(value, complex):
        raise ExpressionError(f"{context} produced a complex number")
    raise ExpressionError(
        f"{context} produced a non-numeric value of type {type(value).__name__}"
    )


def _safe_pow(base: Any, exponent: Any) -> Any:
    try:
        magnitude = abs(exponent)
    except TypeError as error:
        raise ExpressionError("exponent is not numeric") from error
    if isinstance(magnitude, complex) or not isinstance(magnitude, (int, float)):
        raise ExpressionError("exponent is not a real number")
    if not math.isfinite(float(magnitude)):
        raise ExpressionError("exponent is not finite")
    if magnitude > MAX_POW_EXPONENT:
        raise ExpressionError(
            f"power exponent exceeds the {MAX_POW_EXPONENT} limit"
        )
    if isinstance(base, int) and isinstance(exponent, int) and exponent > 1:
        if abs(base) > 1 and abs(base).bit_length() * exponent > MAX_INTEGER_BITS:
            raise ExpressionError("integer power would produce an oversized integer")
    if base == 0 and exponent < 0:
        raise ExpressionError("zero cannot be raised to a negative power")
    try:
        result = base**exponent
    except (ArithmeticError, ValueError, TypeError) as error:
        raise ExpressionError(f"power operation failed: {error}") from error
    return result


def _eval(node: ast.AST, variables: Mapping[str, Any]) -> Any:
    if isinstance(node, ast.Expression):
        return _eval(node.body, variables)
    if isinstance(node, ast.Constant):
        value = node.value
        if isinstance(value, bool):
            return value
        if isinstance(value, int):
            if abs(value).bit_length() > MAX_INTEGER_BITS:
                raise ExpressionError(
                    f"integer literal exceeds {MAX_INTEGER_BITS} bits"
                )
            return value
        if isinstance(value, float):
            if not math.isfinite(value):
                raise ExpressionError("numeric literal is not finite")
            return value
        raise ExpressionError(f"unsupported constant {value!r}")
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
            try:
                number = float(value)
            except (TypeError, ValueError, OverflowError) as error:
                raise ExpressionError(f"variable {node.id!r} is not numeric") from error
            if not math.isfinite(number):
                raise ExpressionError(f"variable {node.id!r} is not finite")
            return number
        raise ExpressionError(f"variable {node.id!r} is not numeric")
    if isinstance(node, ast.BinOp):
        left = _eval(node.left, variables)
        right = _eval(node.right, variables)
        if isinstance(node.op, ast.Pow):
            result = _safe_pow(left, right)
        else:
            if isinstance(node.op, (ast.Div, ast.Mod)) and right == 0:
                operator = "division" if isinstance(node.op, ast.Div) else "modulo"
                raise ExpressionError(f"{operator} by zero")
            try:
                if isinstance(node.op, ast.Add):
                    result = left + right
                elif isinstance(node.op, ast.Sub):
                    result = left - right
                elif isinstance(node.op, ast.Mult):
                    result = left * right
                elif isinstance(node.op, ast.Div):
                    result = left / right
                elif isinstance(node.op, ast.Mod):
                    result = left % right
                else:
                    raise ExpressionError(
                        f"unsupported operator {type(node.op).__name__}"
                    )
            except ExpressionError:
                raise
            except (ArithmeticError, ValueError, TypeError) as error:
                raise ExpressionError(f"arithmetic error: {error}") from error
        return _require_number(result, "binary operation")
    if isinstance(node, ast.UnaryOp):
        operand = _eval(node.operand, variables)
        if isinstance(node.op, ast.USub):
            return _require_number(-operand, "unary negation")
        if isinstance(node.op, ast.UAdd):
            return _require_number(+operand, "unary plus")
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
        name = node.func.id
        try:
            result = _FUNCTIONS[name](*args)
        except (ArithmeticError, ValueError, TypeError) as error:
            raise ExpressionError(f"function {name!r} failed: {error}") from error
        return _require_number(result, f"function {name!r}")
    raise ExpressionError(f"unsupported expression node {type(node).__name__}")


def evaluate_expression(expression: str, variables: Mapping[str, Any]) -> float:
    try:
        value = _eval(_parse(expression), variables)
    except ExpressionError:
        raise
    except (ArithmeticError, ValueError, TypeError, RecursionError) as error:
        raise ExpressionError(f"expression evaluation failed: {error}") from error
    if isinstance(value, bool):
        return 1.0 if value else 0.0
    if not isinstance(value, (int, float)):
        raise ExpressionError(f"expression is not numeric: {expression!r}")
    try:
        number = float(value)
    except (TypeError, ValueError, OverflowError) as error:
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
    except ExpressionError:
        raise
    except (ArithmeticError, ValueError, TypeError, RecursionError) as error:
        raise ExpressionError(f"expression evaluation failed: {error}") from error
    return bool(value)
