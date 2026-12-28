"""Declaring tunable numbers once, so that code, docs and sliders all agree.

A parameter set is a frozen dataclass whose fields are made with `param(...)`:

    @dataclass(frozen=True)
    class PurePursuitParams:
        lookahead: float = param(5.0, 0.5, 20.0, "m", "Distance to the goal point")

`specs(PurePursuitParams)` then lists every field with its range, unit and
description. The UI builds one slider per entry and never needs to know which
controller it is showing.

The range is what a slider offers, not a hard limit: code may go outside it.
"""

from __future__ import annotations

from dataclasses import dataclass, field, fields
from typing import Any


@dataclass(frozen=True)
class ParamSpec:
    name: str
    default: float | int
    low: float | int
    high: float | int
    unit: str
    description: str

    @property
    def is_integer(self) -> bool:
        return isinstance(self.default, int)


def param(default: float | int, low: float | int, high: float | int, unit: str, description: str) -> Any:
    """A dataclass field that carries its own range, unit and description."""
    if not low <= default <= high:
        raise ValueError(f"default {default} is outside [{low}, {high}]")
    return field(
        default=default,
        metadata={"low": low, "high": high, "unit": unit, "description": description},
    )


def specs(params: Any) -> list[ParamSpec]:
    """All declared parameters of a parameter dataclass (class or instance)."""
    return [
        ParamSpec(name=f.name, default=f.default, **f.metadata)
        for f in fields(params)
        if "low" in f.metadata
    ]
