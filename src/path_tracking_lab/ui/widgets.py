"""Turns declared parameters into sliders.

Streamlit reruns the whole page after every change and forgets a widget as soon
as it is not drawn. So the real values live in our own dictionary, and the
widgets are only a view of it. That is why a controller still has your settings
when you switch away and back.
"""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import replace
from typing import Any

import streamlit as st

from path_tracking_lab.params import ParamSpec, specs


def _values() -> dict[str, float | int]:
    return st.session_state.setdefault("values", {})


def reset_values() -> None:
    """Put every parameter back to its default."""
    _values().clear()


def set_values(group: str, params: Any) -> None:
    """Overwrite a group's values, e.g. to copy the plant into the model."""
    for spec in specs(params):
        _values()[f"{group}.{spec.name}"] = getattr(params, spec.name)


def _store(key: str, widget_key: str) -> None:
    _values()[key] = st.session_state[widget_key]


def _number(spec: ParamSpec, key: str) -> float | int:
    """A slider and a number box showing the same value."""
    value = _values().get(key, spec.default)
    unit = "" if spec.unit == "-" else f" [{spec.unit}]"
    label = f"{spec.name}{unit}"
    help_text = f"{spec.description}. Default {spec.default:g}."

    slider_key, box_key = f"slider.{key}", f"box.{key}"
    st.session_state[slider_key] = st.session_state[box_key] = value
    shared = {
        "min_value": spec.low,
        "max_value": spec.high,
        "step": spec.step,
        "format": "%d" if spec.is_integer else f"%.{spec.decimals}f",
        "on_change": _store,
    }
    left, right = st.columns([3, 2], vertical_alignment="bottom")
    left.slider(label, key=slider_key, help=help_text, args=(key, slider_key), **shared)
    right.number_input(label, key=box_key, label_visibility="collapsed", args=(key, box_key), **shared)
    return value


def param_sliders(group: str, params_type: type, defaults: Mapping[str, float] | None = None) -> Any:
    """Draw one slider per declared parameter and return the filled-in dataclass.

    `defaults` overrides declared defaults, for values that depend on context.
    """
    chosen = {}
    for spec in specs(params_type):
        if defaults and spec.name in defaults:
            spec = replace(spec, default=defaults[spec.name])
        chosen[spec.name] = _number(spec, f"{group}.{spec.name}")
    if not chosen:
        st.caption("Nothing to tune here.")
    return params_type(**chosen)


def changed_settings(params: Any, defaults: Mapping[str, float] | None = None) -> list[str]:
    """Settings that differ from their defaults, as short text."""
    expected = {spec.name: spec.default for spec in specs(params)} | dict(defaults or {})
    return [f"{name}={getattr(params, name):g}" for name, default in expected.items() if getattr(params, name) != default]
