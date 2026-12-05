"""YAML loading and read-only preflight. No automatic downloads or path guessing."""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from typing import Any, Mapping

import yaml

from .core.errors import ConfigurationError


@dataclass(frozen=True, slots=True)
class RunConfig:
    source: Path
    project_root: Path
    values: Mapping[str, Any]

    def path(self, value: str) -> Path:
        path = Path(value).expanduser()
        return (path if path.is_absolute() else self.project_root / path).resolve()

    def get(self, dotted_name: str) -> Any:
        value: Any = self.values
        for key in dotted_name.split("."):
            if not isinstance(value, Mapping) or key not in value:
                return None
            value = value[key]
        return value


def load_config(path: str | Path) -> RunConfig:
    source = Path(path).expanduser().resolve()
    with source.open("r", encoding="utf-8-sig") as handle:
        values = yaml.safe_load(handle)
    if not isinstance(values, dict):
        raise ConfigurationError("Configuration must be a YAML mapping.")
    if not isinstance(values.get("project_root"), str):
        raise ConfigurationError("project_root must be a path relative to the configuration file.")
    if not isinstance(values.get("task"), str):
        raise ConfigurationError("task must be a string.")
    root_path = Path(values["project_root"]).expanduser()
    root = (root_path if root_path.is_absolute() else source.parent / root_path).resolve()
    return RunConfig(source=source, project_root=root, values=values)


def preflight(config: RunConfig) -> list[str]:
    """Return missing files/fields. Passing does not validate calibration correctness."""
    problems: list[str] = []
    inputs = config.values.get("inputs", {})
    if not isinstance(inputs, Mapping):
        raise ConfigurationError("inputs must be a mapping of names to local paths.")
    required_inputs = config.values.get("required_inputs", [])
    required_fields = config.values.get("required_fields", [])
    if not isinstance(required_inputs, list) or not all(isinstance(x, str) for x in required_inputs):
        raise ConfigurationError("required_inputs must be a list of input names.")
    if not isinstance(required_fields, list) or not all(isinstance(x, str) for x in required_fields):
        raise ConfigurationError("required_fields must be a list of dotted field names.")
    for name in required_inputs:
        if not inputs.get(name):
            problems.append(f"inputs.{name}: not configured")
    for name, value in inputs.items():
        if value is None or value == "":
            continue
        if not isinstance(value, str):
            raise ConfigurationError(f"inputs.{name} must be a path string or null.")
        if not config.path(value).is_file():
            problems.append(f"inputs.{name}: file not found: {config.path(value)}")
    for field_name in required_fields:
        value = config.get(field_name)
        if value is None or (isinstance(value, str) and not value.strip()):
            problems.append(f"{field_name}: not configured")
    return problems
