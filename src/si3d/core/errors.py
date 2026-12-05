"""Errors distinguish bad inputs from deliberately unfinished algorithms."""


class SI3DError(Exception):
    """Base error for project-level failures."""


class DataValidationError(SI3DError, ValueError):
    """An input does not satisfy the documented data contract."""


class ConfigurationError(SI3DError, ValueError):
    """A configuration is missing a required value or has an invalid type."""


class PendingImplementationError(SI3DError, NotImplementedError):
    """A scaffold entry point exists but its algorithm is not implemented."""

    def __init__(self, component: str, milestone: str) -> None:
        super().__init__(
            f"{component} is a scaffold entry point, not an implemented algorithm. "
            f"Planned milestone: {milestone}. See docs/implementation_status.md."
        )
