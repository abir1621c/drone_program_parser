"""Custom exceptions for the Drone Program Parser."""

from __future__ import annotations


class DroneParserError(Exception):
    """Base exception for all errors raised by the Drone Program Parser."""


class StackUnderflowError(DroneParserError):
    """Raised when attempting to pop or peek from an empty custom stack."""


class ParserSyntaxError(DroneParserError):
    """Raised when the input flight script contains invalid syntax."""

    def __init__(self, message: str, position: int | None = None) -> None:
        self.position = position
        formatted = (
            f"Syntax error at index {position}: {message}"
            if position is not None
            else f"Syntax error: {message}"
        )
        super().__init__(formatted)
