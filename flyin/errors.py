"""Exception hierarchy used across the Fly-in project."""


class FlyInError(Exception):
    """Base class for every error raised by the Fly-in project."""


class ParseError(FlyInError):
    """Raised when a map file does not respect the expected syntax.

    Attributes:
        line_number: 1-based line number where the problem was found
            (0 when the error is not tied to a specific line).
        reason: Human readable description of the problem.
    """

    def __init__(self, line_number: int, reason: str) -> None:
        """Build the error.

        Args:
            line_number: 1-based line of the faulty input (0 if global).
            reason: Description of the problem.
        """
        self.line_number: int = line_number
        self.reason: str = reason
        if line_number > 0:
            message = f"line {line_number}: {reason}"
        else:
            message = reason
        super().__init__(message)


class UnsolvableMapError(FlyInError):
    """Raised when no valid route exists from the start to the end zone."""


class SimulationError(FlyInError):
    """Raised when a schedule violates a movement or capacity rule."""
