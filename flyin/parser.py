"""Parser turning a map file into a :class:`~flyin.models.Network`."""

import re
from typing import Dict, List, Optional, Tuple

from flyin.errors import ParseError
from flyin.models import Connection, Network, Zone, ZoneType


class MapParser:
    """Line oriented parser for the Fly-in map format.

    The parser is strict: the first meaningful line must be
    ``nb_drones: <positive_integer>``, zone and connection lines must be
    well formed and any problem raises a :class:`ParseError` naming the
    line and the cause.
    """

    ZONE_PREFIXES: Tuple[str, ...] = ("start_hub", "end_hub", "hub")
    ZONE_KEYS: Tuple[str, ...] = ("zone", "color", "max_drones")
    CONNECTION_KEYS: Tuple[str, ...] = ("max_link_capacity",)

    _INT_RE = re.compile(r"[+-]?\d+")
    _POSITIVE_RE = re.compile(r"\+?\d+")
    _NAME_RE = re.compile(r"[^\s\-\[\]#]+")

    def __init__(self) -> None:
        """Create a parser with an empty state."""
        self._network: Optional[Network] = None
        self._start_line: int = 0
        self._end_line: int = 0

    def parse_file(self, path: str) -> Network:
        """Read and parse a map file.

        Args:
            path: Path of the map file.

        Returns:
            The parsed network.

        Raises:
            ParseError: If the file cannot be read or is invalid.
        """
        try:
            with open(path, "r", encoding="utf-8") as handle:
                content = handle.read()
        except OSError as exc:
            raise ParseError(0, f"cannot read '{path}': {exc.strerror}")
        except UnicodeDecodeError:
            raise ParseError(0, f"'{path}' is not a valid UTF-8 text file")
        return self.parse_text(content)

    def parse_text(self, content: str) -> Network:
        """Parse the textual content of a map.

        Args:
            content: Whole map file content.

        Returns:
            The parsed network.

        Raises:
            ParseError: If the content is invalid.
        """
        self._network = None
        self._start_line = 0
        self._end_line = 0
        for number, raw_line in enumerate(content.splitlines(), start=1):
            line = self._strip_comment(raw_line)
            if not line:
                continue
            self._parse_line(number, line)
        if self._network is None:
            raise ParseError(0, "empty map: missing 'nb_drones' line")
        if not self._start_line:
            raise ParseError(0, "missing 'start_hub' definition")
        if not self._end_line:
            raise ParseError(0, "missing 'end_hub' definition")
        return self._network

    @staticmethod
    def _strip_comment(raw_line: str) -> str:
        """Remove a ``#`` comment and surrounding whitespace."""
        index = raw_line.find("#")
        if index >= 0:
            raw_line = raw_line[:index]
        return raw_line.strip()

    def _parse_line(self, number: int, line: str) -> None:
        """Dispatch one meaningful line to the right handler."""
        if ":" not in line:
            raise ParseError(
                number, f"expected '<keyword>: ...', got '{line}'"
            )
        keyword, _, rest = line.partition(":")
        keyword = keyword.strip()
        rest = rest.strip()
        if self._network is None:
            if keyword != "nb_drones":
                raise ParseError(
                    number, "the first line must be 'nb_drones: <number>'"
                )
            self._network = Network(self._parse_drone_count(number, rest))
            return
        if keyword == "nb_drones":
            raise ParseError(number, "'nb_drones' is defined more than once")
        if keyword in self.ZONE_PREFIXES:
            self._parse_zone(number, keyword, rest)
        elif keyword == "connection":
            self._parse_connection(number, rest)
        else:
            raise ParseError(number, f"unknown keyword '{keyword}'")

    def _parse_drone_count(self, number: int, value: str) -> int:
        """Validate the ``nb_drones`` value."""
        if not self._POSITIVE_RE.fullmatch(value) or int(value) <= 0:
            raise ParseError(
                number,
                f"nb_drones must be a positive integer, got '{value}'",
            )
        return int(value)

    def _split_metadata(
        self, number: int, rest: str
    ) -> Tuple[str, Optional[str]]:
        """Split ``body [metadata]`` into its two parts."""
        if "[" not in rest:
            if "]" in rest:
                raise ParseError(number, "unexpected ']' without '['")
            return rest, None
        start = rest.index("[")
        if rest.count("[") != 1 or rest.count("]") != 1:
            raise ParseError(number, "metadata must be a single [...] block")
        end = rest.index("]")
        if end < start:
            raise ParseError(number, "malformed metadata brackets")
        if rest[end + 1:].strip():
            raise ParseError(
                number, "unexpected text after the metadata block"
            )
        return rest[:start].strip(), rest[start + 1:end]

    def _parse_metadata(
        self, number: int, block: Optional[str], allowed: Tuple[str, ...]
    ) -> Dict[str, str]:
        """Parse ``key=value`` pairs of a metadata block."""
        result: Dict[str, str] = {}
        if block is None:
            return result
        tokens = block.split()
        if not tokens:
            raise ParseError(number, "empty metadata block '[]'")
        for token in tokens:
            key, sep, value = token.partition("=")
            if not sep or not key or not value:
                raise ParseError(
                    number, f"invalid metadata '{token}' (expected key=value)"
                )
            if key not in allowed:
                raise ParseError(
                    number,
                    f"unknown metadata key '{key}' "
                    f"(allowed: {', '.join(allowed)})",
                )
            if key in result:
                raise ParseError(number, f"duplicate metadata key '{key}'")
            result[key] = value
        return result

    def _parse_positive(self, number: int, key: str, value: str) -> int:
        """Parse a strictly positive integer metadata value."""
        if not self._POSITIVE_RE.fullmatch(value) or int(value) <= 0:
            raise ParseError(
                number, f"{key} must be a positive integer, got '{value}'"
            )
        return int(value)

    def _check_name(self, number: int, name: str) -> None:
        """Validate a zone name."""
        if not self._NAME_RE.fullmatch(name):
            raise ParseError(
                number,
                f"invalid zone name '{name}' "
                "(dashes, spaces and brackets are forbidden)",
            )

    def _parse_zone(self, number: int, keyword: str, rest: str) -> None:
        """Parse a ``start_hub``/``end_hub``/``hub`` line."""
        assert self._network is not None
        body, block = self._split_metadata(number, rest)
        parts: List[str] = body.split()
        if len(parts) != 3:
            raise ParseError(
                number, f"expected '{keyword}: <name> <x> <y> [metadata]'"
            )
        name, raw_x, raw_y = parts
        self._check_name(number, name)
        if name in self._network.zones:
            raise ParseError(number, f"zone '{name}' is defined twice")
        for raw in (raw_x, raw_y):
            if not self._INT_RE.fullmatch(raw):
                raise ParseError(
                    number, f"coordinate '{raw}' is not an integer"
                )
        meta = self._parse_metadata(number, block, self.ZONE_KEYS)
        zone_type = ZoneType.NORMAL
        if "zone" in meta:
            try:
                zone_type = ZoneType(meta["zone"])
            except ValueError:
                raise ParseError(
                    number,
                    f"invalid zone type '{meta['zone']}' "
                    "(expected normal, blocked, restricted or priority)",
                )
        max_drones = 1
        if "max_drones" in meta:
            max_drones = self._parse_positive(
                number, "max_drones", meta["max_drones"]
            )
        zone = Zone(
            name=name,
            x=int(raw_x),
            y=int(raw_y),
            zone_type=zone_type,
            color=meta.get("color"),
            max_drones=max_drones,
            is_start=keyword == "start_hub",
            is_end=keyword == "end_hub",
        )
        if zone.is_start:
            if self._start_line:
                raise ParseError(
                    number,
                    "duplicate start_hub "
                    f"(already defined line {self._start_line})",
                )
            self._start_line = number
        if zone.is_end:
            if self._end_line:
                raise ParseError(
                    number,
                    "duplicate end_hub "
                    f"(already defined line {self._end_line})",
                )
            self._end_line = number
        self._network.add_zone(zone)

    def _parse_connection(self, number: int, rest: str) -> None:
        """Parse a ``connection`` line."""
        assert self._network is not None
        body, block = self._split_metadata(number, rest)
        if not body or len(body.split()) != 1 or body.count("-") != 1:
            raise ParseError(
                number, "expected 'connection: <zone1>-<zone2> [metadata]'"
            )
        zone_a, zone_b = body.split("-")
        for name in (zone_a, zone_b):
            if not name:
                raise ParseError(number, "connection has an empty zone name")
            if name not in self._network.zones:
                raise ParseError(
                    number, f"connection uses undefined zone '{name}'"
                )
        if zone_a == zone_b:
            raise ParseError(
                number, f"zone '{zone_a}' cannot be connected to itself"
            )
        if self._network.connection_between(zone_a, zone_b) is not None:
            raise ParseError(
                number, f"duplicate connection between {zone_a} and {zone_b}"
            )
        meta = self._parse_metadata(number, block, self.CONNECTION_KEYS)
        capacity = 1
        if "max_link_capacity" in meta:
            capacity = self._parse_positive(
                number, "max_link_capacity", meta["max_link_capacity"]
            )
        self._network.add_connection(Connection(zone_a, zone_b, capacity))
