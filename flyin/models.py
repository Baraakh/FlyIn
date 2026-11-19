"""Domain model: zones, connections and the zone network graph."""

from dataclasses import dataclass, field
from enum import Enum
from typing import Dict, Iterator, List, Optional, Tuple


class ZoneType(Enum):
    """Kind of a zone, which decides the cost of entering it."""

    NORMAL = "normal"
    BLOCKED = "blocked"
    RESTRICTED = "restricted"
    PRIORITY = "priority"

    @property
    def move_cost(self) -> int:
        """Number of turns needed to enter a zone of this type.

        Returns:
            1 for normal and priority zones, 2 for restricted zones.
            Blocked zones cannot be entered; their cost is irrelevant and
            reported as 0.
        """
        if self is ZoneType.RESTRICTED:
            return 2
        if self is ZoneType.BLOCKED:
            return 0
        return 1

    @property
    def is_accessible(self) -> bool:
        """Whether drones are allowed to enter a zone of this type."""
        return self is not ZoneType.BLOCKED


@dataclass
class Zone:
    """A node of the network.

    Attributes:
        name: Unique zone name (no dashes, no spaces).
        x: Integer x coordinate (used for display only).
        y: Integer y coordinate (used for display only).
        zone_type: Movement category of the zone.
        color: Optional display color.
        max_drones: Maximum simultaneous drones (ignored for start/end).
        is_start: True for the unique start hub.
        is_end: True for the unique end hub.
    """

    name: str
    x: int
    y: int
    zone_type: ZoneType = ZoneType.NORMAL
    color: Optional[str] = None
    max_drones: int = 1
    is_start: bool = False
    is_end: bool = False

    @property
    def unlimited(self) -> bool:
        """True when the zone has no capacity limit (start or end hub)."""
        return self.is_start or self.is_end

    @property
    def move_cost(self) -> int:
        """Turns needed to enter this zone."""
        return self.zone_type.move_cost

    def has_room(self, occupants: int) -> bool:
        """Tell whether one more drone fits next to ``occupants`` others.

        Args:
            occupants: Number of drones already planned in the zone.

        Returns:
            True when an additional drone respects the capacity.
        """
        return self.unlimited or occupants < self.max_drones


@dataclass
class Connection:
    """A bidirectional edge between two zones.

    Attributes:
        zone_a: Name of the first zone, as written in the map file.
        zone_b: Name of the second zone, as written in the map file.
        max_link_capacity: Maximum drones crossing it during one turn.
    """

    zone_a: str
    zone_b: str
    max_link_capacity: int = 1

    @property
    def name(self) -> str:
        """Connection name as written in the map (``a-b``)."""
        return f"{self.zone_a}-{self.zone_b}"

    @property
    def key(self) -> Tuple[str, str]:
        """Order independent identifier of the connection."""
        if self.zone_a <= self.zone_b:
            return (self.zone_a, self.zone_b)
        return (self.zone_b, self.zone_a)

    def other(self, zone_name: str) -> str:
        """Return the zone at the opposite end of the connection.

        Args:
            zone_name: One of the two endpoints.

        Returns:
            The other endpoint.

        Raises:
            ValueError: If ``zone_name`` is not an endpoint.
        """
        if zone_name == self.zone_a:
            return self.zone_b
        if zone_name == self.zone_b:
            return self.zone_a
        raise ValueError(f"{zone_name} is not an endpoint of {self.name}")


@dataclass
class Network:
    """The whole map: drones count, zones and connections.

    Attributes:
        nb_drones: Number of drones to deliver.
        zones: Zones indexed by name, in definition order.
        connections: Connections indexed by their order-free key.
    """

    nb_drones: int
    zones: Dict[str, Zone] = field(default_factory=dict)
    connections: Dict[Tuple[str, str], Connection] = field(
        default_factory=dict
    )
    _adjacency: Dict[str, List[Connection]] = field(
        default_factory=dict, repr=False
    )

    def add_zone(self, zone: Zone) -> None:
        """Register a zone.

        Args:
            zone: Zone to add (its name must be unused).
        """
        self.zones[zone.name] = zone
        self._adjacency.setdefault(zone.name, [])

    def add_connection(self, connection: Connection) -> None:
        """Register a connection between two existing zones.

        Args:
            connection: Connection to add.
        """
        self.connections[connection.key] = connection
        self._adjacency[connection.zone_a].append(connection)
        self._adjacency[connection.zone_b].append(connection)

    @property
    def start(self) -> Zone:
        """The unique start hub."""
        for zone in self.zones.values():
            if zone.is_start:
                return zone
        raise LookupError("network has no start hub")

    @property
    def end(self) -> Zone:
        """The unique end hub."""
        for zone in self.zones.values():
            if zone.is_end:
                return zone
        raise LookupError("network has no end hub")

    def connections_of(self, zone_name: str) -> List[Connection]:
        """List the connections touching a zone.

        Args:
            zone_name: Name of the zone.

        Returns:
            Connections having ``zone_name`` as an endpoint.
        """
        return self._adjacency.get(zone_name, [])

    def neighbors(self, zone_name: str) -> Iterator[Tuple[Zone, Connection]]:
        """Iterate over accessible neighbours of a zone.

        Args:
            zone_name: Name of the zone.

        Yields:
            Pairs of (neighbour zone, connection used to reach it). Blocked
            zones are skipped since they can never be entered.
        """
        for connection in self.connections_of(zone_name):
            other = self.zones[connection.other(zone_name)]
            if other.zone_type.is_accessible:
                yield other, connection

    def connection_between(
        self, zone_a: str, zone_b: str
    ) -> Optional[Connection]:
        """Find the connection linking two zones.

        Args:
            zone_a: First zone name.
            zone_b: Second zone name.

        Returns:
            The connection, or None when the zones are not adjacent.
        """
        key = (zone_a, zone_b) if zone_a <= zone_b else (zone_b, zone_a)
        return self.connections.get(key)
