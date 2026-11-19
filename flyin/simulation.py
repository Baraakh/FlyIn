"""Turn-by-turn simulation engine that replays and validates an output.

The engine is deliberately independent from the planner: it only reads
the textual output (``D<ID>-<zone>`` / ``D<ID>-<connection>`` tokens) and
re-applies every rule of the subject, so it can certify any schedule.
"""

from collections import Counter
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Sequence, Tuple

from flyin.errors import SimulationError
from flyin.models import Connection, Network, Zone, ZoneType


@dataclass
class DroneState:
    """Position of one drone during the replay.

    Attributes:
        drone_id: Identifier of the drone.
        zone: Zone the drone stands in (None while in transit).
        transit: Connection the drone is flying on, if any.
        transit_target: Restricted zone the drone is flying to.
        delivered: True once the drone reached the end hub.
    """

    drone_id: int
    zone: Optional[str]
    transit: Optional[Connection] = None
    transit_target: Optional[str] = None
    delivered: bool = False


@dataclass
class TurnSnapshot:
    """State of the network at the end of a turn (used for display).

    Attributes:
        turn: Turn number (0 for the initial state).
        zone_occupancy: Drone ids standing in each zone.
        link_occupancy: Drone ids flying on each connection.
        delivered: Number of drones delivered so far.
    """

    turn: int
    zone_occupancy: Dict[str, List[int]] = field(default_factory=dict)
    link_occupancy: Dict[str, List[int]] = field(default_factory=dict)
    delivered: int = 0


class Simulation:
    """Replays movement lines and enforces every movement rule."""

    def __init__(self, network: Network) -> None:
        """Create a simulation with every drone in the start hub.

        Args:
            network: The network to simulate.
        """
        self._network: Network = network
        start = network.start.name
        self.drones: Dict[int, DroneState] = {
            drone_id: DroneState(drone_id, start)
            for drone_id in range(1, network.nb_drones + 1)
        }
        self.turn: int = 0
        self.snapshots: List[TurnSnapshot] = [self._snapshot()]
        self._connections_by_name: Dict[str, Connection] = {}
        for connection in network.connections.values():
            self._connections_by_name[connection.name] = connection
            reverse = f"{connection.zone_b}-{connection.zone_a}"
            self._connections_by_name[reverse] = connection

    @property
    def finished(self) -> bool:
        """True once every drone has been delivered."""
        return all(drone.delivered for drone in self.drones.values())

    def run(self, lines: Sequence[str]) -> List[TurnSnapshot]:
        """Replay a whole output and check that it delivers every drone.

        Args:
            lines: One string per turn.

        Returns:
            Snapshots of the network after every turn (index 0 = start).

        Raises:
            SimulationError: On the first rule violation.
        """
        for line in lines:
            self.step(line)
        if not self.finished:
            missing = [
                f"D{d.drone_id}" for d in self.drones.values()
                if not d.delivered
            ]
            raise SimulationError(
                f"simulation ended with undelivered drones: "
                f"{' '.join(missing)}"
            )
        return self.snapshots

    def _parse_tokens(self, line: str) -> List[Tuple[int, str]]:
        """Split a turn line into ``(drone_id, target)`` pairs."""
        result: List[Tuple[int, str]] = []
        seen: set[int] = set()
        for token in line.split():
            head, sep, target = token.partition("-")
            if not sep or not head.startswith("D") or not target:
                raise self._error(f"malformed token '{token}'")
            try:
                drone_id = int(head[1:])
            except ValueError:
                raise self._error(f"malformed drone id in '{token}'")
            if drone_id not in self.drones:
                raise self._error(f"unknown drone D{drone_id}")
            if drone_id in seen:
                raise self._error(f"D{drone_id} moves twice in one turn")
            seen.add(drone_id)
            result.append((drone_id, target))
        return result

    def _error(self, message: str) -> SimulationError:
        """Build an error tagged with the current turn."""
        return SimulationError(f"turn {self.turn}: {message}")

    def step(self, line: str) -> TurnSnapshot:
        """Apply one turn.

        Args:
            line: The movement line of the turn.

        Returns:
            The snapshot after the turn.

        Raises:
            SimulationError: If a rule is violated.
        """
        self.turn += 1
        zones = self._network.zones
        moves = self._parse_tokens(line)
        moving = {drone_id for drone_id, _ in moves}
        for drone in self.drones.values():
            if drone.transit is not None and drone.drone_id not in moving:
                raise self._error(
                    f"D{drone.drone_id} must land in "
                    f"{drone.transit_target} this turn"
                )
        link_usage: Counter[Tuple[str, str]] = Counter()
        for drone_id, target in moves:
            drone = self.drones[drone_id]
            if drone.delivered:
                raise self._error(f"D{drone_id} was already delivered")
            if drone.transit is not None:
                if target != drone.transit_target:
                    raise self._error(
                        f"D{drone_id} is flying to {drone.transit_target} "
                        f"and cannot go to {target}"
                    )
                drone.zone = drone.transit_target
                drone.transit = None
                drone.transit_target = None
                continue
            assert drone.zone is not None
            if target in self._connections_by_name:
                connection = self._connections_by_name[target]
                if drone.zone not in (connection.zone_a, connection.zone_b):
                    raise self._error(
                        f"D{drone_id} in {drone.zone} cannot use {target}"
                    )
                destination = zones[connection.other(drone.zone)]
                if destination.zone_type is not ZoneType.RESTRICTED:
                    raise self._error(
                        f"D{drone_id}: only moves toward a restricted zone "
                        f"may stop on a connection ({target})"
                    )
                link_usage[connection.key] += 1
                drone.zone = None
                drone.transit = connection
                drone.transit_target = destination.name
                continue
            if target not in zones:
                raise self._error(f"D{drone_id}: unknown zone '{target}'")
            found = self._network.connection_between(drone.zone, target)
            if found is None:
                raise self._error(
                    f"D{drone_id}: {drone.zone} and {target} are not "
                    "connected"
                )
            destination = zones[target]
            self._check_enterable(drone_id, destination)
            link_usage[found.key] += 1
            drone.zone = destination.name
        self._check_capacities(link_usage)
        snapshot = self._snapshot()
        self.snapshots.append(snapshot)
        return snapshot

    def _check_enterable(self, drone_id: int, destination: Zone) -> None:
        """Validate a one-turn move into ``destination``."""
        if destination.zone_type is ZoneType.BLOCKED:
            raise self._error(
                f"D{drone_id} entered blocked zone {destination.name}"
            )
        if destination.zone_type is ZoneType.RESTRICTED:
            raise self._error(
                f"D{drone_id} entered restricted zone {destination.name} "
                "in a single turn"
            )

    def _check_capacities(self, link_usage: Counter[Tuple[str, str]]) -> None:
        """Check zone and link capacities at the end of the turn."""
        for key, used in link_usage.items():
            connection = self._network.connections[key]
            if used > connection.max_link_capacity:
                raise self._error(
                    f"connection {connection.name} used by {used} drones "
                    f"(capacity {connection.max_link_capacity})"
                )
        end = self._network.end.name
        occupancy: Counter[str] = Counter()
        for drone in self.drones.values():
            if drone.zone == end:
                drone.delivered = True
            if drone.zone is not None and not drone.delivered:
                occupancy[drone.zone] += 1
        for name, count in occupancy.items():
            zone = self._network.zones[name]
            if not zone.has_room(count - 1):
                raise self._error(
                    f"zone {name} holds {count} drones "
                    f"(capacity {zone.max_drones})"
                )

    def _snapshot(self) -> TurnSnapshot:
        """Capture the current state."""
        snapshot = TurnSnapshot(self.turn)
        for drone in self.drones.values():
            if drone.delivered:
                snapshot.delivered += 1
            elif drone.transit is not None:
                snapshot.link_occupancy.setdefault(
                    drone.transit.name, []
                ).append(drone.drone_id)
            elif drone.zone is not None:
                snapshot.zone_occupancy.setdefault(drone.zone, []).append(
                    drone.drone_id
                )
        return snapshot
