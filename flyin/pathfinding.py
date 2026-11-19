"""Graph algorithms: static distances and space-time A* search."""

import heapq
import random
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple

from flyin.errors import UnsolvableMapError
from flyin.models import Connection, Network, Zone, ZoneType
from flyin.reservations import ReservationTable


class DistanceMap:
    """Shortest travel time (in turns) from every zone to the end hub.

    Computed once with a reverse Dijkstra where entering a zone costs its
    ``move_cost`` (2 for restricted zones, 1 otherwise). It serves as an
    admissible and consistent A* heuristic, and as a reachability test.
    """

    def __init__(self, network: Network) -> None:
        """Compute the distances.

        Args:
            network: The network to analyse.
        """
        self._network: Network = network
        self._distance: Dict[str, int] = self._compute()

    def _compute(self) -> Dict[str, int]:
        """Run the reverse Dijkstra from the end hub."""
        end = self._network.end
        distance: Dict[str, int] = {end.name: 0}
        queue: List[Tuple[int, str]] = [(0, end.name)]
        while queue:
            current, name = heapq.heappop(queue)
            if current > distance.get(name, current + 1):
                continue
            cost = self._network.zones[name].move_cost
            for connection in self._network.connections_of(name):
                other = self._network.zones[connection.other(name)]
                if not (other.zone_type.is_accessible or other.is_start):
                    continue
                candidate = current + cost
                if candidate < distance.get(other.name, candidate + 1):
                    distance[other.name] = candidate
                    heapq.heappush(queue, (candidate, other.name))
        return distance

    def get(self, zone_name: str) -> Optional[int]:
        """Distance of a zone to the end hub, None when unreachable."""
        return self._distance.get(zone_name)

    def reachable(self, zone_name: str) -> bool:
        """Whether the end hub can be reached from ``zone_name``."""
        return zone_name in self._distance


class ArrivalSlots:
    """Turns on which one more drone can still enter the end hub.

    Entering the end hub on turn ``T`` requires a connection ``(u, end)``
    with a free crossing slot (on ``T``, or ``T - 1`` when the end hub is
    restricted) and room in ``u`` just before. ``earliest(T)`` returns
    the first such turn ``>= T``. Used inside the A* estimate, it turns a
    saturated exit into an honest prediction, which prunes the hopeless
    early departures that otherwise flood the search when many drones are
    queued. It never over-estimates, so plans stay earliest-arrival.
    """

    def __init__(self, network: Network, table: ReservationTable) -> None:
        """Snapshot the end hub entries for one search.

        Args:
            network: The network.
            table: Current reservations (must not change during use).
        """
        end = network.end
        self._cost: int = end.move_cost
        self._entries: List[Tuple[Connection, Zone]] = [
            (connection, zone) for zone, connection in
            network.neighbors(end.name)
        ]
        self._table: ReservationTable = table
        self._memo: Dict[int, int] = {}

    def _available(self, turn: int) -> bool:
        """Whether an arrival on ``turn`` is not excluded."""
        depart = turn - self._cost + 1
        stand = turn - self._cost
        for connection, zone in self._entries:
            if not self._table.link_free(connection, depart):
                continue
            if zone.unlimited or self._table.zone_free(zone, stand):
                return True
        return False

    def earliest(self, turn: int) -> int:
        """First turn ``>= turn`` on which an arrival is possible."""
        if turn in self._memo:
            return self._memo[turn]
        visited: List[int] = []
        current = turn
        limit = self._table.last_turn + self._cost + 1
        while current < limit and not self._available(current):
            if current in self._memo:
                current = self._memo[current]
                break
            visited.append(current)
            current += 1
        for item in visited:
            self._memo[item] = current
        self._memo[turn] = current
        return current


@dataclass(frozen=True)
class Move:
    """One movement of a drone during a turn.

    Attributes:
        turn: Turn (1-based output line) during which the move happens.
        destination: Zone reached (or targeted, while in transit).
        connection: Connection used by the move.
        in_transit: True when the drone ends the turn on the connection,
            on its way to a restricted zone.
    """

    turn: int
    destination: str
    connection: Connection
    in_transit: bool = False


@dataclass
class FlightPlan:
    """Complete itinerary of one drone.

    Attributes:
        drone_id: 1-based drone identifier.
        moves: Chronological list of moves.
    """

    drone_id: int
    moves: List[Move] = field(default_factory=list)

    @property
    def arrival_turn(self) -> int:
        """Turn on which the drone reaches the end hub."""
        return self.moves[-1].turn if self.moves else 0

    @property
    def zones_visited(self) -> List[str]:
        """Zones entered by the drone, in order."""
        return [move.destination for move in self.moves if not move.in_transit]


@dataclass(frozen=True)
class PlannerConfig:
    """Tunable tie-breaking preferences of the space-time search.

    The arrival turn is always minimised first; these weights only choose
    among routes reaching the end hub on the same turn.

    Attributes:
        name: Short label of the strategy.
        wait_penalty: Cost of waiting one turn outside the start hub
            (waiting in the start hub blocks nobody and is free).
        normal_penalty: Cost of entering a normal or restricted zone, so
            that priority zones are preferred.
        late_departure: Prefer leaving the start hub as late as possible.
        reverse_order: Explore neighbours in reverse definition order.
        seed: When set, neighbours are shuffled and equal-cost states are
            popped in a random (but reproducible) order, which explores
            different tie-breaks across restarts.
    """

    name: str = "default"
    wait_penalty: int = 2
    normal_penalty: int = 1
    late_departure: bool = True
    reverse_order: bool = False
    seed: Optional[int] = None


class SpaceTimePlanner:
    """Cooperative A* over the time-expanded graph.

    A search state is ``(zone, turn)``. From a state a drone may wait,
    move to a normal/priority neighbour (arriving next turn) or start a
    two-turn flight to a restricted neighbour. Every transition is checked
    against the :class:`ReservationTable`, so the returned plan never
    conflicts with drones planned earlier.
    """

    def __init__(
        self,
        network: Network,
        distances: DistanceMap,
        config: PlannerConfig,
    ) -> None:
        """Create the planner.

        Args:
            network: The network.
            distances: Precomputed heuristic distances.
            config: Tie-breaking preferences.
        """
        self._network: Network = network
        self._distances: DistanceMap = distances
        self._config: PlannerConfig = config
        self._neighbors: Dict[str, List[Tuple[str, Connection]]] = {}
        for name in network.zones:
            items = [
                (zone.name, conn)
                for zone, conn in network.neighbors(name)
                if distances.reachable(zone.name)
            ]
            if config.reverse_order:
                items.reverse()
            self._neighbors[name] = items
        self._rng: Optional[random.Random] = None
        if config.seed is not None:
            self._rng = random.Random(config.seed)
            for items in self._neighbors.values():
                self._rng.shuffle(items)

    def plan(self, drone_id: int, table: ReservationTable) -> FlightPlan:
        """Find the earliest-arrival plan of a drone and reserve it.

        Args:
            drone_id: Identifier of the drone.
            table: Reservations of previously planned drones (updated).

        Returns:
            The drone flight plan.

        Raises:
            UnsolvableMapError: If the end hub cannot be reached.
        """
        moves = self._search(table)
        plan = FlightPlan(drone_id, moves)
        self.reserve(plan, table)
        return plan

    def _search(self, table: ReservationTable) -> List[Move]:
        """A* search returning the move list of the best plan."""
        start = self._network.start.name
        end = self._network.end.name
        start_distance = self._distances.get(start)
        if start_distance is None:
            raise UnsolvableMapError(
                f"no path connects '{start}' to '{end}'"
            )
        horizon = table.last_turn + start_distance + 2
        slots = ArrivalSlots(self._network, table)
        Parent = Tuple[str, int, Optional[Connection]]
        parents: Dict[Tuple[str, int], Optional[Parent]] = {(start, 0): None}
        best: Dict[Tuple[str, int], int] = {(start, 0): 0}
        counter = 0.0
        heap: List[Tuple[int, int, float, str, int]] = [
            (start_distance, 0, counter, start, 0)
        ]
        while heap:
            _, penalty, _, name, turn = heapq.heappop(heap)
            if penalty > best.get((name, turn), penalty):
                continue
            if name == end:
                return self._rebuild(parents, (name, turn))
            if turn >= horizon:
                continue
            candidates = self._expand(name, turn, horizon, table)
            for target_name, arrival, step_cost, link in candidates:
                state = (target_name, arrival)
                new_penalty = penalty + step_cost
                if new_penalty >= best.get(state, new_penalty + 1):
                    continue
                best[state] = new_penalty
                parents[state] = (name, turn, link)
                estimate = self._distances.get(target_name)
                assert estimate is not None
                if estimate:
                    estimate = slots.earliest(arrival + estimate) - arrival
                counter = self._rng.random() if self._rng else counter + 1
                heapq.heappush(
                    heap,
                    (arrival + estimate, new_penalty, counter,
                     target_name, arrival),
                )
        raise UnsolvableMapError(
            f"no valid schedule reaches '{end}' (search exhausted)"
        )

    def _expand(
        self, name: str, turn: int, horizon: int, table: ReservationTable
    ) -> List[Tuple[str, int, int, Optional[Connection]]]:
        """List the transitions available from ``(name, turn)``.

        Args:
            name: Current zone.
            turn: Current turn.
            horizon: Search horizon, used by the late-departure bias.
            table: Reservations of the drones already planned.

        Returns:
            Tuples ``(zone, arrival_turn, penalty, connection)``; the
            connection is None for a wait.
        """
        zones = self._network.zones
        cfg = self._config
        zone = zones[name]
        result: List[Tuple[str, int, int, Optional[Connection]]] = []
        stay_cost = 0 if zone.is_start else cfg.wait_penalty
        if zone.is_start or table.zone_free(zone, turn + 1):
            result.append((name, turn + 1, stay_cost, None))
        for target_name, connection in self._neighbors[name]:
            if not table.link_free(connection, turn + 1):
                continue
            target = zones[target_name]
            arrival = turn + target.move_cost
            if not table.zone_free(target, arrival):
                continue
            step_cost = 0
            if not target.is_end and target.zone_type is not ZoneType.PRIORITY:
                step_cost = cfg.normal_penalty
            if zone.is_start and cfg.late_departure:
                step_cost += horizon - turn
            result.append((target_name, arrival, step_cost, connection))
        return result

    def _rebuild(
        self,
        parents: Dict[
            Tuple[str, int], Optional[Tuple[str, int, Optional[Connection]]]
        ],
        state: Tuple[str, int],
    ) -> List[Move]:
        """Walk the parent links back to the start to build the moves."""
        moves: List[Move] = []
        current: Optional[Tuple[str, int]] = state
        while current is not None:
            parent = parents[current]
            if parent is None:
                break
            prev_name, prev_turn, connection = parent
            name, turn = current
            if connection is not None:
                if turn - prev_turn == 2:
                    moves.append(Move(turn, name, connection))
                    moves.append(Move(prev_turn + 1, name, connection, True))
                else:
                    moves.append(Move(turn, name, connection))
            current = (prev_name, prev_turn)
        moves.reverse()
        return moves

    def reserve(self, plan: FlightPlan, table: ReservationTable) -> None:
        """Book every zone and link slot used by a plan."""
        start = self._network.start.name
        position = start
        turn = 0
        for move in plan.moves:
            if move.in_transit:
                for waiting in range(turn + 1, move.turn):
                    table.reserve_zone(position, waiting)
                table.reserve_link(move.connection, move.turn)
                position = ""
                turn = move.turn
                continue
            if position:
                for waiting in range(turn + 1, move.turn):
                    table.reserve_zone(position, waiting)
                table.reserve_link(move.connection, move.turn)
            table.reserve_zone(move.destination, move.turn)
            position = move.destination
            turn = move.turn
