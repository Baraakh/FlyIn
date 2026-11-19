"""Fleet scheduling: plan every drone and keep the best strategy."""

import math
import time
from dataclasses import dataclass
from typing import Dict, List, Optional, Sequence, Tuple

from flyin.improver import NeighborhoodImprover
from flyin.models import Network, ZoneType
from flyin.pathfinding import (
    DistanceMap,
    FlightPlan,
    Move,
    PlannerConfig,
    SpaceTimePlanner,
)
from flyin.reservations import ReservationTable


@dataclass
class Schedule:
    """Result of the scheduling: one flight plan per drone.

    Attributes:
        network: The network the schedule was built for.
        plans: Flight plans ordered by drone id.
        strategy: Name of the strategy that produced it.
    """

    network: Network
    plans: List[FlightPlan]
    strategy: str

    @property
    def turn_count(self) -> int:
        """Number of simulation turns (output lines)."""
        return max((plan.arrival_turn for plan in self.plans), default=0)

    @property
    def total_moves(self) -> int:
        """Total number of movements over all drones."""
        return sum(len(plan.moves) for plan in self.plans)

    def quality(self) -> Tuple[int, int, int]:
        """Sort key: fewer turns, then earlier arrivals, then fewer moves."""
        arrivals = sum(plan.arrival_turn for plan in self.plans)
        return (self.turn_count, arrivals, self.total_moves)

    def moves_by_turn(self) -> List[List[Tuple[int, Move]]]:
        """Group moves per turn.

        Returns:
            A list whose index ``t - 1`` holds the ``(drone_id, move)``
            pairs of turn ``t``, ordered by drone id.
        """
        turns: List[List[Tuple[int, Move]]] = [
            [] for _ in range(self.turn_count)
        ]
        for plan in self.plans:
            for move in plan.moves:
                turns[move.turn - 1].append((plan.drone_id, move))
        for entries in turns:
            entries.sort(key=lambda item: item[0])
        return turns

    def output_lines(self) -> List[str]:
        """Render the schedule in the mandatory output format."""
        lines: List[str] = []
        for entries in self.moves_by_turn():
            tokens = [
                f"D{drone_id}-{self.token_target(move)}"
                for drone_id, move in entries
            ]
            lines.append(" ".join(tokens))
        return lines

    def relabelled(self) -> "Schedule":
        """Renumber drones so that D1 arrives first, D2 second, etc.

        Drones are interchangeable, so this only makes the output easier
        to read.

        Returns:
            An equivalent schedule with renumbered drones.
        """
        ordered = sorted(
            self.plans,
            key=lambda plan: (
                plan.arrival_turn,
                plan.moves[0].turn if plan.moves else 0,
                plan.drone_id,
            ),
        )
        plans = [
            FlightPlan(index, list(plan.moves))
            for index, plan in enumerate(ordered, start=1)
        ]
        return Schedule(self.network, plans, self.strategy)

    @staticmethod
    def token_target(move: Move) -> str:
        """Target written after ``D<ID>-`` for a move."""
        if move.in_transit:
            return move.connection.name
        return move.destination


class FleetScheduler:
    """Plans the whole fleet with several strategies and keeps the best.

    Each strategy runs prioritized cooperative A*: drones are planned one
    after the other, each taking the earliest-arrival route that respects
    the reservations of the drones planned before it. Strategies differ
    only in how ties between equally fast routes are broken, which changes
    how capacity is left to the following drones. Different topologies
    favour different strategies, so all are tried. The best schedule is
    then repaired by a Large Neighbourhood Search until the time budget is
    spent or a proven lower bound is reached.
    """

    DEFAULT_STRATEGIES: Tuple[PlannerConfig, ...] = (
        PlannerConfig("late-departure", 2, 1, True, False),
        PlannerConfig("late-departure-rev", 2, 1, True, True),
        PlannerConfig("min-wait", 3, 1, False, False),
        PlannerConfig("min-wait-rev", 3, 1, False, True),
        PlannerConfig("priority-first", 1, 3, True, False),
        PlannerConfig("priority-first-rev", 1, 3, True, True),
        PlannerConfig("plain", 0, 0, False, False),
        PlannerConfig("plain-rev", 0, 0, False, True),
    )

    def __init__(
        self,
        network: Network,
        strategies: Optional[Sequence[PlannerConfig]] = None,
        time_budget: float = 1.5,
        max_iterations: int = 600,
    ) -> None:
        """Create the scheduler.

        Args:
            network: The network to schedule.
            strategies: Strategies to try (defaults to all built-in ones).
            time_budget: Soft limit in seconds for the whole search. The
                first strategy always runs; other strategies and the LNS
                stage are skipped once the budget is spent (the LNS stage
                always gets at least a quarter of the budget).
            max_iterations: Maximum LNS iterations (0 disables it).
        """
        self._network: Network = network
        self._distances: DistanceMap = DistanceMap(network)
        if strategies is None:
            strategies = self.DEFAULT_STRATEGIES
        self._strategies: Tuple[PlannerConfig, ...] = tuple(strategies)
        self._time_budget: float = time_budget
        self._max_iterations: int = max_iterations
        self.results: Dict[str, int] = {}

    @property
    def distances(self) -> DistanceMap:
        """Static distances to the end hub."""
        return self._distances

    def run_strategy(self, config: PlannerConfig) -> Schedule:
        """Plan every drone with a single strategy.

        Args:
            config: Strategy to apply.

        Returns:
            The resulting schedule.
        """
        table = ReservationTable(self._network)
        planner = SpaceTimePlanner(self._network, self._distances, config)
        plans = [
            planner.plan(drone_id, table)
            for drone_id in range(1, self._network.nb_drones + 1)
        ]
        return Schedule(self._network, plans, config.name)

    def _hub_rate(self, hub_name: str) -> int:
        """Maximum drones that can leave/enter a hub during one turn.

        Each drone crossing a hub connection uses one slot of the link and
        stands, before (end hub) or after (start hub), in the neighbour
        zone, so the rate is bounded by ``min(link, neighbour capacity)``.
        Restricted neighbours of the start hub are only limited by the
        link (the drone is in flight after the turn).
        """
        rate = 0
        hub = self._network.zones[hub_name]
        for zone, connection in self._network.neighbors(hub_name):
            if not self._distances.reachable(zone.name):
                continue
            limit = connection.max_link_capacity
            restricted_after_start = (
                hub.is_start and zone.zone_type is ZoneType.RESTRICTED
            )
            if not zone.unlimited and not restricted_after_start:
                limit = min(limit, zone.max_drones)
            rate += limit
        return max(rate, 1)

    def lower_bound(self) -> int:
        """Proven lower bound on the number of turns.

        Combines three arguments: a single drone needs ``d`` turns (the
        shortest travel time); drones leave the start hub at a bounded
        rate, and the last one to leave still needs ``d - 1`` more turns;
        drones enter the end hub at a bounded rate from turn ``d`` on.

        Returns:
            A number of turns no valid schedule can beat.
        """
        distance = self._distances.get(self._network.start.name)
        if distance is None:
            return 0
        drones = self._network.nb_drones
        start_rate = self._hub_rate(self._network.start.name)
        end_rate = self._hub_rate(self._network.end.name)
        departures = math.ceil(drones / start_rate)
        arrivals = math.ceil(drones / end_rate)
        return max(distance, departures + distance - 1,
                   arrivals + distance - 1)

    def solve(self) -> Schedule:
        """Plan the fleet and return the best schedule found.

        Returns:
            The schedule with the fewest turns.

        Raises:
            UnsolvableMapError: If the end hub is unreachable.
        """
        began = time.perf_counter()
        bound = self.lower_bound()
        best: Optional[Schedule] = None
        for config in self._strategies:
            spent = time.perf_counter() - began
            if best is not None and spent > self._time_budget * 0.75:
                break
            schedule = self.run_strategy(config)
            self.results[config.name] = schedule.turn_count
            if best is None or schedule.quality() < best.quality():
                best = schedule
            if best.turn_count <= bound:
                break
        assert best is not None
        if best.turn_count > bound and self._max_iterations > 0:
            improver = NeighborhoodImprover(self._network, self._distances)
            remaining = max(
                self._time_budget * 0.25,
                self._time_budget - (time.perf_counter() - began),
            )
            plans = improver.improve(
                best.plans, bound, remaining, self._max_iterations
            )
            if improver.quality(plans) < best.quality():
                best = Schedule(
                    self._network, plans, f"{best.strategy}+lns"
                )
            self.results["lns"] = best.turn_count
        return best.relabelled()
