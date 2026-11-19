"""Large Neighbourhood Search (LNS) repair of a fleet schedule."""

import random
import time
from typing import List, Sequence, Set

from flyin.models import Network
from flyin.pathfinding import (
    DistanceMap,
    FlightPlan,
    PlannerConfig,
    SpaceTimePlanner,
)
from flyin.reservations import ReservationTable


class NeighborhoodImprover:
    """Improve a schedule by repeatedly re-planning a few drones.

    Prioritised planning is greedy: an early drone may grab a zone that a
    later drone needed much more. Each LNS iteration removes a small
    "neighbourhood" of plans (always including drones arriving last, as
    they define the turn count), keeps every other reservation, and
    re-plans the removed drones in a random order with randomised
    tie-breaking. The new schedule is kept when it is not worse, which
    lets the search drift across equally good solutions.
    """

    def __init__(
        self,
        network: Network,
        distances: DistanceMap,
        seed: int = 0,
    ) -> None:
        """Create the improver.

        Args:
            network: The network.
            distances: Precomputed heuristic distances.
            seed: Seed of the random generator (results are reproducible).
        """
        self._network: Network = network
        self._distances: DistanceMap = distances
        self._rng: random.Random = random.Random(seed)
        self.iterations: int = 0
        self.improvements: int = 0

    @staticmethod
    def quality(plans: Sequence[FlightPlan]) -> tuple[int, int, int]:
        """Sort key of a set of plans (turns, total arrival, moves)."""
        arrivals = [plan.arrival_turn for plan in plans]
        moves = sum(len(plan.moves) for plan in plans)
        return (max(arrivals, default=0), sum(arrivals), moves)

    def _random_config(self, index: int) -> PlannerConfig:
        """Randomised tie-breaking preferences for one iteration."""
        rng = self._rng
        return PlannerConfig(
            f"lns-{index}",
            rng.randint(0, 3),
            rng.randint(0, 3),
            rng.random() < 0.6,
            False,
            rng.randrange(1 << 30),
        )

    def _pick_neighbourhood(self, plans: Sequence[FlightPlan]) -> Set[int]:
        """Choose the indexes of the plans to remove."""
        rng = self._rng
        count = len(plans)
        size = rng.randint(2, min(count, 8))
        makespan = max(plan.arrival_turn for plan in plans)
        late = [
            index for index, plan in enumerate(plans)
            if plan.arrival_turn >= makespan - rng.randint(0, 1)
        ]
        rng.shuffle(late)
        chosen: Set[int] = set(late[: max(1, size // 2)])
        others = [index for index in range(count) if index not in chosen]
        rng.shuffle(others)
        for index in others[: size - len(chosen)]:
            chosen.add(index)
        return chosen

    def improve(
        self,
        plans: List[FlightPlan],
        lower_bound: int,
        time_budget: float,
        max_iterations: int,
    ) -> List[FlightPlan]:
        """Run the search.

        Args:
            plans: Initial valid plans (not modified).
            lower_bound: Turn count below which no schedule exists; the
                search stops as soon as it is reached.
            time_budget: Maximum seconds spent.
            max_iterations: Maximum number of iterations.

        Returns:
            The best plans found (at least as good as ``plans``).
        """
        if len(plans) < 2:
            return plans
        began = time.perf_counter()
        current = list(plans)
        current_quality = self.quality(current)
        for index in range(max_iterations):
            if current_quality[0] <= lower_bound:
                break
            if time.perf_counter() - began > time_budget:
                break
            self.iterations += 1
            removed = self._pick_neighbourhood(current)
            table = ReservationTable(self._network)
            planner = SpaceTimePlanner(
                self._network, self._distances, self._random_config(index)
            )
            for position, plan in enumerate(current):
                if position not in removed:
                    planner.reserve(plan, table)
            order = list(removed)
            self._rng.shuffle(order)
            candidate = list(current)
            for position in order:
                drone_id = current[position].drone_id
                candidate[position] = planner.plan(drone_id, table)
            candidate_quality = self.quality(candidate)
            if candidate_quality <= current_quality:
                if candidate_quality < current_quality:
                    self.improvements += 1
                current = candidate
                current_quality = candidate_quality
        return current
