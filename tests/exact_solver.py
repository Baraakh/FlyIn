"""Exhaustive optimal solver used to grade the planner on small maps.

It runs a breadth-first search over the *joint* state of the fleet (the
multiset of drone positions), so the first time the empty state (every
drone delivered) is reached gives the true optimum. It is exponential and
only usable on tiny maps, which is exactly what the random tests need.
"""

import itertools
import random
from collections import Counter
from typing import Dict, List, Optional, Tuple

from flyin.models import Connection, Network, ZoneType
from flyin.parser import MapParser

# A position is ("z", zone) or ("t", zone_a, zone_b, target).
Position = Tuple[str, ...]
State = Tuple[Position, ...]


class ExactSolver:
    """Breadth-first search over joint fleet states."""

    def __init__(self, network: Network, max_states: int = 400_000) -> None:
        """Prepare the solver.

        Args:
            network: Map to solve.
            max_states: Safety limit on explored states.
        """
        self.network = network
        self.max_states = max_states

    def _options(self, position: Position) -> List[
        Tuple[Position, Optional[Connection]]
    ]:
        """Possible next positions of a single drone."""
        if position[0] == "t":
            return [(("z", position[3]), None)]
        name = position[1]
        result: List[Tuple[Position, Optional[Connection]]] = [
            (position, None)
        ]
        for zone, connection in self.network.neighbors(name):
            if zone.zone_type is ZoneType.RESTRICTED:
                key = connection.key
                result.append((("t", key[0], key[1], zone.name), connection))
            else:
                result.append((("z", zone.name), connection))
        return result

    def _valid(
        self, moves: Tuple[Tuple[Position, Optional[Connection]], ...]
    ) -> bool:
        """Check link and zone capacities of a joint move."""
        links: Counter[Tuple[str, str]] = Counter()
        zones: Counter[str] = Counter()
        for position, connection in moves:
            if connection is not None:
                links[connection.key] += 1
            if position[0] == "z":
                zones[position[1]] += 1
        for key, used in links.items():
            if used > self.network.connections[key].max_link_capacity:
                return False
        for name, count in zones.items():
            if not self.network.zones[name].has_room(count - 1):
                return False
        return True

    def solve(self) -> Optional[int]:
        """Return the optimal number of turns (None if unsolvable)."""
        start = ("z", self.network.start.name)
        end = self.network.end.name
        initial: State = tuple([start] * self.network.nb_drones)
        frontier: List[State] = [initial]
        seen: Dict[State, int] = {initial: 0}
        turn = 0
        while frontier:
            turn += 1
            following: List[State] = []
            for state in frontier:
                choices = [self._options(pos) for pos in state]
                for combo in itertools.product(*choices):
                    if not self._valid(combo):
                        continue
                    remaining = tuple(sorted(
                        pos for pos, _ in combo
                        if not (pos[0] == "z" and pos[1] == end)
                    ))
                    if not remaining:
                        return turn
                    if remaining in seen:
                        continue
                    seen[remaining] = turn
                    following.append(remaining)
                    if len(seen) > self.max_states:
                        raise RuntimeError("exact solver state limit")
            frontier = following
        return None


class RandomMapFactory:
    """Generate small random but connected maps."""

    def __init__(self, seed: int) -> None:
        """Create the generator with a fixed seed."""
        self.rng = random.Random(seed)

    def build(self) -> Tuple[str, Network]:
        """Return a map text and its parsed network."""
        rng = self.rng
        size = rng.randint(3, 6)
        names = ["s"] + [f"z{i}" for i in range(size)] + ["e"]
        lines = [f"nb_drones: {rng.randint(1, 4)}"]
        for index, name in enumerate(names):
            meta: List[str] = []
            if name not in ("s", "e"):
                kind = rng.choices(
                    ["normal", "restricted", "priority", "blocked"],
                    [5, 3, 2, 1],
                )[0]
                meta.append(f"zone={kind}")
                meta.append(f"max_drones={rng.randint(1, 2)}")
            elif name == "e" and rng.random() < 0.2:
                meta.append("zone=restricted")
            prefix = {"s": "start_hub", "e": "end_hub"}.get(name, "hub")
            block = f" [{' '.join(meta)}]" if meta else ""
            lines.append(f"{prefix}: {name} {index} 0{block}")
        edges = set()
        for index in range(1, len(names)):
            other = rng.randrange(0, index)
            edges.add((names[other], names[index]))
        for _ in range(rng.randint(0, size)):
            a, b = rng.sample(names, 2)
            if (a, b) not in edges and (b, a) not in edges:
                edges.add((a, b))
        for a, b in sorted(edges):
            cap = rng.choice([1, 1, 2])
            lines.append(f"connection: {a}-{b} [max_link_capacity={cap}]")
        text = "\n".join(lines) + "\n"
        return text, MapParser().parse_text(text)
