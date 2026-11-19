"""Space-time reservation table shared by all planned drones."""

from collections import defaultdict
from typing import DefaultDict, Tuple

from flyin.models import Connection, Network, Zone


class ReservationTable:
    """Book-keeping of zone and link usage over time.

    Conventions (turn ``t`` is the ``t``-th line of the output):

    * ``zone usage (z, t)`` is the number of drones standing in zone ``z``
      at the end of turn ``t``.
    * ``link usage (c, t)`` is the number of drones that *start* crossing
      connection ``c`` during turn ``t``. A drone flying toward a
      restricted zone starts at ``t`` and lands at ``t + 1``; landing frees
      the link, so another drone may start crossing at ``t + 1`` (this is
      exactly the queueing example of the subject).
    """

    def __init__(self, network: Network) -> None:
        """Create an empty table for a network.

        Args:
            network: The network whose capacities are enforced.
        """
        self._network: Network = network
        self._zones: DefaultDict[Tuple[str, int], int] = defaultdict(int)
        self._links: DefaultDict[Tuple[Tuple[str, str], int], int] = (
            defaultdict(int)
        )
        self.last_turn: int = 0

    def zone_count(self, zone_name: str, turn: int) -> int:
        """Drones standing in a zone at the end of a turn."""
        return self._zones.get((zone_name, turn), 0)

    def link_count(self, connection: Connection, turn: int) -> int:
        """Drones starting to cross a connection during a turn."""
        return self._links.get((connection.key, turn), 0)

    def zone_free(self, zone: Zone, turn: int) -> bool:
        """Whether one more drone may stand in ``zone`` after ``turn``."""
        return zone.has_room(self.zone_count(zone.name, turn))

    def link_free(self, connection: Connection, turn: int) -> bool:
        """Whether one more drone may start crossing during ``turn``."""
        return (
            self.link_count(connection, turn) < connection.max_link_capacity
        )

    def reserve_zone(self, zone_name: str, turn: int) -> None:
        """Book one place in a zone at the end of a turn."""
        self._zones[(zone_name, turn)] += 1
        self.last_turn = max(self.last_turn, turn)

    def reserve_link(self, connection: Connection, turn: int) -> None:
        """Book one crossing slot of a connection during a turn."""
        self._links[(connection.key, turn)] += 1
        self.last_turn = max(self.last_turn, turn + 1)
