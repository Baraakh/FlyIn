"""Tests of the independent rule checker (Simulation)."""

from typing import List

import pytest

from flyin.errors import SimulationError
from flyin.parser import MapParser
from flyin.simulation import Simulation

MAP = """
nb_drones: 2
start_hub: s 0 0
hub: a 1 0
hub: big 1 1 [max_drones=2]
hub: r 2 0 [zone=restricted]
hub: wall 2 1 [zone=blocked]
end_hub: e 3 0
connection: s-a [max_link_capacity=2]
connection: s-big [max_link_capacity=2]
connection: a-r
connection: big-wall
connection: big-e [max_link_capacity=2]
connection: r-e
connection: s-r
"""


def run(lines: List[str]) -> None:
    """Replay lines on the test map."""
    Simulation(MapParser().parse_text(MAP)).run(lines)


def test_valid_schedule_is_accepted() -> None:
    """A schedule respecting all rules passes."""
    run(["D1-big D2-big", "D1-e D2-e"])


def test_subject_queue_example_is_accepted() -> None:
    """Two drones queueing on a capacity-1 restricted connection."""
    run(["D1-s-r", "D1-r D2-s-r", "D1-e D2-r", "D2-e"])


def test_single_file_column_frees_space_same_turn() -> None:
    """A space vacated this turn may be taken during that same turn."""
    run(["D1-a", "D1-a-r D2-a", "D1-r", "D1-e D2-a-r", "D2-r", "D2-e"])


def test_connection_name_in_either_order() -> None:
    """In-flight tokens may name the connection in both orders."""
    run(["D1-r-s", "D1-r", "D1-e D2-big", "D2-e"])


@pytest.mark.parametrize(
    "lines, fragment",
    [
        (["D1-a D2-a"], "zone a holds 2"),
        (["D1-a", "D2-a"], "zone a holds 2"),
        (["D1-s-a"], "only moves toward a restricted zone"),
        (["D1-e"], "not connected"),
        (["D1-r"], "single turn"),
        (["D1-big", "D1-wall"], "blocked"),
        (["D1-s-r", "D2-a"], "must land"),
        (["D1-s-r", "D1-a"], "flying to r"),
        (["D1-s-r D2-s-r"], "capacity 1"),
        (["D1-a D1-big"], "moves twice"),
        (["D3-a"], "unknown drone"),
        (["X1-a"], "malformed"),
        (["Done"], "malformed"),
        (["D1-nowhere"], "unknown zone"),
        (["D1-a-r"], "cannot use"),
        (["D1-big D2-big", "D1-e"], "undelivered"),
        (["D1-big D2-big", "D1-e D2-e", "D1-big"], "already delivered"),
    ],
)
def test_violations_are_rejected(lines: List[str], fragment: str) -> None:
    """Every kind of violation is detected."""
    with pytest.raises(SimulationError, match=fragment):
        run(lines)


def test_snapshots_track_positions() -> None:
    """Snapshots record occupants, in-flight drones and deliveries."""
    simulation = Simulation(MapParser().parse_text(MAP))
    snapshots = simulation.run(["D1-s-r D2-big", "D1-r D2-e", "D1-e"])
    assert snapshots[0].zone_occupancy == {"s": [1, 2]}
    assert snapshots[1].link_occupancy == {"s-r": [1]}
    assert snapshots[1].zone_occupancy == {"big": [2]}
    assert snapshots[2].delivered == 1
    assert snapshots[3].delivered == 2
