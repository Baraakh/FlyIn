"""Scheduling tests: subject benchmarks, edge cases and optimality."""

import time
from pathlib import Path
from typing import Dict

import pytest

from flyin.errors import UnsolvableMapError
from flyin.parser import MapParser
from flyin.pathfinding import DistanceMap
from flyin.scheduler import FleetScheduler, Schedule
from flyin.simulation import Simulation
from tests.exact_solver import ExactSolver, RandomMapFactory

ROOT = Path(__file__).resolve().parent.parent
MAPS = ROOT / "maps"
FIXTURES = Path(__file__).parent / "fixtures"

#: Optimum number of turns published in the subject.
OPTIMUM: Dict[str, int] = {
    "easy/01_linear_path.txt": 4,
    "easy/02_simple_fork.txt": 4,
    "easy/03_basic_capacity.txt": 4,
    "medium/01_dead_end_trap.txt": 8,
    "medium/02_circular_loop.txt": 10,
    "medium/03_priority_puzzle.txt": 6,
    "hard/01_maze_nightmare.txt": 13,
    "hard/02_capacity_hell.txt": 16,
    "hard/03_ultimate_challenge.txt": 26,
    "challenger/01_the_impossible_dream.txt": 43,
}


def solve_and_check(path: Path) -> Schedule:
    """Solve a map and certify the output with the rule checker."""
    network = MapParser().parse_file(str(path))
    schedule = FleetScheduler(network).solve()
    Simulation(network).run(schedule.output_lines())
    return schedule


@pytest.mark.parametrize("name", sorted(OPTIMUM))
def test_subject_maps_are_valid_and_within_25_percent(name: str) -> None:
    """Every shipped map runs correctly and stays within 1.25 x optimum."""
    schedule = solve_and_check(MAPS / name)
    assert schedule.turn_count <= 1.25 * OPTIMUM[name]


@pytest.mark.parametrize("name", sorted(OPTIMUM))
def test_subject_maps_reach_optimum(name: str) -> None:
    """Bonus: the exact optimum is reached on every shipped map."""
    assert solve_and_check(MAPS / name).turn_count == OPTIMUM[name]


@pytest.mark.parametrize(
    "name", sorted(p.name for p in (FIXTURES / "valid").glob("*.txt"))
)
def test_custom_valid_maps(name: str) -> None:
    """Custom edge-case maps produce valid schedules."""
    solve_and_check(FIXTURES / "valid" / name)


def test_restricted_queue_matches_subject_example() -> None:
    """The planner reproduces the subject's restricted-queue timeline."""
    schedule = solve_and_check(FIXTURES / "valid/restricted_queue.txt")
    assert schedule.output_lines() == [
        "D1-origin-restrictedZone",
        "D1-restrictedZone D2-origin-restrictedZone",
        "D1-goal D2-restrictedZone",
        "D2-goal",
    ]


def test_direct_link_respects_link_capacity() -> None:
    """4 drones on a capacity-3 direct link need 2 turns."""
    schedule = solve_and_check(FIXTURES / "valid/direct.txt")
    assert schedule.output_lines() == ["D1-e D2-e D3-e", "D4-e"]


def test_priority_zone_is_preferred() -> None:
    """Among equally fast routes the priority zone is chosen."""
    schedule = solve_and_check(FIXTURES / "valid/priority_choice.txt")
    assert schedule.plans[0].zones_visited == ["fast", "e"]


def test_blocked_zone_is_never_entered() -> None:
    """Drones detour around blocked zones."""
    schedule = solve_and_check(FIXTURES / "valid/blocked_detour.txt")
    for plan in schedule.plans:
        assert "wall" not in plan.zones_visited
    assert schedule.turn_count == 5


def test_restricted_end_zone() -> None:
    """An end hub of restricted type costs 2 turns to enter."""
    schedule = solve_and_check(FIXTURES / "valid/restricted_end.txt")
    assert schedule.plans[0].arrival_turn == 3
    assert schedule.turn_count == 4


@pytest.mark.parametrize(
    "name", ["disconnected.txt", "blocked_only_route.txt"]
)
def test_unsolvable_maps_are_reported(name: str) -> None:
    """A disconnected graph raises UnsolvableMapError, never hangs."""
    network = MapParser().parse_file(str(FIXTURES / "invalid" / name))
    with pytest.raises(UnsolvableMapError):
        FleetScheduler(network).solve()


def test_many_drones_is_fast_and_optimal() -> None:
    """300 drones are scheduled quickly and saturate the flow bound."""
    began = time.perf_counter()
    schedule = solve_and_check(FIXTURES / "valid/many_drones.txt")
    elapsed = time.perf_counter() - began
    assert elapsed < 20
    # Only the s-a-c route reaches e on turn 3, for at most 2 drones
    # (s-a capacity); afterwards c-e delivers at most 4 per turn, so
    # 2 + 4 * 75 >= 300 gives the lower bound 3 + 75 = 78 turns.
    assert schedule.turn_count == 78


def test_distance_map() -> None:
    """Static distances account for restricted costs and blocked zones."""
    path = MAPS / "medium/03_priority_puzzle.txt"
    network = MapParser().parse_file(str(path))
    distances = DistanceMap(network)
    assert distances.get("goal") == 0
    assert distances.get("merge_point") == 1
    assert distances.get("start") == 4
    assert distances.get("slow_path1") == 3


def test_random_maps_against_exact_optimum() -> None:
    """On random small maps the planner is valid and near optimal.

    The exhaustive solver gives the true optimum; the planner must stay
    within the 25% tolerance required by the subject on every map.
    """
    factory = RandomMapFactory(seed=42)
    checked = 0
    optimal = 0
    for _ in range(150):
        text, network = factory.build()
        exact = ExactSolver(network).solve()
        scheduler = FleetScheduler(network)
        if exact is None:
            with pytest.raises(UnsolvableMapError):
                scheduler.solve()
            continue
        assert scheduler.lower_bound() <= exact, text
        schedule = scheduler.solve()
        Simulation(network).run(schedule.output_lines())
        assert schedule.turn_count >= exact, text
        assert schedule.turn_count <= 1.25 * exact, text
        checked += 1
        optimal += schedule.turn_count == exact
    assert checked >= 80
    assert optimal / checked >= 0.98


def test_lns_escapes_greedy_trap() -> None:
    """Pure greedy planning needs 7+ turns here; LNS repair finds 6."""
    path = FIXTURES / "valid/greedy_trap.txt"
    network = MapParser().parse_file(str(path))
    greedy = FleetScheduler(network, max_iterations=0).solve()
    assert greedy.turn_count > 6
    assert solve_and_check(path).turn_count == 6


@pytest.mark.parametrize("name", sorted(OPTIMUM))
def test_lower_bound_certifies_subject_maps(name: str) -> None:
    """The lower bound is valid, and tight except on the maze map.

    In the maze the bottleneck is internal (single-file maze_a2), which
    the hub-based bound does not see; LNS still reaches the optimum.
    """
    network = MapParser().parse_file(str(MAPS / name))
    bound = FleetScheduler(network).lower_bound()
    assert bound <= OPTIMUM[name]
    if "maze" not in name:
        assert bound == OPTIMUM[name]


def test_drones_are_numbered_by_arrival() -> None:
    """D1 arrives first, then D2... (drones are interchangeable)."""
    schedule = solve_and_check(MAPS / "hard/03_ultimate_challenge.txt")
    arrivals = [plan.arrival_turn for plan in schedule.plans]
    assert arrivals == sorted(arrivals)


def test_large_fleet_on_ultimate_map_is_fast() -> None:
    """500 drones: near-linear thanks to the arrival-slot estimate."""
    text = (MAPS / "hard/03_ultimate_challenge.txt").read_text()
    network = MapParser().parse_text(
        text.replace("nb_drones: 15", "nb_drones: 500")
    )
    scheduler = FleetScheduler(network)
    began = time.perf_counter()
    schedule = scheduler.solve()
    assert time.perf_counter() - began < 10
    Simulation(network).run(schedule.output_lines())
    assert schedule.turn_count == scheduler.lower_bound() == 511
