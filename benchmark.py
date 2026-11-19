"""Benchmark every shipped map against the optimum given by the subject."""

import sys
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, List

from flyin.errors import FlyInError
from flyin.parser import MapParser
from flyin.scheduler import FleetScheduler
from flyin.simulation import Simulation


@dataclass
class BenchmarkResult:
    """Outcome of one map.

    Attributes:
        name: Map path relative to the maps directory.
        turns: Turns used by our schedule.
        optimum: Optimum published in the subject.
        seconds: Solving time.
        valid: Whether the independent rule checker accepted the output.
    """

    name: str
    turns: int
    optimum: int
    seconds: float
    valid: bool

    @property
    def ratio(self) -> float:
        """Turns divided by the optimum."""
        return self.turns / self.optimum


class Benchmark:
    """Runs the scheduler on the subject maps and prints a report."""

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

    def __init__(self, maps_dir: Path) -> None:
        """Create the benchmark.

        Args:
            maps_dir: Directory containing the subject maps.
        """
        self._maps_dir: Path = maps_dir

    def run_one(self, name: str) -> BenchmarkResult:
        """Solve and validate one map."""
        network = MapParser().parse_file(str(self._maps_dir / name))
        began = time.perf_counter()
        schedule = FleetScheduler(network).solve()
        seconds = time.perf_counter() - began
        valid = True
        try:
            Simulation(network).run(schedule.output_lines())
        except FlyInError:
            valid = False
        return BenchmarkResult(
            name, schedule.turn_count, self.OPTIMUM[name], seconds, valid
        )

    def run(self) -> bool:
        """Run every map and print the report.

        Returns:
            True when every mandatory map is valid and within 25%.
        """
        results: List[BenchmarkResult] = [
            self.run_one(name) for name in self.OPTIMUM
        ]
        print(f"{'map':42} {'turns':>5} {'opt':>4} {'ratio':>6} "
              f"{'time':>7}  status")
        success = True
        for result in results:
            mandatory = not result.name.startswith("challenger")
            ok = result.valid and result.ratio <= 1.25
            if result.ratio == 1 and result.valid:
                status = "OPTIMAL"
            elif ok:
                status = "within 25%"
            else:
                status = "FAIL"
            if mandatory and not ok:
                success = False
            print(f"{result.name:42} {result.turns:5} {result.optimum:4} "
                  f"{result.ratio:6.2f} {result.seconds:6.2f}s  {status}")
        print("all mandatory maps validated" if success else "FAILED")
        return success


if __name__ == "__main__":
    MAPS = Path(__file__).resolve().parent / "maps"
    sys.exit(0 if Benchmark(MAPS).run() else 1)
