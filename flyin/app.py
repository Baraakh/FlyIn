"""Command line application wiring parser, scheduler and renderer."""

import argparse
import io
import os
import sys
import time
from typing import List, Optional, TextIO

from flyin.errors import FlyInError, ParseError, SimulationError
from flyin.errors import UnsolvableMapError
from flyin.parser import MapParser
from flyin.renderer import TerminalRenderer
from flyin.scheduler import FleetScheduler, Schedule
from flyin.simulation import Simulation, TurnSnapshot


class FlyInApp:
    """Entry point object of the ``fly_in`` program."""

    def __init__(
        self,
        stdout: Optional[TextIO] = None,
        stderr: Optional[TextIO] = None,
    ) -> None:
        """Create the application.

        Args:
            stdout: Stream for the simulation output (default sys.stdout).
            stderr: Stream for errors and statistics (default sys.stderr).
        """
        self._out: TextIO = stdout if stdout is not None else sys.stdout
        self._err: TextIO = stderr if stderr is not None else sys.stderr

    @staticmethod
    def build_argument_parser() -> argparse.ArgumentParser:
        """Describe the command line options."""
        parser = argparse.ArgumentParser(
            prog="fly_in",
            description="Route a fleet of drones from the start hub to the "
            "end hub in as few turns as possible.",
        )
        parser.add_argument("map", help="path of the map file")
        parser.add_argument(
            "-v", "--visual", action="store_true",
            help="show the network state after every turn",
        )
        parser.add_argument(
            "-d", "--delay", type=float, default=0.0,
            help="seconds to pause between turns in visual mode",
        )
        parser.add_argument(
            "--color", choices=("auto", "always", "never"), default="auto",
            help="colored output (default: auto, only on a terminal)",
        )
        parser.add_argument(
            "-s", "--stats", action="store_true",
            help="print the turn count and per-strategy results to stderr",
        )
        return parser

    def _use_color(self, mode: str) -> bool:
        """Decide whether ANSI colors are emitted."""
        if mode == "always":
            return True
        if mode == "never":
            return False
        isatty = getattr(self._out, "isatty", None)
        return bool(isatty and isatty())

    def run(self, argv: Optional[List[str]] = None) -> int:
        """Run the program.

        Args:
            argv: Command line arguments (default: ``sys.argv[1:]``).

        Returns:
            Process exit status (0 on success).
        """
        options = self.build_argument_parser().parse_args(argv)
        try:
            return self._execute(options)
        except ParseError as exc:
            self._err.write(f"Parse error: {exc}\n")
        except UnsolvableMapError as exc:
            self._err.write(f"Unsolvable map: {exc}\n")
        except SimulationError as exc:
            self._err.write(f"Internal schedule error: {exc}\n")
        except FlyInError as exc:
            self._err.write(f"Error: {exc}\n")
        except KeyboardInterrupt:
            self._err.write("Interrupted\n")
            return 130
        except BrokenPipeError:
            self._silence_closed_output()
        return 1

    def _silence_closed_output(self) -> None:
        """Stop writing to an output whose reader went away.

        When the output is piped into a program that exits early (e.g.
        ``| head``), further writes raise ``BrokenPipeError``. The stream
        is pointed at ``/dev/null`` so that the final flush done by Python
        at exit does not print a second error.
        """
        try:
            devnull = os.open(os.devnull, os.O_WRONLY)
            os.dup2(devnull, self._out.fileno())
        except (OSError, ValueError, io.UnsupportedOperation):
            pass

    def _execute(self, options: argparse.Namespace) -> int:
        """Parse, solve, validate and print."""
        network = MapParser().parse_file(options.map)
        scheduler = FleetScheduler(network)
        schedule = scheduler.solve()
        simulation = Simulation(network)
        snapshots = simulation.run(schedule.output_lines())
        renderer = TerminalRenderer(network, self._use_color(options.color))
        if options.visual:
            self._print_visual(renderer, schedule, snapshots, options.delay)
        else:
            for entries in schedule.moves_by_turn():
                self._out.write(renderer.movement_line(entries) + "\n")
        if options.stats:
            results = ", ".join(
                f"{name}={turns}" for name, turns in scheduler.results.items()
            )
            self._err.write(
                f"turns: {schedule.turn_count} "
                f"(strategy {schedule.strategy}; tried: {results})\n"
            )
        return 0

    def _print_visual(
        self,
        renderer: TerminalRenderer,
        schedule: Schedule,
        snapshots: List[TurnSnapshot],
        delay: float,
    ) -> None:
        """Print the legend then every turn with the network state."""
        write = self._out.write
        write(renderer.legend() + "\n\n")
        write(renderer.turn_header(0) + "\n")
        write(renderer.grid(snapshots[0]) + "\n")
        for turn, entries in enumerate(schedule.moves_by_turn(), start=1):
            if delay > 0:
                self._out.flush()
                time.sleep(delay)
            snapshot = snapshots[turn]
            write(renderer.turn_header(turn) + "\n")
            write(renderer.movement_line(entries) + "\n\n")
            write(renderer.grid(snapshot) + "\n")
            flying = renderer.in_flight(snapshot)
            if flying:
                write(flying + "\n")
            write(renderer.progress(snapshot) + "\n")
        write("\n" + renderer.summary(schedule.turn_count, schedule.strategy)
              + "\n")
