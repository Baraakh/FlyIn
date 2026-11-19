"""End-to-end tests of the command line application."""

import io
import re
from pathlib import Path
from typing import List, Tuple

from flyin.app import FlyInApp
from flyin.parser import MapParser
from flyin.simulation import Simulation

ROOT = Path(__file__).resolve().parent.parent
FIXTURES = Path(__file__).parent / "fixtures"
TOKEN = re.compile(r"^D\d+-\S+$")
ANSI = re.compile(r"\033\[[0-9;]*m")


def run_app(args: List[str]) -> Tuple[int, str, str]:
    """Run the application with captured streams."""
    out = io.StringIO()
    err = io.StringIO()
    status = FlyInApp(stdout=out, stderr=err).run(args)
    return status, out.getvalue(), err.getvalue()


def test_plain_output_format_is_valid() -> None:
    """Default output only contains D<ID>-<target> tokens, one turn/line."""
    path = ROOT / "maps/hard/03_ultimate_challenge.txt"
    status, out, err = run_app([str(path)])
    assert status == 0 and err == ""
    lines = out.splitlines()
    for line in lines:
        assert line and all(TOKEN.match(tok) for tok in line.split())
    Simulation(MapParser().parse_file(str(path))).run(lines)


def test_colored_output_strips_to_plain_output() -> None:
    """Colors only decorate: without escape codes the output is identical."""
    path = str(ROOT / "maps/medium/02_circular_loop.txt")
    _, plain, _ = run_app([path, "--color", "never"])
    _, colored, _ = run_app([path, "--color", "always"])
    assert "\033[" in colored
    assert ANSI.sub("", colored) == plain


def test_visual_mode_and_stats() -> None:
    """Visual mode shows legend, turns, flights and a summary."""
    path = str(ROOT / "maps/medium/02_circular_loop.txt")
    status, out, err = run_app([path, "-v", "-s", "--color", "never"])
    assert status == 0
    assert "Zones" in out and "Turn 10" in out and "in flight" in out
    assert "All 6 drones delivered in 10 turns" in out
    assert err.startswith("turns: 10")


def test_parse_error_reports_line_and_cause() -> None:
    """Invalid maps stop the program with a clear message."""
    path = str(FIXTURES / "invalid/bad_zone_type.txt")
    status, out, err = run_app([path])
    assert status == 1 and out == ""
    assert "Parse error: line 3: invalid zone type 'lava'" in err


def test_unsolvable_map_reports_cleanly() -> None:
    """A disconnected map is reported, not crashed on."""
    status, _, err = run_app([str(FIXTURES / "invalid/disconnected.txt")])
    assert status == 1 and "Unsolvable map" in err


def test_missing_file() -> None:
    """A missing file is a clean error."""
    status, _, err = run_app(["nope.txt"])
    assert status == 1 and "cannot read" in err
