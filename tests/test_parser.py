"""Tests of the map parser (valid input and every error case)."""

from pathlib import Path

import pytest

from flyin.errors import ParseError
from flyin.models import ZoneType
from flyin.parser import MapParser

FIXTURES = Path(__file__).parent / "fixtures"
HEADER = "nb_drones: 2\nstart_hub: s 0 0\nend_hub: e 1 0\n"


def parse(text: str) -> None:
    """Parse a map text, discarding the result."""
    MapParser().parse_text(text)


def test_subject_example_is_parsed() -> None:
    """The example of the subject yields the expected network."""
    path = FIXTURES / "valid/subject_example.txt"
    network = MapParser().parse_file(str(path))
    assert network.nb_drones == 5
    assert network.start.name == "hub"
    assert network.end.name == "goal"
    assert network.zones["roof1"].zone_type is ZoneType.RESTRICTED
    assert network.zones["corridorA"].max_drones == 2
    assert network.zones["corridorA"].color == "green"
    assert network.zones["obstacleX"].zone_type is ZoneType.BLOCKED
    assert network.zones["tunnelB"].max_drones == 1
    link = network.connection_between("tunnelB", "corridorA")
    assert link is not None and link.max_link_capacity == 2
    assert network.connection_between("hub", "goal") is None
    assert len(network.connections) == 6


def test_comments_blank_lines_and_negative_coordinates() -> None:
    """Comments (full line or inline) and blank lines are ignored."""
    text = (
        "# title\n\nnb_drones: 3 # three\n"
        "start_hub: s -1 -2 [color=green]  # comment\n"
        "end_hub: e +4 0\nconnection: s-e\n"
    )
    network = MapParser().parse_text(text)
    assert network.nb_drones == 3
    assert (network.start.x, network.start.y) == (-1, -2)


def test_metadata_in_any_order() -> None:
    """Tags inside brackets may appear in any order."""
    network = MapParser().parse_text(
        HEADER + "hub: a 2 2 [max_drones=4 color=red zone=priority]\n"
        "connection: s-a\nconnection: a-e [max_link_capacity=3]\n"
    )
    zone = network.zones["a"]
    assert (zone.max_drones, zone.color, zone.zone_type) == (
        4, "red", ZoneType.PRIORITY
    )


def test_hub_capacity_ignored() -> None:
    """max_drones on the start/end hubs is accepted and ignored."""
    network = MapParser().parse_text(
        "nb_drones: 9\nstart_hub: s 0 0 [max_drones=1]\n"
        "end_hub: e 1 0 [max_drones=2]\nconnection: s-e\n"
    )
    assert network.start.has_room(100)
    assert network.end.has_room(100)


@pytest.mark.parametrize(
    "text, line, fragment",
    [
        ("", 0, "nb_drones"),
        ("# only a comment\n", 0, "nb_drones"),
        ("start_hub: s 0 0\n", 1, "first line"),
        ("nb_drones: 0\n", 1, "positive"),
        ("nb_drones: -3\n", 1, "positive"),
        ("nb_drones: two\n", 1, "positive"),
        ("nb_drones: 2\nnb_drones: 3\n", 2, "more than once"),
        (HEADER + "portal: x 1 1\n", 4, "unknown keyword"),
        (HEADER + "just some words\n", 4, "expected"),
        (HEADER + "hub: a 1\n", 4, "expected"),
        (HEADER + "hub: a 1 2 3\n", 4, "expected"),
        (HEADER + "hub: a 1.5 2\n", 4, "integer"),
        (HEADER + "hub: a x 2\n", 4, "integer"),
        (HEADER + "hub: my-zone 1 2\n", 4, "invalid zone name"),
        (HEADER + "hub: s 4 4\n", 4, "defined twice"),
        (HEADER + "hub: a 1 1 [zone=lava]\n", 4, "invalid zone type"),
        (HEADER + "hub: a 1 1 [max_drones=0]\n", 4, "positive"),
        (HEADER + "hub: a 1 1 [max_drones=-1]\n", 4, "positive"),
        (HEADER + "hub: a 1 1 [max_drones=two]\n", 4, "positive"),
        (HEADER + "hub: a 1 1 [speed=3]\n", 4, "unknown metadata"),
        (HEADER + "hub: a 1 1 [color]\n", 4, "key=value"),
        (HEADER + "hub: a 1 1 [color=]\n", 4, "key=value"),
        (HEADER + "hub: a 1 1 [color=red color=blue]\n", 4, "duplicate"),
        (HEADER + "hub: a 1 1 [color=red\n", 4, "metadata"),
        (HEADER + "hub: a 1 1 color=red]\n", 4, "]"),
        (HEADER + "hub: a 1 1 []\n", 4, "empty metadata"),
        (HEADER + "hub: a 1 1 [color=red] extra\n", 4, "after the metadata"),
        (HEADER + "hub: a 1 1 [color=red] [zone=normal]\n", 4, "single"),
        (HEADER + "start_hub: t 5 5\n", 4, "duplicate start_hub"),
        (HEADER + "end_hub: f 5 5\n", 4, "duplicate end_hub"),
        (HEADER + "connection: s-x\n", 4, "undefined zone 'x'"),
        (HEADER + "connection: s-e\nconnection: e-s\n", 5, "duplicate"),
        (HEADER + "connection: s-e\nconnection: s-e\n", 5, "duplicate"),
        (HEADER + "connection: s-s\n", 4, "itself"),
        (HEADER + "connection: s-e-x\n", 4, "expected"),
        (HEADER + "connection: se\n", 4, "expected"),
        (HEADER + "connection: s-\n", 4, "empty zone name"),
        (HEADER + "connection: s - e\n", 4, "expected"),
        (HEADER + "connection: s-e [max_link_capacity=0]\n", 4, "positive"),
        (HEADER + "connection: s-e [max_drones=2]\n", 4, "unknown"),
        (HEADER + "connection: s-e [max_link_capacity=1\n", 4, "metadata"),
        ("nb_drones: 1\nend_hub: e 1 0\n", 0, "start_hub"),
        ("nb_drones: 1\nstart_hub: s 1 0\n", 0, "end_hub"),
    ],
)
def test_parse_errors(text: str, line: int, fragment: str) -> None:
    """Every malformed input raises a ParseError naming line and cause."""
    with pytest.raises(ParseError) as info:
        parse(text)
    assert info.value.line_number == line
    assert fragment in info.value.reason
    if line:
        assert str(info.value).startswith(f"line {line}:")


def test_connection_must_follow_zone_definition() -> None:
    """Connections may only link zones defined on previous lines."""
    with pytest.raises(ParseError, match="undefined zone 'a'"):
        parse(HEADER + "connection: s-a\nhub: a 1 1\n")


def test_missing_file() -> None:
    """A missing file is reported as a parse error, not a crash."""
    with pytest.raises(ParseError, match="cannot read"):
        MapParser().parse_file("/definitely/not/here.txt")


def test_binary_file(tmp_path: Path) -> None:
    """A non UTF-8 file is reported cleanly."""
    path = tmp_path / "bin.txt"
    path.write_bytes(b"\xff\xfe\x00\x81")
    with pytest.raises(ParseError, match="UTF-8"):
        MapParser().parse_file(str(path))


def test_parser_is_reusable() -> None:
    """The same parser instance can parse several maps."""
    parser = MapParser()
    first = parser.parse_text(HEADER + "connection: s-e\n")
    second = parser.parse_text(
        "nb_drones: 7\nstart_hub: a 0 0\nend_hub: b 1 0\nconnection: a-b\n"
    )
    assert first.nb_drones == 2 and second.nb_drones == 7
    assert second.start.name == "a"
