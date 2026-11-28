"""Colored terminal rendering of the network and of the simulation."""

import hashlib
import shutil
from typing import Dict, List, Optional, Sequence, Tuple

from flyin.models import Network, Zone, ZoneType
from flyin.pathfinding import Move
from flyin.simulation import TurnSnapshot


class ColorPalette:
    """Translate map color names into ANSI escape sequences.

    Well known names get a hand-picked true-color value; any other single
    word still gets a stable color derived from a hash of the name, so
    every color written in a map produces visible feedback.
    """

    RESET = "\033[0m"
    BOLD = "\033[1m"
    DIM = "\033[2m"
    ITALIC = "\033[3m"

    KNOWN: Dict[str, Tuple[int, int, int]] = {
        "red": (230, 60, 60),
        "green": (60, 200, 90),
        "blue": (70, 120, 240),
        "yellow": (240, 220, 60),
        "orange": (250, 150, 40),
        "purple": (160, 90, 210),
        "violet": (190, 120, 240),
        "cyan": (60, 210, 230),
        "magenta": (230, 70, 200),
        "pink": (250, 150, 190),
        "brown": (160, 100, 50),
        "lime": (170, 240, 60),
        "gold": (250, 200, 40),
        "maroon": (150, 40, 60),
        "darkred": (170, 30, 30),
        "crimson": (220, 30, 70),
        "black": (110, 110, 110),
        "gray": (150, 150, 150),
        "grey": (150, 150, 150),
        "white": (240, 240, 240),
        "silver": (190, 190, 200),
        "navy": (60, 70, 170),
        "teal": (40, 160, 160),
        "olive": (150, 150, 40),
    }

    RAINBOW: Tuple[Tuple[int, int, int], ...] = (
        (230, 60, 60), (250, 150, 40), (240, 220, 60),
        (60, 200, 90), (70, 120, 240), (160, 90, 210),
    )

    def __init__(self, enabled: bool) -> None:
        """Create the palette.

        Args:
            enabled: When False every method returns plain text.
        """
        self.enabled: bool = enabled

    def rgb(self, name: Optional[str]) -> Optional[Tuple[int, int, int]]:
        """Resolve a color name into RGB values.

        Returns:
            None for no color: a missing color or ``none``, the default
            value named by the subject.
        """
        if not name:
            return None
        lowered = name.lower()
        if lowered == "none":
            return None
        if lowered in self.KNOWN:
            return self.KNOWN[lowered]
        digest = hashlib.md5(lowered.encode("utf-8")).digest()
        return (80 + digest[0] % 170, 80 + digest[1] % 170,
                80 + digest[2] % 170)

    def paint(self, text: str, color: Optional[str],
              style: str = "") -> str:
        """Color a text with a map color name.

        Args:
            text: Text to color.
            color: Map color name (``rainbow`` is animated per letter).
            style: Extra ANSI style prefix (bold, dim...).

        Returns:
            The decorated text.
        """
        if not self.enabled:
            return text
        if color and color.lower() == "rainbow":
            letters = [
                self._fg(self.RAINBOW[i % len(self.RAINBOW)]) + char
                for i, char in enumerate(text)
            ]
            return style + "".join(letters) + self.RESET
        rgb = self.rgb(color)
        prefix = style + (self._fg(rgb) if rgb else "")
        if not prefix:
            return text
        return prefix + text + self.RESET

    def style(self, text: str, style: str) -> str:
        """Apply a raw ANSI style when colors are enabled."""
        if not self.enabled:
            return text
        return style + text + self.RESET

    @staticmethod
    def _fg(rgb: Tuple[int, int, int]) -> str:
        """True-color foreground escape sequence."""
        return f"\033[38;2;{rgb[0]};{rgb[1]};{rgb[2]}m"


class TerminalRenderer:
    """Produces every piece of text shown to the user."""

    CELL_WIDTH = 9

    def __init__(self, network: Network, use_color: bool) -> None:
        """Create the renderer.

        Args:
            network: The simulated network.
            use_color: Whether ANSI colors may be used.
        """
        self._network: Network = network
        self.palette: ColorPalette = ColorPalette(use_color)

    def movement_line(self, entries: Sequence[Tuple[int, Move]]) -> str:
        """Render one turn in the mandatory ``D<ID>-<target>`` format.

        Colors only decorate the text: once escape codes are removed the
        line is exactly the expected output.
        """
        tokens: List[str] = []
        for drone_id, move in entries:
            zone = self._network.zones[move.destination]
            if move.in_transit:
                target = self.palette.paint(
                    move.connection.name, zone.color, ColorPalette.ITALIC
                )
            else:
                style = ColorPalette.BOLD if zone.is_end else ""
                target = self.palette.paint(zone.name, zone.color, style)
            drone = self.palette.style(f"D{drone_id}", ColorPalette.BOLD)
            tokens.append(f"{drone}-{target}")
        return " ".join(tokens)

    def legend(self) -> str:
        """Describe every zone: type, capacity and color."""
        lines = [self.palette.style("Zones", ColorPalette.BOLD)]
        for zone in self._network.zones.values():
            role = "start" if zone.is_start else "end" if zone.is_end else ""
            capacity = "∞" if zone.unlimited else str(zone.max_drones)
            label = self.palette.paint(f"● {zone.name}", zone.color)
            details = f"{zone.zone_type.value}, cap {capacity}"
            if role:
                details = f"{role}, {details}"
            lines.append(f"  {label} ({details})")
        return "\n".join(lines)

    def _cell(
        self, zone: Zone, snapshot: TurnSnapshot, width: int
    ) -> Tuple[str, str]:
        """Two lines (occupancy, name) of a zone in the grid view."""
        count = len(snapshot.zone_occupancy.get(zone.name, []))
        if zone.is_end:
            text = f"E:{snapshot.delivered}"
        elif zone.is_start:
            text = f"S:{count}"
        elif zone.zone_type is ZoneType.BLOCKED:
            text = "XX"
        elif count == 0:
            text = "◦" if zone.zone_type is ZoneType.RESTRICTED else "·"
        else:
            text = f"{count}/{zone.max_drones}"
        if zone.zone_type is ZoneType.PRIORITY and not count:
            text = "+"
        text = text.center(width)[:width]
        style = ""
        if count and not zone.unlimited:
            style = ColorPalette.BOLD
        if zone.zone_type is ZoneType.BLOCKED:
            style = ColorPalette.DIM
        label = zone.name if len(zone.name) < width else (
            zone.name[: width - 2] + "…"
        )
        return (
            self.palette.paint(text, zone.color, style),
            self.palette.paint(label.center(width), zone.color,
                               ColorPalette.DIM),
        )

    def grid(self, snapshot: TurnSnapshot) -> str:
        """Draw zones at their coordinates with their current occupancy.

        Each zone shows its occupancy (``count/capacity``, ``·`` empty,
        ``◦`` empty restricted, ``+`` empty priority, ``S``/``E`` for the
        hubs) above its abbreviated name, in the zone color. Zones sharing
        the same coordinates are drawn side by side, so none is hidden.
        """
        zones = list(self._network.zones.values())
        ys = sorted({zone.y for zone in zones}, reverse=True)
        by_position: Dict[Tuple[int, int], List[Zone]] = {}
        for zone in zones:
            by_position.setdefault((zone.x, zone.y), []).append(zone)
        stack: Dict[int, int] = {}
        for (x, _), here in by_position.items():
            stack[x] = max(stack.get(x, 0), len(here))
        slots: List[Tuple[int, int]] = [
            (x, index) for x in sorted(stack) for index in range(stack[x])
        ]
        columns = shutil.get_terminal_size((120, 40)).columns
        width = max(5, min(self.CELL_WIDTH, columns // max(1, len(slots))))
        empty = " " * width
        rows: List[str] = []
        for y in ys:
            top: List[str] = []
            bottom: List[str] = []
            for x, index in slots:
                here = by_position.get((x, y), [])
                if index < len(here):
                    cell, label = self._cell(here[index], snapshot, width)
                else:
                    cell, label = empty, empty
                top.append(cell)
                bottom.append(label)
            rows.append("".join(top).rstrip())
            rows.append("".join(bottom).rstrip())
        return "\n".join(rows)

    def in_flight(self, snapshot: TurnSnapshot) -> str:
        """List the drones currently flying toward a restricted zone."""
        if not snapshot.link_occupancy:
            return ""
        parts = [
            f"{' '.join(f'D{d}' for d in drones)} on {name}"
            for name, drones in sorted(snapshot.link_occupancy.items())
        ]
        return self.palette.style(
            "  in flight: " + ", ".join(parts), ColorPalette.ITALIC
        )

    def progress(self, snapshot: TurnSnapshot) -> str:
        """Progress bar of delivered drones."""
        total = self._network.nb_drones
        width = 30
        filled = round(width * snapshot.delivered / total)
        bar = "█" * filled + "░" * (width - filled)
        color = self._network.end.color or "green"
        return (
            f"  delivered {self.palette.paint(bar, color)} "
            f"{snapshot.delivered}/{total}"
        )

    def turn_header(self, turn: int) -> str:
        """Separator printed before each turn in visual mode."""
        title = f" Turn {turn} " if turn else " Initial state "
        return self.palette.style(title.center(40, "─"), ColorPalette.DIM)

    def summary(self, turns: int, strategy: str) -> str:
        """Final summary line."""
        return (
            f"All {self._network.nb_drones} drones delivered in "
            f"{self.palette.style(str(turns), ColorPalette.BOLD)} turns "
            f"(strategy: {strategy})"
        )
