"""Terminal rendering: colours, turn lines, state view and summary."""

from __future__ import annotations

from typing import Dict, List, Optional

from models import Network
from planner import Move
from simulation import SimulationResult, TurnRecord

RESET = "\033[0m"
BOLD = "\033[1m"
DIM = "\033[2m"


class AnsiPalette:
    """Maps colour names found in map files to ANSI SGR codes."""

    CODES: Dict[str, str] = {
        "black": "30", "red": "31", "green": "32", "yellow": "33",
        "blue": "34", "magenta": "35", "purple": "35", "cyan": "36",
        "white": "37", "gray": "90", "grey": "90", "lime": "92",
        "orange": "38;5;208", "brown": "38;5;94", "pink": "38;5;213",
        "gold": "38;5;220", "maroon": "38;5;88", "darkred": "38;5;88",
        "crimson": "38;5;161", "violet": "38;5;135", "teal": "38;5;30",
        "navy": "38;5;18", "lightblue": "38;5;117", "beige": "38;5;180",
        "silver": "38;5;250", "rainbow": "38;5;201",
    }
    DRONE_CODES: List[str] = ["96", "95", "93", "92", "94", "91"]

    @classmethod
    def code_for(cls, color: Optional[str]) -> Optional[str]:
        """Return the SGR code of a colour name, or None if unknown."""
        if color is None:
            return None
        return cls.CODES.get(color.lower())

    @classmethod
    def drone_code(cls, drone_id: int) -> str:
        """Return a colour code cycling with the drone id."""
        return cls.DRONE_CODES[drone_id % len(cls.DRONE_CODES)]


class TerminalRenderer:
    """Builds the text shown in the terminal."""

    def __init__(self, network: Network, use_color: bool) -> None:
        """Create a renderer.

        Args:
            network: The map (used to look up zone colours).
            use_color: Whether ANSI escape codes are emitted.
        """
        self._network = network
        self._color = use_color

    def paint(self, text: str, code: Optional[str],
              bold: bool = False) -> str:
        """Wrap `text` in ANSI codes when colours are enabled."""
        if not self._color or (code is None and not bold):
            return text
        prefix = (BOLD if bold else "") + (
            f"\033[{code}m" if code else "")
        return f"{prefix}{text}{RESET}"

    def zone_name(self, name: str) -> str:
        """Zone name painted with the colour declared in the map."""
        zone = self._network.zone_or_none(name)
        code = AnsiPalette.code_for(zone.color) if zone else None
        return self.paint(name, code, bold=True)

    def target_name(self, move: Move) -> str:
        """Painted destination (zone name, or link label in flight)."""
        if not move.in_flight:
            return self.zone_name(move.target)
        conn = self._network.connection_by_label(move.target)
        if conn is None:
            return move.target
        left, right = move.target.split("-")
        return (self.zone_name(left) + self.paint("-", "90")
                + self.zone_name(right))

    def drone_name(self, drone_id: int) -> str:
        """Painted drone identifier."""
        return self.paint(f"D{drone_id}", AnsiPalette.drone_code(drone_id))

    def format_move(self, drone_id: int, move: Move) -> str:
        """Format one movement as 'D<ID>-<zone or connection>'."""
        return f"{self.drone_name(drone_id)}-{self.target_name(move)}"

    def format_turn(self, record: TurnRecord) -> str:
        """Format a whole turn line (required output format)."""
        return " ".join(self.format_move(d, m) for d, m in record.moves)

    def format_state(self, record: TurnRecord) -> str:
        """Human friendly view of where every drone is after a turn."""
        parts: List[str] = []
        for place, ids in record.positions.items():
            drones = " ".join(self.drone_name(i) for i in ids)
            if self._network.has_zone(place):
                label = self.zone_name(place)
            else:
                label = self.paint(f"~{place}~", "90")
            parts.append(f"{label}[{drones}]")
        head = self.paint(f"  turn {record.turn:>3}", "90")
        delivered = self.paint(
            f"{record.delivered_total}/{self._network.nb_drones} delivered",
            "32")
        return f"{head} | {delivered} | " + "  ".join(parts)

    def format_legend(self) -> str:
        """List zones with their type, capacity and colour."""
        lines = [self.paint("Map legend", None, bold=True)]
        for zone in self._network.zones:
            role = ("start" if zone.is_start else
                    "end" if zone.is_end else zone.zone_type.value)
            cap = "inf" if zone.is_unbounded else str(zone.max_drones)
            lines.append(f"  {self.zone_name(zone.name)} "
                         f"({role}, capacity {cap}, at {zone.x},{zone.y})")
        for conn in self._network.connections:
            lines.append(f"  {conn.label} (link capacity "
                         f"{conn.max_link_capacity})")
        return "\n".join(lines)

    def format_summary(self, result: SimulationResult) -> str:
        """Final metrics (turns, averages, total cost)."""
        title = self.paint("Summary", None, bold=True)
        return "\n".join([
            title,
            f"  drones delivered : {len(result.arrival_turns)}"
            f"/{result.nb_drones}",
            f"  total turns      : "
            f"{self.paint(str(result.total_turns), '92', bold=True)}",
            f"  avg turns/drone  : {result.average_turns_per_drone:.2f}",
            f"  avg moves/turn   : {result.average_moves_per_turn:.2f}",
            f"  total path cost  : {result.total_cost}",
        ])
