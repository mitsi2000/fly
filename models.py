"""Core data models for the Fly-in project."""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass
from enum import Enum
from typing import Deque, Dict, List, Optional, Set, Tuple


class ZoneType(Enum):
    """Kind of zone, which determines the cost of entering it."""

    NORMAL = "normal"
    BLOCKED = "blocked"
    RESTRICTED = "restricted"
    PRIORITY = "priority"

    @property
    def move_cost(self) -> int:
        """Return the number of turns needed to enter a zone of this type."""
        if self is ZoneType.RESTRICTED:
            return 2
        return 1

    @classmethod
    def from_string(cls, value: str) -> ZoneType:
        """Convert a string to a ZoneType.

        Args:
            value: The raw text found in the map file.

        Returns:
            The matching ZoneType.

        Raises:
            ValueError: If the value is not a known zone type.
        """
        for member in cls:
            if member.value == value:
                return member
        raise ValueError(f"unknown zone type '{value}'")


@dataclass
class Zone:
    """A node of the network."""

    name: str
    x: int
    y: int
    zone_type: ZoneType = ZoneType.NORMAL
    color: Optional[str] = None
    max_drones: int = 1
    is_start: bool = False
    is_end: bool = False

    @property
    def is_unbounded(self) -> bool:
        """Start and end zones have no capacity limit."""
        return self.is_start or self.is_end

    @property
    def is_blocked(self) -> bool:
        """Return True if drones may never enter this zone."""
        return self.zone_type is ZoneType.BLOCKED


@dataclass
class Connection:
    """A bidirectional edge between two zones."""

    name1: str
    name2: str
    max_link_capacity: int = 1

    @property
    def key(self) -> Tuple[str, str]:
        """Order-independent identifier of the connection."""
        if self.name1 <= self.name2:
            return (self.name1, self.name2)
        return (self.name2, self.name1)

    @property
    def label(self) -> str:
        """Name printed in the output while a drone is in flight."""
        return f"{self.name1}-{self.name2}"

    def other(self, name: str) -> str:
        """Return the zone at the other end of the connection."""
        return self.name2 if name == self.name1 else self.name1

    def touches(self, name: str) -> bool:
        """Return True if `name` is one of the two endpoints."""
        return name in (self.name1, self.name2)


class Network:
    """The graph of zones and connections, plus the drone count."""

    def __init__(self, nb_drones: int) -> None:
        """Create an empty network.

        Args:
            nb_drones: Number of drones to route.
        """
        self.nb_drones: int = nb_drones
        self._zones: Dict[str, Zone] = {}
        self._connections: Dict[Tuple[str, str], Connection] = {}
        self._adjacency: Dict[str, List[Connection]] = {}
        self._start: Optional[Zone] = None
        self._end: Optional[Zone] = None

    # ----- construction -------------------------------------------------
    def add_zone(self, zone: Zone) -> None:
        """Add a zone (names must be unique)."""
        if zone.name in self._zones:
            raise ValueError(f"duplicate zone '{zone.name}'")
        self._zones[zone.name] = zone
        self._adjacency[zone.name] = []
        if zone.is_start:
            self._start = zone
        if zone.is_end:
            self._end = zone

    def add_connection(self, connection: Connection) -> None:
        """Add a connection between two existing zones."""
        for name in (connection.name1, connection.name2):
            if name not in self._zones:
                raise ValueError(f"unknown zone '{name}'")
        if connection.key in self._connections:
            raise ValueError(f"duplicate connection '{connection.label}'")
        self._connections[connection.key] = connection
        self._adjacency[connection.name1].append(connection)
        self._adjacency[connection.name2].append(connection)

    # ----- queries --------------------------------------------------------
    @property
    def has_start(self) -> bool:
        """True once a start zone was added."""
        return self._start is not None

    @property
    def has_end(self) -> bool:
        """True once an end zone was added."""
        return self._end is not None

    @property
    def start(self) -> Zone:
        """The unique start zone."""
        if self._start is None:
            raise ValueError("network has no start zone")
        return self._start

    @property
    def end(self) -> Zone:
        """The unique end zone."""
        if self._end is None:
            raise ValueError("network has no end zone")
        return self._end

    @property
    def zones(self) -> List[Zone]:
        """All zones, in definition order."""
        return list(self._zones.values())

    @property
    def connections(self) -> List[Connection]:
        """All connections, in definition order."""
        return list(self._connections.values())

    def has_zone(self, name: str) -> bool:
        """Return True if a zone with this name exists."""
        return name in self._zones

    def zone(self, name: str) -> Zone:
        """Return the zone with this name (KeyError if unknown)."""
        return self._zones[name]

    def zone_or_none(self, name: str) -> Optional[Zone]:
        """Return the zone with this name, or None."""
        return self._zones.get(name)

    def connection_between(self, a: str, b: str) -> Optional[Connection]:
        """Return the connection linking `a` and `b`, if any."""
        key = (a, b) if a <= b else (b, a)
        return self._connections.get(key)

    def connection_by_label(self, label: str) -> Optional[Connection]:
        """Return the connection named like 'a-b' (either order)."""
        parts = label.split("-")
        if len(parts) != 2:
            return None
        return self.connection_between(parts[0], parts[1])

    def neighbors(self, name: str) -> List[Tuple[Zone, Connection]]:
        """Return the enterable neighbours (blocked zones are skipped)."""
        result: List[Tuple[Zone, Connection]] = []
        for conn in self._adjacency[name]:
            other = self._zones[conn.other(name)]
            if not other.is_blocked:
                result.append((other, conn))
        return result

    def is_reachable(self) -> bool:
        """Breadth-first check that the end zone can be reached."""
        start, end = self.start.name, self.end.name
        seen: Set[str] = {start}
        queue: Deque[str] = deque([start])
        while queue:
            current = queue.popleft()
            if current == end:
                return True
            for zone, _ in self.neighbors(current):
                if zone.name not in seen:
                    seen.add(zone.name)
                    queue.append(zone.name)
        return False
