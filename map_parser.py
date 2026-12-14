"""Parser for Fly-in map files."""

from __future__ import annotations

import re
from typing import Dict, Optional, Set, Tuple

from models import Connection, Network, Zone, ZoneType


class ParseError(Exception):
    """Raised when a map file is invalid."""

    def __init__(self, message: str, line_no: Optional[int] = None) -> None:
        """Build the error.

        Args:
            message: Human readable cause.
            line_no: 1-based line number, when known.
        """
        text = message if line_no is None else f"line {line_no}: {message}"
        super().__init__(text)
        self.line_no = line_no
        self.message = message


class MapParser:
    """Turn the text of a map file into a validated Network."""

    ZONE_KEYS: Set[str] = {"zone", "color", "max_drones"}
    CONNECTION_KEYS: Set[str] = {"max_link_capacity"}
    LINE_RE = re.compile(r"^(start_hub|end_hub|hub|connection)\s*:\s*(.*)$")
    DRONES_RE = re.compile(r"^nb_drones\s*:\s*(.*)$")

    def parse_file(self, path: str) -> Network:
        """Read and parse a map file.

        Args:
            path: Path of the file.

        Returns:
            The parsed network.

        Raises:
            ParseError: If the file cannot be read or is invalid.
        """
        try:
            with open(path, "r", encoding="utf-8") as handle:
                text = handle.read()
        except (OSError, UnicodeDecodeError) as exc:
            raise ParseError(f"cannot read '{path}': {exc}") from exc
        return self.parse_text(text)

    def parse_text(self, text: str) -> Network:
        """Parse the content of a map.

        Args:
            text: Whole file content.

        Returns:
            The parsed network.

        Raises:
            ParseError: With the line number and the cause.
        """
        network: Optional[Network] = None
        last_line = 0
        for line_no, raw in enumerate(text.splitlines(), start=1):
            last_line = line_no
            line = raw.split("#", 1)[0].strip()
            if not line:
                continue
            if network is None:
                network = Network(self._parse_nb_drones(line_no, line))
                continue
            match = self.LINE_RE.match(line)
            if match is None:
                raise ParseError(f"unrecognised line '{line}'", line_no)
            kind, body = match.group(1), match.group(2)
            if kind == "connection":
                self._parse_connection(network, line_no, body)
            else:
                self._parse_zone(network, line_no, kind, body)
        if network is None:
            raise ParseError("empty file: 'nb_drones' is missing")
        if not network.has_start:
            raise ParseError("missing 'start_hub' zone", last_line)
        if not network.has_end:
            raise ParseError("missing 'end_hub' zone", last_line)
        return network

    # ----- helpers --------------------------------------------------------
    def _parse_nb_drones(self, line_no: int, line: str) -> int:
        match = self.DRONES_RE.match(line)
        if match is None:
            raise ParseError(
                "the first line must be 'nb_drones: <positive_integer>'",
                line_no)
        return self._to_positive(line_no, match.group(1).strip(),
                                 "nb_drones")

    @staticmethod
    def _to_int(line_no: int, value: str, what: str) -> int:
        try:
            return int(value)
        except ValueError:
            raise ParseError(
                f"{what} must be an integer, got '{value}'",
                line_no) from None

    def _to_positive(self, line_no: int, value: str, what: str) -> int:
        if not value.isdigit() or int(value) <= 0:
            raise ParseError(
                f"{what} must be a positive integer, got '{value}'", line_no)
        return int(value)

    @staticmethod
    def _split_metadata(line_no: int,
                        body: str) -> Tuple[str, Dict[str, str]]:
        """Split 'head [k=v k=v]' into the head and a dict of metadata."""
        body = body.strip()
        if "[" not in body and "]" not in body:
            return body, {}
        if (body.count("[") != 1 or body.count("]") != 1
                or not body.endswith("]")):
            raise ParseError(
                "malformed metadata block, expected '[key=value ...]' "
                "at the end of the line", line_no)
        open_idx = body.index("[")
        head = body[:open_idx].strip()
        meta: Dict[str, str] = {}
        for token in body[open_idx + 1:-1].split():
            if token.count("=") != 1:
                raise ParseError(
                    f"invalid metadata '{token}', expected key=value",
                    line_no)
            key, value = token.split("=")
            if not key or not value:
                raise ParseError(
                    f"invalid metadata '{token}', expected key=value",
                    line_no)
            if key in meta:
                raise ParseError(f"duplicate metadata key '{key}'", line_no)
            meta[key] = value
        return head, meta

    @staticmethod
    def _check_unknown(line_no: int, meta: Dict[str, str],
                       allowed: Set[str]) -> None:
        for key in meta:
            if key not in allowed:
                raise ParseError(f"unknown metadata key '{key}'", line_no)

    @staticmethod
    def _check_name(line_no: int, name: str) -> None:
        if not name or "-" in name or "[" in name or "]" in name:
            raise ParseError(
                f"invalid zone name '{name}' (no dashes, spaces or "
                "brackets allowed)", line_no)

    def _parse_zone(self, network: Network, line_no: int, kind: str,
                    body: str) -> None:
        head, meta = self._split_metadata(line_no, body)
        parts = head.split()
        if len(parts) != 3:
            raise ParseError(
                f"expected '<name> <x> <y> [metadata]', got '{body}'",
                line_no)
        name = parts[0]
        self._check_name(line_no, name)
        x = self._to_int(line_no, parts[1], "x coordinate")
        y = self._to_int(line_no, parts[2], "y coordinate")
        self._check_unknown(line_no, meta, self.ZONE_KEYS)

        zone_type = ZoneType.NORMAL
        if "zone" in meta:
            try:
                zone_type = ZoneType.from_string(meta["zone"])
            except ValueError:
                raise ParseError(
                    f"invalid zone type '{meta['zone']}' (expected normal, "
                    "blocked, restricted or priority)", line_no) from None
        max_drones = 1
        if "max_drones" in meta:
            max_drones = self._to_positive(
                line_no, meta["max_drones"], "max_drones")

        is_start = kind == "start_hub"
        is_end = kind == "end_hub"
        if network.has_zone(name):
            raise ParseError(f"duplicate zone name '{name}'", line_no)
        if is_start and network.has_start:
            raise ParseError("there can be only one 'start_hub'", line_no)
        if is_end and network.has_end:
            raise ParseError("there can be only one 'end_hub'", line_no)
        network.add_zone(Zone(name=name, x=x, y=y, zone_type=zone_type,
                              color=meta.get("color"), max_drones=max_drones,
                              is_start=is_start, is_end=is_end))

    def _parse_connection(self, network: Network, line_no: int,
                          body: str) -> None:
        head, meta = self._split_metadata(line_no, body)
        parts = head.split("-")
        if len(parts) != 2 or not parts[0] or not parts[1] or " " in head:
            raise ParseError(
                f"expected '<zone1>-<zone2>', got '{head}' (zone names "
                "cannot contain dashes)", line_no)
        a, b = parts
        for name in (a, b):
            if not network.has_zone(name):
                raise ParseError(
                    f"connection uses undefined zone '{name}'", line_no)
        if a == b:
            raise ParseError(f"zone '{a}' cannot connect to itself", line_no)
        if network.connection_between(a, b) is not None:
            raise ParseError(f"duplicate connection '{a}-{b}'", line_no)
        self._check_unknown(line_no, meta, self.CONNECTION_KEYS)
        capacity = 1
        if "max_link_capacity" in meta:
            capacity = self._to_positive(
                line_no, meta["max_link_capacity"], "max_link_capacity")
        network.add_connection(Connection(a, b, capacity))
