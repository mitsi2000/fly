"""Simulation engine: replays plans turn by turn and enforces every rule.

This engine does not trust the planner.  It re-checks adjacency, blocked
zones, movement costs, zone capacities and link capacities for each turn.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple

from models import Network, ZoneType
from planner import DronePlan, Move


class SimulationError(Exception):
    """Raised when a plan breaks a rule of the simulation."""


@dataclass(frozen=True)
class Flight:
    """A drone travelling towards a restricted zone."""

    link: Tuple[str, str]
    label: str
    destination: str


@dataclass
class DroneState:
    """Where a drone currently is."""

    drone_id: int
    location: Optional[str]
    flight: Optional[Flight] = None


@dataclass
class TurnRecord:
    """What happened during one turn."""

    turn: int
    moves: List[Tuple[int, Move]]
    positions: Dict[str, List[int]]
    delivered_total: int


@dataclass
class SimulationResult:
    """Outcome of a whole simulation."""

    nb_drones: int
    records: List[TurnRecord] = field(default_factory=list)
    arrival_turns: Dict[int, int] = field(default_factory=dict)
    total_cost: int = 0

    @property
    def total_turns(self) -> int:
        """Number of simulated turns."""
        return len(self.records)

    @property
    def average_turns_per_drone(self) -> float:
        """Mean delivery turn over all drones."""
        if not self.arrival_turns:
            return 0.0
        return sum(self.arrival_turns.values()) / len(self.arrival_turns)

    @property
    def average_moves_per_turn(self) -> float:
        """Mean number of drone movements per turn."""
        if not self.records:
            return 0.0
        return sum(len(r.moves) for r in self.records) / len(self.records)


class Simulation:
    """Turn-by-turn engine."""

    def __init__(self, network: Network, plans: List[DronePlan]) -> None:
        """Create the engine.

        Args:
            network: The map.
            plans: One plan per drone.
        """
        self._network = network
        self._plans = plans

    def run(self) -> SimulationResult:
        """Replay all plans and return the validated result.

        Raises:
            SimulationError: If any rule is violated.
        """
        net = self._network
        if len(self._plans) != net.nb_drones:
            raise SimulationError("there must be exactly one plan per drone")
        orders = self._index_moves()
        drones = {p.drone_id: DroneState(p.drone_id, net.start.name)
                  for p in self._plans}
        result = SimulationResult(nb_drones=net.nb_drones)
        last_turn = max(orders) if orders else 0
        turn = 0
        while len(result.arrival_turns) < len(drones):
            turn += 1
            if turn > last_turn:
                raise SimulationError(
                    "plans end before all drones are delivered")
            record, cost = self._step(turn, drones, orders.get(turn, {}),
                                      result.arrival_turns)
            result.records.append(record)
            result.total_cost += cost
        return result

    def _index_moves(self) -> Dict[int, Dict[int, Move]]:
        orders: Dict[int, Dict[int, Move]] = {}
        for plan in self._plans:
            for move in plan.moves:
                per_turn = orders.setdefault(move.turn, {})
                if plan.drone_id in per_turn:
                    raise SimulationError(
                        f"D{plan.drone_id} has two moves at turn {move.turn}")
                per_turn[plan.drone_id] = move
        return orders

    def _step(self, turn: int, drones: Dict[int, DroneState],
              orders: Dict[int, Move],
              arrivals: Dict[int, int]) -> Tuple[TurnRecord, int]:
        net = self._network
        link_load: Dict[Tuple[str, str], int] = {}
        applied: List[Tuple[int, Move]] = []
        cost = 0

        for drone_id in sorted(drones):
            if drone_id in arrivals:
                continue
            drone = drones[drone_id]
            move = orders.get(drone_id)
            if drone.flight is not None:
                flight = drone.flight
                if (move is None or move.in_flight
                        or move.target != flight.destination):
                    raise SimulationError(
                        f"turn {turn}: D{drone_id} must arrive at "
                        f"'{flight.destination}' (cannot wait on a link)")
                link_load[flight.link] = link_load.get(flight.link, 0) + 1
                drone.location = flight.destination
                drone.flight = None
                cost += net.zone(flight.destination).zone_type.move_cost
                applied.append((drone_id, move))
                continue
            if move is None:
                continue
            if drone.location is None:  # pragma: no cover
                raise SimulationError(f"D{drone_id} has no position")
            cost += self._apply_departure(turn, drone, move, link_load)
            applied.append((drone_id, move))

        self._check_capacities(turn, drones, arrivals, link_load)
        for drone_id, drone in drones.items():
            if (drone_id not in arrivals
                    and drone.location == net.end.name):
                arrivals[drone_id] = turn
        positions = self._positions(drones, arrivals)
        return TurnRecord(turn, applied, positions, len(arrivals)), cost

    def _apply_departure(self, turn: int, drone: DroneState, move: Move,
                         link_load: Dict[Tuple[str, str], int]) -> int:
        net = self._network
        origin = drone.location
        assert origin is not None
        who = f"turn {turn}: D{drone.drone_id}"
        if move.in_flight:
            conn = net.connection_by_label(move.target)
            if conn is None or not conn.touches(origin):
                raise SimulationError(
                    f"{who} uses link '{move.target}' which does not "
                    f"start at '{origin}'")
            dest = net.zone(conn.other(origin))
            if dest.is_blocked or dest.zone_type is not ZoneType.RESTRICTED:
                raise SimulationError(
                    f"{who}: link '{move.target}' does not lead to a "
                    "restricted zone")
            link_load[conn.key] = link_load.get(conn.key, 0) + 1
            drone.location = None
            drone.flight = Flight(conn.key, conn.label, dest.name)
            return 0
        zone = net.zone_or_none(move.target)
        if zone is None:
            raise SimulationError(f"{who} goes to unknown '{move.target}'")
        conn = net.connection_between(origin, zone.name)
        if conn is None:
            raise SimulationError(
                f"{who}: '{zone.name}' is not adjacent to '{origin}'")
        if zone.is_blocked:
            raise SimulationError(f"{who} enters blocked zone '{zone.name}'")
        if zone.zone_type is ZoneType.RESTRICTED:
            raise SimulationError(
                f"{who}: restricted zone '{zone.name}' needs 2 turns")
        link_load[conn.key] = link_load.get(conn.key, 0) + 1
        drone.location = zone.name
        return zone.zone_type.move_cost

    def _check_capacities(self, turn: int, drones: Dict[int, DroneState],
                          arrivals: Dict[int, int],
                          link_load: Dict[Tuple[str, str], int]) -> None:
        net = self._network
        counts: Dict[str, int] = {}
        for drone_id, drone in drones.items():
            if drone_id in arrivals or drone.location is None:
                continue
            counts[drone.location] = counts.get(drone.location, 0) + 1
        for name, count in counts.items():
            zone = net.zone(name)
            if not zone.is_unbounded and count > zone.max_drones:
                raise SimulationError(
                    f"turn {turn}: zone '{name}' holds {count} drones "
                    f"(max {zone.max_drones})")
        for key, load in link_load.items():
            conn = net.connection_between(key[0], key[1])
            assert conn is not None
            if load > conn.max_link_capacity:
                raise SimulationError(
                    f"turn {turn}: link '{conn.label}' carries {load} "
                    f"drones (max {conn.max_link_capacity})")

    def _positions(self, drones: Dict[int, DroneState],
                   arrivals: Dict[int, int]) -> Dict[str, List[int]]:
        positions: Dict[str, List[int]] = {}
        for drone_id in sorted(drones):
            if drone_id in arrivals:
                continue
            drone = drones[drone_id]
            if drone.flight is not None:
                where = drone.flight.label
            elif drone.location is not None:
                where = drone.location
            else:  # pragma: no cover
                continue
            positions.setdefault(where, []).append(drone_id)
        return positions
