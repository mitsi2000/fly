"""Route planning: time-expanded search with a reservation table.

Idea
----
The network is "unrolled" in time: a state is ``(zone, turn)``.  Drones are
planned one after the other.  Each planned drone *reserves* the zone slots
and link slots it uses, so the next drone searches for the earliest arrival
in what is left.  After a first plan, a few rip-up-and-reroute rounds and
several randomised attempts try to shorten the total number of turns.
"""

from __future__ import annotations

import heapq
import random
import time
from dataclasses import dataclass
from typing import Dict, List, Optional, Set, Tuple

from models import Connection, Network, Zone, ZoneType

State = Tuple[str, int]
LinkKey = Tuple[str, str]


class PlanningError(Exception):
    """Raised when no valid plan can be computed."""


@dataclass(frozen=True)
class Move:
    """One entry of the output for a drone during one turn."""

    turn: int
    target: str
    in_flight: bool


@dataclass
class DronePlan:
    """Complete schedule of a single drone."""

    drone_id: int
    moves: List[Move]
    zone_stays: List[State]
    link_uses: List[Tuple[LinkKey, int]]
    arrival: int


class ReservationTable:
    """Tracks how many drones use each zone / link at each turn."""

    def __init__(self) -> None:
        """Create an empty table."""
        self._zone_use: Dict[State, int] = {}
        self._link_use: Dict[Tuple[LinkKey, int], int] = {}

    def zone_has_room(self, zone: Zone, turn: int) -> bool:
        """Can one more drone be in `zone` at the end of `turn`?"""
        if zone.is_unbounded:
            return True
        return self._zone_use.get((zone.name, turn), 0) < zone.max_drones

    def link_has_room(self, conn: Connection, turn: int) -> bool:
        """Can one more drone use `conn` during `turn`?"""
        used = self._link_use.get((conn.key, turn), 0)
        return used < conn.max_link_capacity

    def add(self, plan: DronePlan) -> None:
        """Reserve every slot used by a plan."""
        for stay in plan.zone_stays:
            self._zone_use[stay] = self._zone_use.get(stay, 0) + 1
        for use in plan.link_uses:
            self._link_use[use] = self._link_use.get(use, 0) + 1

    def remove(self, plan: DronePlan) -> None:
        """Release every slot used by a plan."""
        for stay in plan.zone_stays:
            self._zone_use[stay] -= 1
        for use in plan.link_uses:
            self._link_use[use] -= 1


class TimeExpandedSearch:
    """Dijkstra on (zone, turn) states for one drone."""

    def __init__(self, network: Network, table: ReservationTable,
                 max_turn: int, rng: Optional[random.Random]) -> None:
        """Prepare the search.

        Args:
            network: The map.
            table: Reservations made by already planned drones.
            max_turn: Horizon (no state later than this is explored).
            rng: Optional random source used to diversify tie-breaks.
        """
        self._network = network
        self._table = table
        self._max_turn = max_turn
        self._rng = rng
        self._neighbors: Dict[str, List[Tuple[Zone, Connection]]] = {}
        for zone in network.zones:
            items = network.neighbors(zone.name)
            if rng is not None:
                rng.shuffle(items)
            self._neighbors[zone.name] = items

    def find(self, drone_id: int) -> Optional[DronePlan]:
        """Find the earliest-arrival plan for a drone.

        Cost is lexicographic: arrival turn first, then a penalty that
        prefers priority zones and discourages idling outside the start.
        """
        net, table = self._network, self._table
        start, end = net.start, net.end
        origin: State = (start.name, 0)
        heap: List[Tuple[int, int, float, str]] = [(0, 0, 0.0, start.name)]
        best: Dict[State, int] = {origin: 0}
        parent: Dict[State, Tuple[State, str]] = {}
        done: Set[State] = set()

        while heap:
            turn, pen, _, name = heapq.heappop(heap)
            state: State = (name, turn)
            if state in done:
                continue
            done.add(state)
            if name == end.name:
                return self._build_plan(drone_id, state, parent)
            if turn >= self._max_turn:
                continue
            zone = net.zone(name)
            # 1. wait in place
            if table.zone_has_room(zone, turn + 1):
                wait_pen = pen + (0 if zone.is_start else 1)
                self._relax(heap, best, parent, done, state,
                            (name, turn + 1), wait_pen, "wait")
            # 2. move to a neighbour
            for nxt, conn in self._neighbors[name]:
                cost = nxt.zone_type.move_cost
                arrive = turn + cost
                if arrive > self._max_turn:
                    continue
                if not table.zone_has_room(nxt, arrive):
                    continue
                if any(not table.link_has_room(conn, turn + k)
                       for k in range(1, cost + 1)):
                    continue
                step_pen = 0 if nxt.zone_type is ZoneType.PRIORITY else 1
                kind = "slow" if cost == 2 else "move"
                self._relax(heap, best, parent, done, state,
                            (nxt.name, arrive), pen + step_pen, kind)
        return None

    def _relax(self, heap: List[Tuple[int, int, float, str]],
               best: Dict[State, int], parent: Dict[State, Tuple[State, str]],
               done: Set[State], prev: State, new: State, pen: int,
               kind: str) -> None:
        if new in done:
            return
        if new in best and best[new] <= pen:
            return
        best[new] = pen
        parent[new] = (prev, kind)
        tie = self._rng.random() if self._rng is not None else 0.0
        heapq.heappush(heap, (new[1], pen, tie, new[0]))

    def _build_plan(self, drone_id: int, goal: State,
                    parent: Dict[State, Tuple[State, str]]) -> DronePlan:
        edges: List[Tuple[State, State, str]] = []
        cur = goal
        while cur in parent:
            prev, kind = parent[cur]
            edges.append((prev, cur, kind))
            cur = prev
        edges.reverse()

        moves: List[Move] = []
        stays: List[State] = []
        links: List[Tuple[LinkKey, int]] = []
        for (src, t0), (dst, t1), kind in edges:
            if kind == "wait":
                stays.append((dst, t1))
                continue
            conn = self._network.connection_between(src, dst)
            if conn is None:  # pragma: no cover - cannot happen
                raise PlanningError(f"internal error: no link {src}-{dst}")
            if kind == "move":
                links.append((conn.key, t1))
                moves.append(Move(t1, dst, False))
            else:
                links.append((conn.key, t0 + 1))
                links.append((conn.key, t1))
                moves.append(Move(t0 + 1, conn.label, True))
                moves.append(Move(t1, dst, False))
            stays.append((dst, t1))
        return DronePlan(drone_id, moves, stays, links, goal[1])


class RoutePlanner:
    """Plans all drones and keeps the best of several attempts."""

    BIG_FLEET = 200

    def __init__(self, network: Network, attempts: int = 24, seed: int = 0,
                 refine_rounds: int = 2, time_limit: float = 10.0) -> None:
        """Configure the planner.

        Args:
            network: The map.
            attempts: Maximum number of (randomised) planning attempts.
            seed: Seed of the random generator (results are reproducible).
            refine_rounds: Rip-up-and-reroute rounds per attempt.
            time_limit: Soft time budget (seconds) for extra attempts.
        """
        self._network = network
        self._attempts = max(1, attempts)
        self._seed = seed
        self._refine_rounds = refine_rounds
        self._time_limit = time_limit

    def plan(self) -> List[DronePlan]:
        """Compute a schedule for every drone.

        Raises:
            PlanningError: If the end zone cannot be reached.
        """
        net = self._network
        if not net.is_reachable():
            raise PlanningError(
                "no path from the start zone to the end zone")
        max_turn = 3 * (len(net.zones) + net.nb_drones) + 10
        attempts = self._attempts
        refine = self._refine_rounds
        if net.nb_drones > self.BIG_FLEET:
            attempts, refine = 1, 0   # keep huge fleets fast

        started = time.monotonic()
        best_plans: Optional[List[DronePlan]] = None
        best_score: Optional[Tuple[int, int]] = None
        for attempt in range(attempts):
            if attempt > 0 and time.monotonic() - started > self._time_limit:
                break
            rng = (None if attempt == 0
                   else random.Random(self._seed + attempt))
            plans = self._plan_once(rng, max_turn, refine)
            score = self._score(plans)
            if best_score is None or score < best_score:
                best_plans, best_score = plans, score
        if best_plans is None:  # pragma: no cover - attempts >= 1
            raise PlanningError("no plan produced")
        return best_plans

    @staticmethod
    def _score(plans: List[DronePlan]) -> Tuple[int, int]:
        arrivals = [p.arrival for p in plans]
        return (max(arrivals), sum(arrivals))

    def _plan_once(self, rng: Optional[random.Random], max_turn: int,
                   refine_rounds: int) -> List[DronePlan]:
        table = ReservationTable()
        search = TimeExpandedSearch(self._network, table, max_turn, rng)
        plans: List[DronePlan] = []
        for drone_id in range(1, self._network.nb_drones + 1):
            plan = search.find(drone_id)
            if plan is None:
                raise PlanningError(
                    f"D{drone_id} cannot reach the end zone within "
                    f"{max_turn} turns")
            table.add(plan)
            plans.append(plan)
        for _ in range(refine_rounds):
            if not self._refine(plans, table, search):
                break
        return plans

    @staticmethod
    def _refine(plans: List[DronePlan], table: ReservationTable,
                search: TimeExpandedSearch) -> bool:
        """Re-plan each drone (latest first); keep strictly better plans."""
        improved = False
        order = sorted(range(len(plans)), key=lambda i: -plans[i].arrival)
        for idx in order:
            old = plans[idx]
            table.remove(old)
            new = search.find(old.drone_id)
            if new is not None and new.arrival < old.arrival:
                plans[idx] = new
                table.add(new)
                improved = True
            else:
                table.add(old)
        return improved
