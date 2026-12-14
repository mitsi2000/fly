"""Unit tests: parser errors, planner results and engine validation."""

from __future__ import annotations

import os
import unittest
from typing import List

from map_parser import MapParser, ParseError
from models import Network
from planner import DronePlan, Move, PlanningError, RoutePlanner
from simulation import Simulation, SimulationError, SimulationResult

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def solve(text: str) -> SimulationResult:
    """Parse, plan and simulate a map given as text."""
    network = MapParser().parse_text(text)
    plans = RoutePlanner(network, attempts=4).plan()
    return Simulation(network, plans).run()


def load(name: str) -> Network:
    """Load one of the maps shipped in the maps/ folder."""
    return MapParser().parse_file(os.path.join(ROOT, "maps", name))


class ParserTests(unittest.TestCase):
    """Invalid inputs must raise ParseError with a clear message."""

    def assert_error(self, text: str, fragment: str) -> None:
        """Check that parsing fails and mentions `fragment`."""
        with self.assertRaises(ParseError) as ctx:
            MapParser().parse_text(text)
        self.assertIn(fragment, str(ctx.exception))

    def test_valid_map(self) -> None:
        net = load("example.txt")
        self.assertEqual(net.nb_drones, 5)
        self.assertEqual(len(net.zones), 7)

    def test_empty_file(self) -> None:
        self.assert_error("", "nb_drones")

    def test_bad_drone_count(self) -> None:
        self.assert_error("nb_drones: 0\n", "positive integer")
        self.assert_error("nb_drones: abc\n", "positive integer")

    def test_first_line_must_be_drones(self) -> None:
        self.assert_error("start_hub: a 0 0\n", "first line")

    def test_error_has_line_number(self) -> None:
        self.assert_error("nb_drones: 1\nstart_hub: a 0 x\n", "line 2")

    def test_invalid_zone_type(self) -> None:
        self.assert_error(
            "nb_drones: 1\nstart_hub: a 0 0 [zone=lava]\n", "zone type")

    def test_invalid_capacity(self) -> None:
        self.assert_error(
            "nb_drones: 1\nhub: a 0 0 [max_drones=-2]\n", "max_drones")

    def test_duplicate_zone(self) -> None:
        self.assert_error(
            "nb_drones: 1\nstart_hub: a 0 0\nhub: a 1 1\n", "duplicate")

    def test_dash_in_zone_name(self) -> None:
        self.assert_error("nb_drones: 1\nstart_hub: a-b 0 0\n", "name")

    def test_unknown_zone_in_connection(self) -> None:
        self.assert_error(
            "nb_drones: 1\nstart_hub: a 0 0\nconnection: a-z\n", "undefined")

    def test_duplicate_connection(self) -> None:
        text = ("nb_drones: 1\nstart_hub: a 0 0\nend_hub: b 1 0\n"
                "connection: a-b\nconnection: b-a\n")
        self.assert_error(text, "duplicate")

    def test_missing_end(self) -> None:
        self.assert_error("nb_drones: 1\nstart_hub: a 0 0\n", "end_hub")

    def test_two_starts(self) -> None:
        self.assert_error(
            "nb_drones: 1\nstart_hub: a 0 0\nstart_hub: b 1 0\n", "only one")

    def test_malformed_metadata(self) -> None:
        self.assert_error(
            "nb_drones: 1\nstart_hub: a 0 0 [color=red\n", "metadata")

    def test_capacity_ignored_on_start_and_end(self) -> None:
        text = ("nb_drones: 3\nstart_hub: a 0 0 [max_drones=1]\n"
                "end_hub: b 1 0 [max_drones=1]\nconnection: a-b "
                "[max_link_capacity=3]\n")
        self.assertEqual(solve(text).total_turns, 1)

    def test_comments_and_blank_lines(self) -> None:
        text = ("# hi\nnb_drones: 1  # one\n\nstart_hub: a 0 0\n"
                "end_hub: b 1 0 # end\nconnection: a-b\n")
        self.assertEqual(solve(text).total_turns, 1)


class PlannerTests(unittest.TestCase):
    """The planner must produce valid, short schedules."""

    def test_linear(self) -> None:
        net = load("easy_linear.txt")
        result = Simulation(net, RoutePlanner(net).plan()).run()
        self.assertLessEqual(result.total_turns, 6)

    def test_fork(self) -> None:
        net = load("easy_fork.txt")
        result = Simulation(net, RoutePlanner(net).plan()).run()
        self.assertLessEqual(result.total_turns, 8)

    def test_priority(self) -> None:
        net = load("medium_priority.txt")
        result = Simulation(net, RoutePlanner(net).plan()).run()
        self.assertLessEqual(result.total_turns, 12)

    def test_deadend(self) -> None:
        net = load("medium_deadend.txt")
        result = Simulation(net, RoutePlanner(net).plan()).run()
        self.assertLessEqual(result.total_turns, 12)

    def test_hard(self) -> None:
        net = load("hard_capacity.txt")
        result = Simulation(net, RoutePlanner(net).plan()).run()
        self.assertLessEqual(result.total_turns, 35)

    def test_restricted_takes_two_turns(self) -> None:
        text = ("nb_drones: 1\nstart_hub: a 0 0\n"
                "end_hub: b 1 0 [zone=restricted]\nconnection: a-b\n")
        result = solve(text)
        self.assertEqual(result.total_turns, 2)
        self.assertEqual(
            [m.target for _, r in
             [(0, rec) for rec in result.records] for _, m in r.moves],
            ["a-b", "b"])

    def test_blocked_is_never_used(self) -> None:
        text = ("nb_drones: 1\nstart_hub: a 0 0\nhub: x 1 0 [zone=blocked]\n"
                "end_hub: b 2 0\nconnection: a-x\nconnection: x-b\n")
        with self.assertRaises(PlanningError):
            solve(text)

    def test_many_drones(self) -> None:
        text = ("nb_drones: 300\nstart_hub: a 0 0\nhub: m 1 0 "
                "[max_drones=5]\nend_hub: b 2 0\n"
                "connection: a-m [max_link_capacity=5]\n"
                "connection: m-b [max_link_capacity=5]\n")
        self.assertEqual(solve(text).total_turns, 61)


class SimulationTests(unittest.TestCase):
    """The engine must reject illegal plans."""

    def setUp(self) -> None:
        self.net = MapParser().parse_text(
            "nb_drones: 2\nstart_hub: s 0 0\nhub: m 1 0\n"
            "end_hub: e 2 0\nconnection: s-m\nconnection: m-e\n")

    @staticmethod
    def plan(drone_id: int, moves: List[Move]) -> DronePlan:
        return DronePlan(drone_id, moves, [], [], 0)

    def test_zone_capacity_violation(self) -> None:
        plans = [self.plan(1, [Move(1, "m", False), Move(2, "e", False)]),
                 self.plan(2, [Move(1, "m", False), Move(2, "e", False)])]
        with self.assertRaises(SimulationError):
            Simulation(self.net, plans).run()

    def test_non_adjacent_move(self) -> None:
        plans = [self.plan(1, [Move(1, "e", False)]),
                 self.plan(2, [Move(2, "m", False), Move(3, "e", False)])]
        with self.assertRaises(SimulationError):
            Simulation(self.net, plans).run()

    def test_valid_plan(self) -> None:
        plans = [self.plan(1, [Move(1, "m", False), Move(2, "e", False)]),
                 self.plan(2, [Move(2, "m", False), Move(3, "e", False)])]
        self.assertEqual(Simulation(self.net, plans).run().total_turns, 3)


if __name__ == "__main__":
    unittest.main()
