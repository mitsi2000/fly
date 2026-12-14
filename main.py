"""Entry point of the Fly-in drone routing simulator."""

from __future__ import annotations

import argparse
import sys
import time
from typing import Optional, Sequence

from display import TerminalRenderer
from map_parser import MapParser, ParseError
from planner import PlanningError, RoutePlanner
from simulation import Simulation, SimulationError


class FlyInApp:
    """Command line application tying parser, planner, engine and display."""

    def __init__(self) -> None:
        """Build the argument parser."""
        self._cli = argparse.ArgumentParser(
            description="Route a fleet of drones through a network of "
                        "zones in as few turns as possible.")
        self._cli.add_argument("map_file", help="path of the map file")
        self._cli.add_argument(
            "--color", choices=["auto", "always", "never"], default="auto",
            help="colour mode (default: auto = only on a terminal)")
        self._cli.add_argument(
            "--verbose", action="store_true",
            help="also show the legend and the state after every turn")
        self._cli.add_argument(
            "--delay", type=float, default=0.0,
            help="seconds to wait between turns (animation)")
        self._cli.add_argument(
            "--attempts", type=int, default=24,
            help="max randomised planning attempts (default: 24)")
        self._cli.add_argument(
            "--seed", type=int, default=0,
            help="random seed, for reproducible results")
        self._cli.add_argument(
            "--time-limit", type=float, default=10.0,
            help="soft time budget in seconds for extra attempts")

    def run(self, argv: Optional[Sequence[str]] = None) -> int:
        """Run the application.

        Args:
            argv: Command line arguments (defaults to sys.argv).

        Returns:
            Process exit code.
        """
        args = self._cli.parse_args(argv)
        try:
            network = MapParser().parse_file(args.map_file)
            planner = RoutePlanner(network, attempts=args.attempts,
                                   seed=args.seed,
                                   time_limit=args.time_limit)
            plans = planner.plan()
            result = Simulation(network, plans).run()
        except (ParseError, PlanningError, SimulationError) as exc:
            print(f"Error: {exc}", file=sys.stderr)
            return 1

        use_color = (args.color == "always"
                     or (args.color == "auto" and sys.stdout.isatty()))
        renderer = TerminalRenderer(network, use_color)
        if args.verbose:
            print(renderer.format_legend())
            print()
        for record in result.records:
            print(renderer.format_turn(record))
            if args.verbose:
                print(renderer.format_state(record))
            sys.stdout.flush()
            if args.delay > 0:
                time.sleep(args.delay)
        print(file=sys.stderr)
        print(renderer.format_summary(result), file=sys.stderr)
        return 0


def main() -> None:
    """Program entry point."""
    try:
        code = FlyInApp().run()
    except KeyboardInterrupt:
        code = 130
    sys.exit(code)


if __name__ == "__main__":
    main()
