"""CLI entry point for the Drone Program Parser."""

from __future__ import annotations

import argparse
from pathlib import Path
import time
from typing import List, Optional

from drone_parser import (
    DroneParserError,
    DroneProgramParser,
    Obstacle3D,
    SimulationResult,
    load_obstacles_from_json,
)


def parse_start_coords(raw: str) -> tuple[int, int, int]:
    """Parse a comma-separated `x,y,z` coordinate string."""
    parts = [p.strip() for p in raw.split(",")]
    if len(parts) != 3:
        raise ValueError("Start coordinates must be in `x,y,z` format (e.g., `0,0,0`).")
    return (int(parts[0]), int(parts[1]), int(parts[2]))


def print_result(script: str, result: SimulationResult, elapsed_ms: float) -> None:
    """Format and display simulation results cleanly."""
    preview = script.strip().replace("\n", " ")
    if len(preview) > 65:
        preview = preview[:62] + "..."

    print("-" * 60)
    print(f"Input Script       : {preview}")
    print(f"Start Position     : {result.start_position}")
    print(f"Final 3D Position  : {result.final_position}")
    print(f"Total Distance     : {result.total_distance} units")
    print(f"Max Stack Depth    : {result.max_nesting_depth}")
    print(f"Execution Time     : {elapsed_ms:.3f} ms")

    if result.collision is not None:
        c = result.collision
        print(
            f"Obstacle Status    : COLLISION with '{c.obstacle_name}' "
            f"during '{c.command}' ({c.segment_start} -> {c.segment_end}) "
            f"at distance {c.distance_at_collision}"
        )
    else:
        print("Obstacle Status    : CLEAR (No collisions)")
    print("-" * 60)


def run_demo() -> None:
    """Run built-in demonstration scenarios showcasing key parser capabilities."""
    print("=== Drone Program Parser: Built-in Demonstration ===\n")

    scenarios: List[tuple[str, str, Optional[List[Obstacle3D]]]] = [
        (
            "1. Nested Patrol Loop (Displacement vs. Distance)",
            "U10 2(F5 3(R2 L2) B5)",
            None,
        ),
        (
            "2. High-Multiplier Stress Test (1,000,000 Repetitions in O(n))",
            "1000000(F5 R2)",
            None,
        ),
        (
            "3. 3D Obstacle / No-Fly Zone Collision Detection",
            "U15 100(F10)",
            [
                Obstacle3D(
                    name="Radio Tower Zone",
                    min_x=-5,
                    max_x=5,
                    min_y=245,
                    max_y=260,
                    min_z=0,
                    max_z=40,
                )
            ],
        ),
    ]

    parser = DroneProgramParser()
    for title, script, obstacles in scenarios:
        print(title)
        t0 = time.perf_counter()
        result = parser.parse(script, obstacles=obstacles)
        elapsed_ms = (time.perf_counter() - t0) * 1000
        print_result(script, result, elapsed_ms)
        print()


def interactive_mode(parser: DroneProgramParser, obstacles: Optional[List[Obstacle3D]]) -> None:
    """Prompt the user for flight scripts in an interactive terminal loop."""
    print("=== Drone Program Parser (Interactive Mode) ===")
    print("Commands: F/B (Y-axis), R/L (X-axis), U/D (Z-axis), k(...) for loops.")
    print("Example : U10 2(F5 3(R2 L2) B5)")
    print("Type 'exit' or 'quit' to stop.\n")

    while True:
        try:
            raw_script = input("flight> ").strip()
        except (EOFError, KeyboardInterrupt):
            print("\nExiting.")
            break

        if not raw_script:
            continue
        if raw_script.lower() in {"exit", "quit"}:
            break

        try:
            t0 = time.perf_counter()
            result = parser.parse(raw_script, obstacles=obstacles)
            elapsed_ms = (time.perf_counter() - t0) * 1000
            print_result(raw_script, result, elapsed_ms)
        except DroneParserError as exc:
            print(f"[Error] {exc}")


def main() -> None:
    arg_parser = argparse.ArgumentParser(
        description="Simulate 3D drone movement and distance from custom flight scripts."
    )
    arg_parser.add_argument(
        "-s",
        "--script",
        type=str,
        help="Inline flight instruction string (e.g., 'U10 2(F5 R2)').",
    )
    arg_parser.add_argument(
        "-f",
        "--file",
        type=Path,
        help="Path to a text file containing drone movement instructions.",
    )
    arg_parser.add_argument(
        "-o",
        "--obstacles",
        type=Path,
        help="Path to a JSON file defining 3D no-fly zone obstacles.",
    )
    arg_parser.add_argument(
        "--start",
        type=str,
        default="0,0,0",
        help="Starting 3D coordinates as 'x,y,z' (default: 0,0,0).",
    )
    arg_parser.add_argument(
        "--demo",
        action="store_true",
        help="Run built-in demo scenarios.",
    )

    args = arg_parser.parse_args()

    if args.demo:
        run_demo()
        return

    try:
        start_pos = parse_start_coords(args.start)
        obstacles = load_obstacles_from_json(args.obstacles) if args.obstacles else None
    except (ValueError, OSError) as exc:
        print(f"[Configuration Error] {exc}")
        return

    parser = DroneProgramParser(start_position=start_pos)

    if args.script is not None:
        script = args.script
    elif args.file is not None:
        script = args.file.read_text(encoding="utf-8")
    else:
        interactive_mode(parser, obstacles)
        return

    try:
        t0 = time.perf_counter()
        result = parser.parse(script, obstacles=obstacles)
        elapsed_ms = (time.perf_counter() - t0) * 1000
        print_result(script, result, elapsed_ms)
    except DroneParserError as exc:
        print(f"[Error] {exc}")


if __name__ == "__main__":
    main()
