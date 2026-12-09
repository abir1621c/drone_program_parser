"""Single-pass stack-based parser for custom 3D drone movement scripts."""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple, Union

from .exceptions import ParserSyntaxError
from .obstacles import (
    BBox3D,
    CollisionReport,
    Obstacle3D,
    Point3D,
    find_overlapping_iteration_range,
)
from .stack import CustomStack

# Axis unit vectors: (dx, dy, dz)
# X-axis: Right (+) / Left (-)
# Y-axis: Forward (+) / Backward (-)
# Z-axis: Up (+) / Down (-)
DIRECTION_VECTORS: Dict[str, Point3D] = {
    "R": (1, 0, 0),
    "L": (-1, 0, 0),
    "F": (0, 1, 0),
    "B": (0, -1, 0),
    "U": (0, 0, 1),
    "D": (0, 0, -1),
}


@dataclass(frozen=True)
class MoveOp:
    """Represents a single atomic movement instruction such as `F5` or `U10`."""

    direction: str
    steps: int
    dx: int
    dy: int
    dz: int

    @property
    def label(self) -> str:
        return f"{self.direction}{self.steps}"


@dataclass(frozen=True)
class RepeatOp:
    """Represents a repeated block `k(...)` with precomputed single-iteration summary."""

    multiplier: int
    operations: List["BlockOp"]
    dx: int
    dy: int
    dz: int
    distance: int
    local_bbox: BBox3D


BlockOp = Union[MoveOp, RepeatOp]


@dataclass
class _BlockFrame:
    """Stack frame holding accumulated state for the current nesting level."""

    multiplier: int
    dx: int = 0
    dy: int = 0
    dz: int = 0
    distance: int = 0
    min_x: int = 0
    max_x: int = 0
    min_y: int = 0
    max_y: int = 0
    min_z: int = 0
    max_z: int = 0
    operations: List[BlockOp] = field(default_factory=list)

    def record_move(self, direction: str, steps: int) -> None:
        """Apply a single directional move to this block's local summary."""
        ux, uy, uz = DIRECTION_VECTORS[direction]
        mdx, mdy, mdz = ux * steps, uy * steps, uz * steps

        self.dx += mdx
        self.dy += mdy
        self.dz += mdz
        self.distance += steps

        self.min_x = min(self.min_x, self.dx)
        self.max_x = max(self.max_x, self.dx)
        self.min_y = min(self.min_y, self.dy)
        self.max_y = max(self.max_y, self.dy)
        self.min_z = min(self.min_z, self.dz)
        self.max_z = max(self.max_z, self.dz)

        self.operations.append(MoveOp(direction, steps, mdx, mdy, mdz))

    def merge_child_block(self, child: "_BlockFrame") -> None:
        """Merge a completed inner bracket block into this parent block in O(1) time."""
        k = child.multiplier
        child_bbox: BBox3D = (
            child.min_x,
            child.max_x,
            child.min_y,
            child.max_y,
            child.min_z,
            child.max_z,
        )

        if k > 0:
            # Project the child's single-iteration bounding box across all k repetitions
            # starting from the parent's current relative offset (self.dx, self.dy, self.dz).
            swept_min_x = self.dx + child.min_x + min(0, (k - 1) * child.dx)
            swept_max_x = self.dx + child.max_x + max(0, (k - 1) * child.dx)
            swept_min_y = self.dy + child.min_y + min(0, (k - 1) * child.dy)
            swept_max_y = self.dy + child.max_y + max(0, (k - 1) * child.dy)
            swept_min_z = self.dz + child.min_z + min(0, (k - 1) * child.dz)
            swept_max_z = self.dz + child.max_z + max(0, (k - 1) * child.dz)

            self.min_x = min(self.min_x, swept_min_x)
            self.max_x = max(self.max_x, swept_max_x)
            self.min_y = min(self.min_y, swept_min_y)
            self.max_y = max(self.max_y, swept_max_y)
            self.min_z = min(self.min_z, swept_min_z)
            self.max_z = max(self.max_z, swept_max_z)

        self.dx += child.dx * k
        self.dy += child.dy * k
        self.dz += child.dz * k
        self.distance += child.distance * k

        self.operations.append(
            RepeatOp(
                multiplier=k,
                operations=child.operations,
                dx=child.dx,
                dy=child.dy,
                dz=child.dz,
                distance=child.distance,
                local_bbox=child_bbox,
            )
        )


@dataclass(frozen=True)
class SimulationResult:
    """Final output produced after parsing and simulating a drone flight script."""

    start_position: Point3D
    final_position: Point3D
    total_distance: int
    max_nesting_depth: int
    collision: Optional[CollisionReport] = None

    @property
    def is_safe(self) -> bool:
        """Return True if no obstacle collision occurred along the path."""
        return self.collision is None


class DroneProgramParser:
    """Single-pass O(n) parser for 3D drone movement scripts.

    Supported Syntax:
    - Directional commands: F (Forward +Y), B (Backward -Y),
      R (Right +X), L (Left -X), U (Up +Z), D (Down -Z)
    - Step counts: e.g. `F10`, `R2`, or implicit 1 step like `F`
    - Nested loops: `k( ... )` where `k` is a non-negative integer
    - Comments: `#` through end of line
    """

    def __init__(self, start_position: Point3D = (0, 0, 0)) -> None:
        self.start_position = start_position

    def parse(
        self,
        script: str,
        obstacles: Optional[List[Obstacle3D]] = None,
    ) -> SimulationResult:
        """Parse and simulate `script` in O(n) time using an explicit stack."""
        cleaned = self._strip_comments(script)
        stack: CustomStack[_BlockFrame] = CustomStack()
        stack.push(_BlockFrame(multiplier=1))

        i = 0
        n = len(cleaned)

        while i < n:
            ch = cleaned[i]

            # Skip whitespace or optional commas between commands
            if ch.isspace() or ch == ",":
                i += 1
                continue

            # Reject negative numbers explicitly
            if ch == "-":
                raise ParserSyntaxError("Negative multipliers or step counts are not allowed.", i)

            # Parse integer multiplier for `k(...)`
            if ch.isdigit():
                num_start = i
                while i < n and cleaned[i].isdigit():
                    i += 1
                multiplier = int(cleaned[num_start:i])

                # Skip whitespace between multiplier and '('
                while i < n and cleaned[i].isspace():
                    i += 1

                if i >= n or cleaned[i] != "(":
                    raise ParserSyntaxError(
                        f"Expected '(' after multiplier '{multiplier}'.",
                        i,
                    )
                i += 1  # consume '('
                stack.push(_BlockFrame(multiplier=multiplier))
                continue

            # Opening parenthesis without explicit multiplier defaults to 1(...)
            if ch == "(":
                i += 1
                stack.push(_BlockFrame(multiplier=1))
                continue

            # Closing parenthesis: resolve inner block and merge into parent
            if ch == ")":
                if stack.size <= 1:
                    raise ParserSyntaxError("Unmatched closing parenthesis ')'.", i)
                completed_block = stack.pop()
                stack.peek().merge_child_block(completed_block)
                i += 1
                continue

            # Directional command: F, B, R, L, U, D
            upper_ch = ch.upper()
            if upper_ch in DIRECTION_VECTORS:
                i += 1
                if i < n and cleaned[i] == "-":
                    raise ParserSyntaxError(
                        f"Negative step count is not allowed for command '{upper_ch}'.",
                        i,
                    )

                step_start = i
                while i < n and cleaned[i].isdigit():
                    i += 1

                steps = int(cleaned[step_start:i]) if i > step_start else 1
                stack.peek().record_move(upper_ch, steps)
                continue

            raise ParserSyntaxError(f"Unexpected character '{ch}'.", i)

        if stack.size != 1:
            raise ParserSyntaxError("Unclosed opening parenthesis '(' in flight script.", n)

        root = stack.pop()
        sx, sy, sz = self.start_position
        final_pos: Point3D = (sx + root.dx, sy + root.dy, sz + root.dz)

        collision = None
        if obstacles:
            collision = self._detect_first_collision(
                operations=root.operations,
                origin=self.start_position,
                distance_so_far=0,
                obstacles=obstacles,
            )[0]

        return SimulationResult(
            start_position=self.start_position,
            final_position=final_pos,
            total_distance=root.distance,
            max_nesting_depth=stack.max_depth,
            collision=collision,
        )

    @staticmethod
    def _strip_comments(script: str) -> str:
        """Remove `#` line comments while preserving character offsets cleanly."""
        lines = []
        for line in script.splitlines():
            comment_idx = line.find("#")
            if comment_idx != -1:
                lines.append(line[:comment_idx] + " " * (len(line) - comment_idx))
            else:
                lines.append(line)
        return "\n".join(lines)

    def _detect_first_collision(
        self,
        operations: List[BlockOp],
        origin: Point3D,
        distance_so_far: int,
        obstacles: List[Obstacle3D],
    ) -> Tuple[Optional[CollisionReport], Point3D, int]:
        """Check for obstacle intersections using bounding-box fast-forwarding."""
        cx, cy, cz = origin
        dist = distance_so_far

        for op in operations:
            if isinstance(op, MoveOp):
                next_pos: Point3D = (cx + op.dx, cy + op.dy, cz + op.dz)
                for obs in obstacles:
                    if obs.intersects_segment((cx, cy, cz), next_pos):
                        report = CollisionReport(
                            obstacle_name=obs.name,
                            command=op.label,
                            segment_start=(cx, cy, cz),
                            segment_end=next_pos,
                            distance_at_collision=dist + op.steps,
                        )
                        return report, next_pos, dist + op.steps
                cx, cy, cz = next_pos
                dist += op.steps

            elif isinstance(op, RepeatOp):
                if op.multiplier == 0:
                    continue

                overlap_range = find_overlapping_iteration_range(
                    origin=(cx, cy, cz),
                    net_delta=(op.dx, op.dy, op.dz),
                    local_bbox=op.local_bbox,
                    multiplier=op.multiplier,
                    obstacles=obstacles,
                )

                if overlap_range is None:
                    # Safe to skip all iterations in O(1) time
                    cx += op.dx * op.multiplier
                    cy += op.dy * op.multiplier
                    cz += op.dz * op.multiplier
                    dist += op.distance * op.multiplier
                    continue

                first_hit_iter, last_hit_iter = overlap_range

                # Fast-forward safely up to `first_hit_iter`
                cx += op.dx * first_hit_iter
                cy += op.dy * first_hit_iter
                cz += op.dz * first_hit_iter
                dist += op.distance * first_hit_iter

                # Inspect only the candidate iterations that intersect an obstacle box
                for _ in range(first_hit_iter, last_hit_iter + 1):
                    report, (cx, cy, cz), dist = self._detect_first_collision(
                        operations=op.operations,
                        origin=(cx, cy, cz),
                        distance_so_far=dist,
                        obstacles=obstacles,
                    )
                    if report is not None:
                        return report, (cx, cy, cz), dist

                # Fast-forward remaining safe iterations after `last_hit_iter`
                remaining = op.multiplier - (last_hit_iter + 1)
                cx += op.dx * remaining
                cy += op.dy * remaining
                cz += op.dz * remaining
                dist += op.distance * remaining

        return None, (cx, cy, cz), dist
