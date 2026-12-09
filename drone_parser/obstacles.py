"""3D No-Fly Zone (Obstacle) definitions and bounding-box collision detection.

Optimization Overview:
When a flight script contains huge loops like `1000000(F5 R2)`, checking every
single move step-by-step would take O(k * n) time. Instead, we compute the
3D axis-aligned bounding box (AABB) of a single block iteration, project that
box across all `k` repetitions, and check if the swept volume intersects any
obstacle:
- If there is NO overlap, all `k` iterations are skipped in O(1) time.
- If there IS overlap, we compute the exact iteration index range that enters
  the obstacle zone and inspect only those iterations.
"""

from __future__ import annotations

from dataclasses import dataclass
import json
import math
from pathlib import Path
from typing import List, Optional, Tuple

Point3D = Tuple[int, int, int]
BBox3D = Tuple[int, int, int, int, int, int]  # (min_x, max_x, min_y, max_y, min_z, max_z)


@dataclass(frozen=True)
class Obstacle3D:
    """Represents a 3D axis-aligned rectangular no-fly zone."""

    name: str
    min_x: int
    max_x: int
    min_y: int
    max_y: int
    min_z: int
    max_z: int

    def __post_init__(self) -> None:
        if self.min_x > self.max_x or self.min_y > self.max_y or self.min_z > self.max_z:
            raise ValueError(f"Invalid bounds for obstacle '{self.name}': min cannot exceed max.")

    def intersects_bbox(self, bbox: BBox3D) -> bool:
        """Return True if this obstacle overlaps with the given 3D bounding box."""
        b_min_x, b_max_x, b_min_y, b_max_y, b_min_z, b_max_z = bbox
        return (
            self.min_x <= b_max_x
            and self.max_x >= b_min_x
            and self.min_y <= b_max_y
            and self.max_y >= b_min_y
            and self.min_z <= b_max_z
            and self.max_z >= b_min_z
        )

    def intersects_segment(self, start: Point3D, end: Point3D) -> bool:
        """Return True if an axis-aligned movement segment intersects this obstacle."""
        seg_bbox: BBox3D = (
            min(start[0], end[0]),
            max(start[0], end[0]),
            min(start[1], end[1]),
            max(start[1], end[1]),
            min(start[2], end[2]),
            max(start[2], end[2]),
        )
        return self.intersects_bbox(seg_bbox)


@dataclass(frozen=True)
class CollisionReport:
    """Details of the first obstacle collision encountered along a flight path."""

    obstacle_name: str
    command: str
    segment_start: Point3D
    segment_end: Point3D
    distance_at_collision: int


def load_obstacles_from_json(file_path: str | Path) -> List[Obstacle3D]:
    """Load a list of 3D obstacles from a JSON file."""
    raw_data = json.loads(Path(file_path).read_text(encoding="utf-8"))
    obstacles: List[Obstacle3D] = []
    for entry in raw_data.get("obstacles", []):
        obstacles.append(
            Obstacle3D(
                name=entry["name"],
                min_x=int(entry["min_x"]),
                max_x=int(entry["max_x"]),
                min_y=int(entry["min_y"]),
                max_y=int(entry["max_y"]),
                min_z=int(entry["min_z"]),
                max_z=int(entry["max_z"]),
            )
        )
    return obstacles


def _axis_overlap_iterations(
    start_coord: int,
    delta: int,
    local_min: int,
    local_max: int,
    obs_min: int,
    obs_max: int,
    count: int,
) -> Optional[Tuple[int, int]]:
    """Compute [first_iter, last_iter] in [0, count - 1] overlapping [obs_min, obs_max]."""
    if delta == 0:
        if start_coord + local_min <= obs_max and start_coord + local_max >= obs_min:
            return (0, count - 1)
        return None

    if delta > 0:
        low = math.ceil((obs_min - start_coord - local_max) / delta)
        high = math.floor((obs_max - start_coord - local_min) / delta)
    else:
        low = math.ceil((obs_max - start_coord - local_min) / delta)
        high = math.floor((obs_min - start_coord - local_max) / delta)

    low = max(0, low)
    high = min(count - 1, high)
    if low > high:
        return None
    return (low, high)


def find_overlapping_iteration_range(
    origin: Point3D,
    net_delta: Point3D,
    local_bbox: BBox3D,
    multiplier: int,
    obstacles: List[Obstacle3D],
) -> Optional[Tuple[int, int]]:
    """Find the narrowest [start_iter, end_iter] across `multiplier` loops that hits any obstacle."""
    if multiplier <= 0 or not obstacles:
        return None

    ox, oy, oz = origin
    dx, dy, dz = net_delta
    l_min_x, l_max_x, l_min_y, l_max_y, l_min_z, l_max_z = local_bbox

    # Swept bounding box covering all `multiplier` iterations simultaneously.
    swept_bbox: BBox3D = (
        ox + l_min_x + min(0, (multiplier - 1) * dx),
        ox + l_max_x + max(0, (multiplier - 1) * dx),
        oy + l_min_y + min(0, (multiplier - 1) * dy),
        oy + l_max_y + max(0, (multiplier - 1) * dy),
        oz + l_min_z + min(0, (multiplier - 1) * dz),
        oz + l_max_z + max(0, (multiplier - 1) * dz),
    )

    candidate_obstacles = [obs for obs in obstacles if obs.intersects_bbox(swept_bbox)]
    if not candidate_obstacles:
        # O(1) fast-forward: none of the `multiplier` repetitions can touch any obstacle.
        return None

    earliest_iter: Optional[int] = None
    latest_iter: Optional[int] = None

    for obs in candidate_obstacles:
        rx = _axis_overlap_iterations(ox, dx, l_min_x, l_max_x, obs.min_x, obs.max_x, multiplier)
        if rx is None:
            continue
        ry = _axis_overlap_iterations(oy, dy, l_min_y, l_max_y, obs.min_y, obs.max_y, multiplier)
        if ry is None:
            continue
        rz = _axis_overlap_iterations(oz, dz, l_min_z, l_max_z, obs.min_z, obs.max_z, multiplier)
        if rz is None:
            continue

        start_i = max(rx[0], ry[0], rz[0])
        end_i = min(rx[1], ry[1], rz[1])
        if start_i <= end_i:
            earliest_iter = start_i if earliest_iter is None else min(earliest_iter, start_i)
            latest_iter = end_i if latest_iter is None else max(latest_iter, end_i)

    if earliest_iter is None or latest_iter is None:
        return None
    return (earliest_iter, latest_iter)
