"""2D occupancy grid, robot motion primitives, and simulation metrics."""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass, field
from enum import IntEnum
from typing import Dict, List, Optional, Set, Tuple

Coord = Tuple[int, int]


class CellState(IntEnum):
    """Cell states in the robot's internal occupancy map."""

    UNKNOWN = -1
    FREE = 0
    OBSTACLE = 1
    COVERED = 2


NORTH: Coord = (-1, 0)
EAST: Coord = (0, 1)
SOUTH: Coord = (1, 0)
WEST: Coord = (0, -1)

CARDINALS: Tuple[Coord, ...] = (NORTH, EAST, SOUTH, WEST)

_LEFT_MAP: Dict[Coord, Coord] = {
    NORTH: WEST,
    WEST: SOUTH,
    SOUTH: EAST,
    EAST: NORTH,
}

_RIGHT_MAP: Dict[Coord, Coord] = {
    NORTH: EAST,
    EAST: SOUTH,
    SOUTH: WEST,
    WEST: NORTH,
}

_BACK_MAP: Dict[Coord, Coord] = {
    NORTH: SOUTH,
    SOUTH: NORTH,
    EAST: WEST,
    WEST: EAST,
}

_DIR_NAMES: Dict[Coord, str] = {
    NORTH: "N",
    EAST: "E",
    SOUTH: "S",
    WEST: "W",
}


def turn_left(d: Coord) -> Coord:
    return _LEFT_MAP[d]


def turn_right(d: Coord) -> Coord:
    return _RIGHT_MAP[d]


def turn_back(d: Coord) -> Coord:
    return _BACK_MAP[d]


def direction_name(d: Coord) -> str:
    return _DIR_NAMES.get(d, "?")


def add_coord(a: Coord, b: Coord) -> Coord:
    return (a[0] + b[0], a[1] + b[1])


@dataclass
class GridMap:
    """Ground-truth 2D grid environment with outer obstacle boundary."""

    name: str
    grid: List[List[int]]
    start: Coord
    description: str = ""
    group: str = ""

    @property
    def rows(self) -> int:
        return len(self.grid)

    @property
    def cols(self) -> int:
        return len(self.grid[0]) if self.grid else 0

    def in_bounds(self, r: int, c: int) -> bool:
        return 0 <= r < self.rows and 0 <= c < self.cols

    def is_free(self, r: int, c: int) -> bool:
        return self.in_bounds(r, c) and self.grid[r][c] == 0

    def reachable_free_cells(self, start: Optional[Coord] = None) -> Set[Coord]:
        """Return all free cells reachable from start via 4-connected motion."""
        src = start or self.start
        if not self.is_free(*src):
            return set()
        visited: Set[Coord] = {src}
        q: deque[Coord] = deque([src])
        while q:
            r, c = q.popleft()
            for dr, dc in CARDINALS:
                nr, nc = r + dr, c + dc
                if self.is_free(nr, nc) and (nr, nc) not in visited:
                    visited.add((nr, nc))
                    q.append((nr, nc))
        return visited


@dataclass
class SimulationStep:
    """Single simulation step for playback and path analysis."""

    pos: Coord
    heading: Coord
    mode: str  # "coverage" | "hole_coverage" | "backtrack"
    revealed: List[List[int]] = field(default_factory=list)  # [[r, c, state], ...]
    theta_path: Optional[List[Coord]] = None
    hole_cells: Optional[List[Coord]] = None

    def to_dict(self) -> dict:
        d = {
            "pos": [self.pos[0], self.pos[1]],
            "heading": [self.heading[0], self.heading[1]],
            "mode": self.mode,
            "revealed": self.revealed,
        }
        if self.theta_path is not None:
            d["theta_path"] = [[p[0], p[1]] for p in self.theta_path]
        if self.hole_cells is not None:
            d["hole_cells"] = [[p[0], p[1]] for p in self.hole_cells]
        return d


@dataclass
class SimulationResult:
    """Complete CCPP simulation output and performance metrics."""

    algorithm: str
    map_name: str
    rows: int
    cols: int
    start: Coord
    sensor_radius: int
    coverage_ratio: float
    covered_count: int
    total_reachable: int
    path_length: float
    grid_steps: int
    turns: int
    backtrackings: int
    holes_detected: int
    elapsed_ms: float
    steps: List[SimulationStep]
    grid: List[List[int]]

    def summary_dict(self) -> dict:
        return {
            "algorithm": self.algorithm,
            "map_name": self.map_name,
            "rows": self.rows,
            "cols": self.cols,
            "start": [self.start[0], self.start[1]],
            "sensor_radius": self.sensor_radius,
            "coverage_ratio": round(self.coverage_ratio, 6),
            "coverage_percent": round(self.coverage_ratio * 100.0, 2),
            "covered_count": self.covered_count,
            "total_reachable": self.total_reachable,
            "path_length": round(self.path_length, 3),
            "grid_steps": self.grid_steps,
            "turns": self.turns,
            "backtrackings": self.backtrackings,
            "holes_detected": self.holes_detected,
            "elapsed_ms": round(self.elapsed_ms, 3),
        }

    def to_dict(self) -> dict:
        data = self.summary_dict()
        data["grid"] = self.grid
        data["steps"] = [s.to_dict() for s in self.steps]
        return data
