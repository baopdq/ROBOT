"""Baseline CCPP planners: BA* (Boustrophedon + A*) and STC (Spanning Tree Coverage)."""

from __future__ import annotations

import time
from typing import Dict, List, Optional, Set, Tuple

from ccpp.grid import (
    CARDINALS,
    EAST,
    NORTH,
    SOUTH,
    WEST,
    CellState,
    Coord,
    GridMap,
    SimulationResult,
    SimulationStep,
    add_coord,
)
from ccpp.sensors import SensorMode, sense_environment
from ccpp.theta_star import multi_target_astar


def _frontier_targets(known_map: List[List[int]]) -> Set[Coord]:
    rows, cols = len(known_map), len(known_map[0])
    targets: Set[Coord] = set()
    for r in range(rows):
        for c in range(cols):
            if known_map[r][c] != CellState.FREE:
                continue
            for dr, dc in CARDINALS:
                nr, nc = r + dr, c + dc
                if 0 <= nr < rows and 0 <= nc < cols and known_map[nr][nc] == CellState.COVERED:
                    targets.add((r, c))
                    break
    return targets


class BAStarPlanner:
    """BA* (Viet et al., 2013): Boustrophedon motions + A* backtracking."""

    def __init__(self, sensor_mode: SensorMode = "LOS", sensor_radius: int = 5) -> None:
        self.sensor_mode: SensorMode = sensor_mode
        self.sensor_radius: int = sensor_radius
        self.name: str = "BA*"

    def run(self, env: GridMap) -> SimulationResult:
        t0 = time.perf_counter()
        known_map: List[List[int]] = [
            [int(CellState.UNKNOWN) for _ in range(env.cols)] for _ in range(env.rows)
        ]
        pos: Coord = env.start
        known_map[pos[0]][pos[1]] = int(CellState.COVERED)
        init_rev = sense_environment(env, known_map, pos, self.sensor_radius, self.sensor_mode)

        heading: Coord = NORTH
        priority = (NORTH, SOUTH, EAST, WEST)

        steps: List[SimulationStep] = [
            SimulationStep(
                pos=pos,
                heading=heading,
                mode="coverage",
                revealed=[[pos[0], pos[1], int(CellState.COVERED)]] + init_rev,
            )
        ]

        path_length = 0.0
        grid_steps = 0
        turns = 0
        backtrackings = 0
        max_iters = env.rows * env.cols * 8

        for _ in range(max_iters):
            chosen: Optional[Coord] = None
            # BA* fixed-priority boustrophedon order: N -> S -> E -> W
            for d in priority:
                nr, nc = add_coord(pos, d)
                if 0 <= nr < env.rows and 0 <= nc < env.cols and known_map[nr][nc] == CellState.FREE:
                    chosen = d
                    break

            if chosen is not None:
                if chosen != heading:
                    turns += 1
                    heading = chosen
                pos = add_coord(pos, heading)
                known_map[pos[0]][pos[1]] = int(CellState.COVERED)
                rev = sense_environment(env, known_map, pos, self.sensor_radius, self.sensor_mode)
                path_length += 1.0
                grid_steps += 1
                steps.append(SimulationStep(pos=pos, heading=heading, mode="coverage", revealed=rev))
            else:
                targets = _frontier_targets(known_map)
                if not targets:
                    break
                astar_path = multi_target_astar(known_map, pos, targets)
                if not astar_path or len(astar_path) < 2:
                    break
                backtrackings += 1
                for idx, nxt in enumerate(astar_path[1:]):
                    d = (nxt[0] - pos[0], nxt[1] - pos[1])
                    if d != heading:
                        turns += 1
                        heading = d
                    pos = nxt
                    known_map[pos[0]][pos[1]] = int(CellState.COVERED)
                    rev = sense_environment(env, known_map, pos, self.sensor_radius, self.sensor_mode)
                    path_length += 1.0
                    grid_steps += 1
                    steps.append(
                        SimulationStep(
                            pos=pos,
                            heading=heading,
                            mode="backtrack",
                            revealed=rev,
                            theta_path=astar_path if idx == 0 else None,
                        )
                    )

        elapsed_ms = (time.perf_counter() - t0) * 1000.0
        reachable = env.reachable_free_cells()
        covered_count = sum(1 for (r, c) in reachable if known_map[r][c] == CellState.COVERED)
        total_reachable = len(reachable)

        return SimulationResult(
            algorithm=self.name,
            map_name=env.name,
            rows=env.rows,
            cols=env.cols,
            start=env.start,
            sensor_radius=self.sensor_radius,
            coverage_ratio=covered_count / total_reachable if total_reachable else 1.0,
            covered_count=covered_count,
            total_reachable=total_reachable,
            path_length=path_length,
            grid_steps=grid_steps,
            turns=turns,
            backtrackings=backtrackings,
            holes_detected=0,
            elapsed_ms=elapsed_ms,
            steps=steps,
            grid=env.grid,
        )


class STCPlanner:
    """STC (Spanning Tree Coverage) on 2x2 mega-cells with A* fallback for 1-cell corridors."""

    def __init__(self, sensor_mode: SensorMode = "LOS", sensor_radius: int = 5) -> None:
        self.sensor_mode: SensorMode = sensor_mode
        self.sensor_radius: int = sensor_radius
        self.name: str = "STC"

    @staticmethod
    def _mega_of(pos: Coord) -> Coord:
        return (pos[0] // 2, pos[1] // 2)

    @staticmethod
    def _mega_is_free(known_map: List[List[int]], mr: int, mc: int) -> bool:
        rows, cols = len(known_map), len(known_map[0])
        r0, c0 = mr * 2, mc * 2
        if r0 < 0 or c0 < 0 or r0 + 1 >= rows or c0 + 1 >= cols:
            return False
        for dr in (0, 1):
            for dc in (0, 1):
                if known_map[r0 + dr][c0 + dc] not in (CellState.FREE, CellState.COVERED):
                    return False
        return True

    def run(self, env: GridMap) -> SimulationResult:
        t0 = time.perf_counter()
        known_map: List[List[int]] = [
            [int(CellState.UNKNOWN) for _ in range(env.cols)] for _ in range(env.rows)
        ]
        pos: Coord = env.start
        known_map[pos[0]][pos[1]] = int(CellState.COVERED)
        init_rev = sense_environment(env, known_map, pos, self.sensor_radius, self.sensor_mode)
        heading: Coord = EAST

        steps: List[SimulationStep] = [
            SimulationStep(
                pos=pos,
                heading=heading,
                mode="coverage",
                revealed=[[pos[0], pos[1], int(CellState.COVERED)]] + init_rev,
            )
        ]

        path_length = 0.0
        grid_steps = 0
        turns = 0
        backtrackings = 0

        # Online STC-inspired right-hand wall/mega-cell circumnavigation + A* fallback
        visited_mega: Set[Coord] = {self._mega_of(pos)}
        max_iters = env.rows * env.cols * 8

        for _ in range(max_iters):
            cur_mega = self._mega_of(pos)
            visited_mega.add(cur_mega)

            # Prefer staying inside current 2x2 mega-cell or entering an unvisited free neighbor cell
            # following counter-clockwise right-hand rule: Right -> Forward -> Left -> Back
            r_dir = (heading[1], -heading[0])
            l_dir = (-heading[1], heading[0])
            b_dir = (-heading[0], -heading[1])

            chosen: Optional[Coord] = None
            # 1. Try uncovered cells in current mega-cell first (local 2x2 loop)
            for d in (r_dir, heading, l_dir, b_dir):
                nr, nc = add_coord(pos, d)
                if 0 <= nr < env.rows and 0 <= nc < env.cols and known_map[nr][nc] == CellState.FREE:
                    if self._mega_of((nr, nc)) == cur_mega:
                        chosen = d
                        break

            # 2. Otherwise move to an adjacent uncovered free cell (preferring unvisited mega-cell)
            if chosen is None:
                for d in (r_dir, heading, l_dir, b_dir):
                    nr, nc = add_coord(pos, d)
                    if 0 <= nr < env.rows and 0 <= nc < env.cols and known_map[nr][nc] == CellState.FREE:
                        if self._mega_of((nr, nc)) not in visited_mega:
                            chosen = d
                            break
                if chosen is None:
                    for d in (r_dir, heading, l_dir, b_dir):
                        nr, nc = add_coord(pos, d)
                        if 0 <= nr < env.rows and 0 <= nc < env.cols and known_map[nr][nc] == CellState.FREE:
                            chosen = d
                            break

            if chosen is not None:
                if chosen != heading:
                    turns += 1
                    heading = chosen
                pos = add_coord(pos, heading)
                known_map[pos[0]][pos[1]] = int(CellState.COVERED)
                rev = sense_environment(env, known_map, pos, self.sensor_radius, self.sensor_mode)
                path_length += 1.0
                grid_steps += 1
                steps.append(SimulationStep(pos=pos, heading=heading, mode="coverage", revealed=rev))
            else:
                targets = _frontier_targets(known_map)
                if not targets:
                    break
                astar_path = multi_target_astar(known_map, pos, targets)
                if not astar_path or len(astar_path) < 2:
                    break
                backtrackings += 1
                for idx, nxt in enumerate(astar_path[1:]):
                    d = (nxt[0] - pos[0], nxt[1] - pos[1])
                    if d != heading:
                        turns += 1
                        heading = d
                    pos = nxt
                    known_map[pos[0]][pos[1]] = int(CellState.COVERED)
                    rev = sense_environment(env, known_map, pos, self.sensor_radius, self.sensor_mode)
                    path_length += 1.0
                    grid_steps += 1
                    steps.append(
                        SimulationStep(
                            pos=pos,
                            heading=heading,
                            mode="backtrack",
                            revealed=rev,
                            theta_path=astar_path if idx == 0 else None,
                        )
                    )

        elapsed_ms = (time.perf_counter() - t0) * 1000.0
        reachable = env.reachable_free_cells()
        covered_count = sum(1 for (r, c) in reachable if known_map[r][c] == CellState.COVERED)
        total_reachable = len(reachable)

        return SimulationResult(
            algorithm=self.name,
            map_name=env.name,
            rows=env.rows,
            cols=env.cols,
            start=env.start,
            sensor_radius=self.sensor_radius,
            coverage_ratio=covered_count / total_reachable if total_reachable else 1.0,
            covered_count=covered_count,
            total_reachable=total_reachable,
            path_length=path_length,
            grid_steps=grid_steps,
            turns=turns,
            backtrackings=backtrackings,
            holes_detected=0,
            elapsed_ms=elapsed_ms,
            steps=steps,
            grid=env.grid,
        )
