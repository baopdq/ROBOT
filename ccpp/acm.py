"""Adaptive Coverage Motion (ACM) planner with LOS/OFS sensors, Hole Detection, and Multi-target Theta*."""

from __future__ import annotations

import math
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
    turn_back,
    turn_left,
    turn_right,
)
from ccpp.hole_detection import detect_hole
from ccpp.sensors import SensorMode, sense_environment
from ccpp.theta_star import multi_target_astar, multi_target_theta_star, waypoints_to_grid_cells


class ACMPlanner:
    """Online Complete Coverage Path Planning using Adaptive Coverage Motion (ACM)."""

    def __init__(self, sensor_mode: SensorMode = "LOS", sensor_radius: int = 5) -> None:
        self.sensor_mode: SensorMode = sensor_mode
        self.sensor_radius: int = sensor_radius
        self.name: str = f"ACM-{sensor_mode}"

    @staticmethod
    def _straight_coverage_length(known_map: List[List[int]], pos: Coord, d: Coord) -> int:
        """Compute observable straight-line coverage length l_t(d) from `pos` along `d`."""
        rows, cols = len(known_map), len(known_map[0])
        length = 0
        r, c = pos[0] + d[0], pos[1] + d[1]
        while 0 <= r < rows and 0 <= c < cols and known_map[r][c] == CellState.FREE:
            length += 1
            r += d[0]
            c += d[1]
        return length

    @staticmethod
    def _frontier_targets(known_map: List[List[int]]) -> Set[Coord]:
        """Find all known FREE cells adjacent to at least one COVERED cell."""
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

    def _choose_initial_heading(self, known_map: List[List[int]], pos: Coord) -> Coord:
        best_d = EAST
        best_len = -1
        for d in (EAST, SOUTH, WEST, NORTH):
            l = self._straight_coverage_length(known_map, pos, d)
            if l > best_len:
                best_len = l
                best_d = d
        return best_d

    def _cover_hole_locally(
        self,
        env: GridMap,
        known_map: List[List[int]],
        pos: Coord,
        heading: Coord,
        hole_cells: List[Coord],
        steps: List[SimulationStep],
    ) -> Tuple[Coord, Coord, float, int, int]:
        """Cover all cells in a verified hole `hole_cells` locally, minimizing turns."""
        hole_set: Set[Coord] = set(hole_cells)
        path_len = 0.0
        grid_steps = 0
        turns = 0
        first_step = True

        while hole_set:
            # Remove already covered cells if any
            hole_set = {c for c in hole_set if known_map[c[0]][c[1]] == CellState.FREE}
            if not hole_set:
                break

            # Ưu tiên đi thẳng; nếu phải rẽ thì chọn hướng có đoạn thẳng liên tiếp dài nhất trong hole_set
            ordered_dirs = [heading, turn_left(heading), turn_right(heading), turn_back(heading)]
            next_dir: Optional[Coord] = None
            best_len = -1
            for d in ordered_dirs:
                cand = add_coord(pos, d)
                if cand in hole_set:
                    if d == heading:
                        next_dir = d
                        break
                    # Đếm số ô thẳng liên tiếp nằm trong hốc theo hướng d để giảm số lần quay đầu
                    run = 0
                    cur = cand
                    while cur in hole_set:
                        run += 1
                        cur = add_coord(cur, d)
                    if run > best_len:
                        best_len = run
                        next_dir = d

            if next_dir is not None:
                nxt = add_coord(pos, next_dir)
                if next_dir != heading:
                    turns += 1
                heading = next_dir
                pos = nxt
                known_map[pos[0]][pos[1]] = CellState.COVERED
                hole_set.discard(pos)
                revealed = sense_environment(env, known_map, pos, self.sensor_radius, self.sensor_mode)
                path_len += 1.0
                grid_steps += 1
                steps.append(
                    SimulationStep(
                        pos=pos,
                        heading=heading,
                        mode="hole_coverage",
                        revealed=revealed,
                        hole_cells=hole_cells if first_step else None,
                    )
                )
                first_step = False
            else:
                # Local A* inside known traversable cells to reach remaining hole cell
                sub_path = multi_target_astar(known_map, pos, hole_set)
                if not sub_path or len(sub_path) < 2:
                    break
                for nxt in sub_path[1:]:
                    d = (nxt[0] - pos[0], nxt[1] - pos[1])
                    if d != heading:
                        turns += 1
                        heading = d
                    pos = nxt
                    known_map[pos[0]][pos[1]] = CellState.COVERED
                    hole_set.discard(pos)
                    revealed = sense_environment(env, known_map, pos, self.sensor_radius, self.sensor_mode)
                    path_len += 1.0
                    grid_steps += 1
                    steps.append(
                        SimulationStep(
                            pos=pos,
                            heading=heading,
                            mode="hole_coverage",
                            revealed=revealed,
                            hole_cells=hole_cells if first_step else None,
                        )
                    )
                    first_step = False

        return pos, heading, path_len, grid_steps, turns

    def run(self, env: GridMap) -> SimulationResult:
        t0 = time.perf_counter()

        known_map: List[List[int]] = [
            [int(CellState.UNKNOWN) for _ in range(env.cols)] for _ in range(env.rows)
        ]
        pos: Coord = env.start
        known_map[pos[0]][pos[1]] = int(CellState.COVERED)
        initial_revealed = sense_environment(env, known_map, pos, self.sensor_radius, self.sensor_mode)
        heading: Coord = self._choose_initial_heading(known_map, pos)

        steps: List[SimulationStep] = [
            SimulationStep(
                pos=pos,
                heading=heading,
                mode="coverage",
                revealed=[[pos[0], pos[1], int(CellState.COVERED)]] + initial_revealed,
            )
        ]

        path_length = 0.0
        grid_steps = 0
        turns = 0
        backtrackings = 0
        holes_detected = 0
        max_iters = env.rows * env.cols * 8

        for _ in range(max_iters):
            # Available adjacent uncovered free directions
            adj_free: List[Coord] = []
            for d in (heading, turn_left(heading), turn_right(heading), turn_back(heading)):
                nr, nc = add_coord(pos, d)
                if 0 <= nr < env.rows and 0 <= nc < env.cols and known_map[nr][nc] == CellState.FREE:
                    adj_free.append(d)

            if adj_free:
                # Lựa chọn / duy trì hướng đi thích nghi (Adaptive Coverage Motion)
                if heading in adj_free:
                    # Ô phía trước vẫn trống -> tiếp tục đi thẳng để tối thiểu hóa số lần rẽ
                    chosen_dir = heading
                    planned_turn: Optional[Coord] = None
                else:
                    # Phía trước bị chặn/đã phủ -> chọn hướng kề có độ dài bao phủ thẳng l_t(d) lớn nhất
                    best_d = adj_free[0]
                    best_len = -1
                    for d in adj_free:
                        l = self._straight_coverage_length(known_map, pos, d)
                        if l > best_len:
                            best_len = l
                            best_d = d
                    chosen_dir = best_d
                    planned_turn = chosen_dir

                # Ưu tiên phát hiện và phủ ngay hốc kín (nếu có) trước khi thực hiện bước đi chuẩn
                hole = detect_hole(known_map, pos, heading, planned_turn, self.sensor_radius)
                if hole is not None:
                    _, hole_cells = hole
                    holes_detected += 1
                    pos, heading, h_len, h_steps, h_turns = self._cover_hole_locally(
                        env, known_map, pos, heading, hole_cells, steps
                    )
                    path_length += h_len
                    grid_steps += h_steps
                    turns += h_turns
                    continue

                # Standard 1-cell coverage step
                if chosen_dir != heading:
                    turns += 1
                    heading = chosen_dir
                pos = add_coord(pos, heading)
                known_map[pos[0]][pos[1]] = int(CellState.COVERED)
                revealed = sense_environment(env, known_map, pos, self.sensor_radius, self.sensor_mode)
                path_length += 1.0
                grid_steps += 1
                steps.append(
                    SimulationStep(
                        pos=pos,
                        heading=heading,
                        mode="coverage",
                        revealed=revealed,
                    )
                )
            else:
                # Không còn ô trống kề cạnh -> Quay lui toàn cục bằng Multi-target Theta*
                targets = self._frontier_targets(known_map)
                if not targets:
                    break
                waypoints = multi_target_theta_star(known_map, pos, targets)
                if not waypoints or len(waypoints) < 2:
                    break

                backtrackings += 1
                # Cộng dồn độ dài Euclid theo các đoạn thẳng any-angle và số lần chuyển hướng
                for i in range(len(waypoints) - 1):
                    path_length += math.hypot(
                        waypoints[i + 1][0] - waypoints[i][0],
                        waypoints[i + 1][1] - waypoints[i][1],
                    )
                turns += max(1, len(waypoints) - 1)

                bt_cells = waypoints_to_grid_cells(known_map, waypoints)
                for idx, nxt in enumerate(bt_cells[1:]):
                    dr = nxt[0] - pos[0]
                    dc = nxt[1] - pos[1]
                    # Chiếu vector bước nhảy (dr, dc) về 1 trong 4 hướng chính (N/E/S/W) để cập nhật heading hiển thị
                    if abs(dr) + abs(dc) == 1:
                        heading = (dr, dc)
                    elif dr != 0 or dc != 0:
                        heading = (0 if abs(dc) >= abs(dr) else (1 if dr > 0 else -1),
                                   (1 if dc > 0 else -1) if abs(dc) >= abs(dr) else 0)
                    pos = nxt
                    known_map[pos[0]][pos[1]] = int(CellState.COVERED)
                    revealed = sense_environment(env, known_map, pos, self.sensor_radius, self.sensor_mode)
                    grid_steps += 1
                    steps.append(
                        SimulationStep(
                            pos=pos,
                            heading=heading,
                            mode="backtrack",
                            revealed=revealed,
                            theta_path=waypoints if idx == 0 else None,
                        )
                    )

        elapsed_ms = (time.perf_counter() - t0) * 1000.0
        reachable = env.reachable_free_cells()
        covered_count = sum(1 for (r, c) in reachable if known_map[r][c] == CellState.COVERED)
        total_reachable = len(reachable)
        coverage_ratio = covered_count / total_reachable if total_reachable > 0 else 1.0

        return SimulationResult(
            algorithm=self.name,
            map_name=env.name,
            rows=env.rows,
            cols=env.cols,
            start=env.start,
            sensor_radius=self.sensor_radius,
            coverage_ratio=coverage_ratio,
            covered_count=covered_count,
            total_reachable=total_reachable,
            path_length=path_length,
            grid_steps=grid_steps,
            turns=turns,
            backtrackings=backtrackings,
            holes_detected=holes_detected,
            elapsed_ms=elapsed_ms,
            steps=steps,
            grid=env.grid,
        )
