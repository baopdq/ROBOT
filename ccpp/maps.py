"""Benchmark 2D grid environments: E1–E4 (40x40 typical) and G1–G4 (20 maps)."""

from __future__ import annotations

import random
from collections import deque
from typing import Dict, List, Tuple

from ccpp.grid import CARDINALS, Coord, GridMap


def _empty_walled_grid(rows: int = 40, cols: int = 40) -> List[List[int]]:
    grid = [[0 for _ in range(cols)] for _ in range(rows)]
    for r in range(rows):
        grid[r][0] = 1
        grid[r][cols - 1] = 1
    for c in range(cols):
        grid[0][c] = 1
        grid[rows - 1][c] = 1
    return grid


def _fill_rect(grid: List[List[int]], r0: int, c0: int, h: int, w: int) -> None:
    rows, cols = len(grid), len(grid[0])
    for r in range(max(1, r0), min(rows - 1, r0 + h)):
        for c in range(max(1, c0), min(cols - 1, c0 + w)):
            grid[r][c] = 1


def _add_l_shape(grid: List[List[int]], r0: int, c0: int, h: int, w: int, t: int = 2, flip_h: bool = False, flip_v: bool = False) -> None:
    v_col = c0 + w - t if flip_h else c0
    h_row = r0 if flip_v else r0 + h - t
    _fill_rect(grid, r0, v_col, h, t)
    _fill_rect(grid, h_row, c0, t, w)


def _add_t_shape(grid: List[List[int]], r0: int, c0: int, h: int, w: int, t: int = 2, upright: bool = True) -> None:
    bar_r = r0 if upright else r0 + h - t
    _fill_rect(grid, bar_r, c0, t, w)
    _fill_rect(grid, r0, c0 + w // 2 - t // 2, h, t)


def _add_u_shape(grid: List[List[int]], r0: int, c0: int, h: int, w: int, t: int = 2, opening: str = "top") -> None:
    if opening != "top":
        _fill_rect(grid, r0, c0, t, w)
    if opening != "bottom":
        _fill_rect(grid, r0 + h - t, c0, t, w)
    if opening != "left":
        _fill_rect(grid, r0, c0, h, t)
    if opening != "right":
        _fill_rect(grid, r0, c0 + w - t, h, t)


def _add_staircase(grid: List[List[int]], r0: int, c0: int, steps: int, step_h: int = 2, step_w: int = 3) -> None:
    for i in range(steps):
        _fill_rect(grid, r0 + i * step_h, c0 + i * step_w, step_h + 1, step_w + 1)


def _ensure_single_component(grid: List[List[int]], start: Coord) -> Coord:
    """Ensure all free cells are reachable from `start` by sealing disconnected pockets."""
    rows, cols = len(grid), len(grid[0])
    if grid[start[0]][start[1]] == 1:
        grid[start[0]][start[1]] = 0

    visited = {start}
    q = deque([start])
    while q:
        r, c = q.popleft()
        for dr, dc in CARDINALS:
            nr, nc = r + dr, c + dc
            if 0 <= nr < rows and 0 <= nc < cols and grid[nr][nc] == 0 and (nr, nc) not in visited:
                visited.add((nr, nc))
                q.append((nr, nc))

    for r in range(1, rows - 1):
        for c in range(1, cols - 1):
            if grid[r][c] == 0 and (r, c) not in visited:
                grid[r][c] = 1
    return start


def build_e1() -> GridMap:
    """E1 (40x40): Large open regions with sparse obstacles."""
    g = _empty_walled_grid(40, 40)
    _fill_rect(g, 8, 9, 5, 6)
    _fill_rect(g, 10, 26, 6, 4)
    _fill_rect(g, 23, 14, 5, 5)
    _fill_rect(g, 25, 28, 4, 5)
    _fill_rect(g, 16, 19, 3, 3)
    start = _ensure_single_component(g, (2, 2))
    return GridMap("E1", g, start, "40x40 open regions with sparse obstacles", group="E")


def build_e2() -> GridMap:
    """E2 (40x40): Concave L, T, and staircase obstacles."""
    g = _empty_walled_grid(40, 40)
    _add_l_shape(g, 6, 6, 9, 9, t=2, flip_h=False, flip_v=False)
    _add_t_shape(g, 6, 22, 8, 10, t=2, upright=True)
    _add_staircase(g, 19, 7, steps=4, step_h=2, step_w=3)
    _add_l_shape(g, 22, 24, 10, 9, t=2, flip_h=True, flip_v=True)
    _add_t_shape(g, 16, 18, 6, 6, t=2, upright=False)
    start = _ensure_single_component(g, (2, 2))
    return GridMap("E2", g, start, "40x40 concave L/T/staircase obstacles", group="E")


def build_e3() -> GridMap:
    """E3 (40x40): U/C shapes, narrow corridors, dead ends, hole-prone pockets."""
    g = _empty_walled_grid(40, 40)
    # Left U-shaped chambers and corridors
    _add_u_shape(g, 5, 5, 10, 9, t=2, opening="right")
    _add_u_shape(g, 20, 5, 11, 9, t=2, opening="top")
    # Central corridor walls with narrow openings
    _fill_rect(g, 1, 17, 16, 2)
    _fill_rect(g, 20, 17, 18, 2)
    # Right C-shapes and dead-end pockets
    _add_u_shape(g, 5, 23, 9, 11, t=2, opening="left")
    _add_u_shape(g, 18, 23, 10, 11, t=2, opening="bottom")
    _fill_rect(g, 31, 21, 3, 14)
    start = _ensure_single_component(g, (2, 2))
    return GridMap("E3", g, start, "40x40 U/C shapes, narrow corridors & dead ends", group="E")


def build_e4() -> GridMap:
    """E4 (40x40): Mixed obstacles, open areas, narrow corridors, multi-chamber pockets."""
    g = _empty_walled_grid(40, 40)
    # Top-left pocket + narrow entrance
    _add_u_shape(g, 4, 4, 9, 10, t=2, opening="bottom")
    # Open top-right with sparse blocks
    _fill_rect(g, 6, 24, 4, 4)
    _fill_rect(g, 12, 30, 5, 4)
    # Central corridor divider
    _fill_rect(g, 16, 4, 2, 22)
    _fill_rect(g, 16, 29, 2, 10)
    # Bottom-left staircase + L-shape
    _add_staircase(g, 22, 5, steps=3, step_h=2, step_w=3)
    _add_l_shape(g, 22, 19, 10, 7, t=2, flip_h=True, flip_v=False)
    # Bottom-right chamber
    _add_u_shape(g, 23, 29, 11, 8, t=2, opening="left")
    start = _ensure_single_component(g, (2, 2))
    return GridMap("E4", g, start, "40x40 mixed open areas, corridors & local pockets", group="E")


def _build_g1_map(idx: int) -> GridMap:
    rng = random.Random(1000 + idx)
    g = _empty_walled_grid(40, 40)
    for _ in range(5 + idx):
        h = rng.randint(3, 6)
        w = rng.randint(3, 6)
        r0 = rng.randint(4, 38 - h)
        c0 = rng.randint(4, 38 - w)
        _fill_rect(g, r0, c0, h, w)
    start = _ensure_single_component(g, (2, 2))
    return GridMap(f"G1_{idx}", g, start, f"G1.{idx}: Open/sparse benchmark", group="G1")


def _build_g2_map(idx: int) -> GridMap:
    rng = random.Random(2000 + idx)
    g = _empty_walled_grid(40, 40)
    for k in range(4):
        r0 = 4 + (k // 2) * 16 + rng.randint(0, 3)
        c0 = 4 + (k % 2) * 16 + rng.randint(0, 3)
        choice = (idx + k) % 3
        if choice == 0:
            _add_l_shape(g, r0, c0, 9, 9, t=2, flip_h=bool(k % 2), flip_v=bool(idx % 2))
        elif choice == 1:
            _add_t_shape(g, r0, c0, 8, 10, t=2, upright=bool((idx + k) % 2))
        else:
            _add_staircase(g, r0, c0, steps=3, step_h=2, step_w=3)
    start = _ensure_single_component(g, (2, 2))
    return GridMap(f"G2_{idx}", g, start, f"G2.{idx}: Concave L/T/staircase benchmark", group="G2")


def _build_g3_map(idx: int) -> GridMap:
    rng = random.Random(3000 + idx)
    g = _empty_walled_grid(40, 40)
    openings = ["top", "bottom", "left", "right"]
    for k in range(4):
        r0 = 4 + (k // 2) * 17 + rng.randint(0, 2)
        c0 = 4 + (k % 2) * 17 + rng.randint(0, 2)
        _add_u_shape(g, r0, c0, 10, 10, t=2, opening=openings[(idx + k) % 4])
    # Corridor divider
    _fill_rect(g, 19, 3, 2, 12)
    _fill_rect(g, 19, 25, 2, 12)
    start = _ensure_single_component(g, (2, 2))
    return GridMap(f"G3_{idx}", g, start, f"G3.{idx}: U/C shapes, corridors & dead ends", group="G3")


def _build_g4_map(idx: int) -> GridMap:
    rng = random.Random(4000 + idx)
    g = _empty_walled_grid(40, 40)
    _add_u_shape(g, 5, 5, 9, 9, t=2, opening=["right", "bottom", "top", "left"][idx % 4])
    _add_l_shape(g, 5, 24, 9, 10, t=2, flip_h=True, flip_v=bool(idx % 2))
    _add_staircase(g, 20, 6, steps=3, step_h=2, step_w=3)
    _add_t_shape(g, 21, 22, 9, 10, t=2, upright=bool(idx % 2))
    for _ in range(3):
        r0 = rng.randint(14, 24)
        c0 = rng.randint(14, 24)
        _fill_rect(g, r0, c0, 2, 3)
    start = _ensure_single_component(g, (2, 2))
    return GridMap(f"G4_{idx}", g, start, f"G4.{idx}: Mixed high-complexity benchmark", group="G4")


def get_all_maps() -> Dict[str, GridMap]:
    """Return dictionary of all 24 benchmark maps (E1–E4 and G1_1–G4_5)."""
    maps: Dict[str, GridMap] = {
        "E1": build_e1(),
        "E2": build_e2(),
        "E3": build_e3(),
        "E4": build_e4(),
    }
    for i in range(1, 6):
        m1 = _build_g1_map(i)
        maps[m1.name] = m1
    for i in range(1, 6):
        m2 = _build_g2_map(i)
        maps[m2.name] = m2
    for i in range(1, 6):
        m3 = _build_g3_map(i)
        maps[m3.name] = m3
    for i in range(1, 6):
        m4 = _build_g4_map(i)
        maps[m4.name] = m4
    return maps


def get_map(name: str) -> GridMap:
    maps = get_all_maps()
    if name not in maps:
        raise KeyError(f"Unknown map '{name}'. Available: {list(maps.keys())}")
    return maps[name]
