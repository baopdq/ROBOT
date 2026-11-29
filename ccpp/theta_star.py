"""Multi-target Theta* (any-angle) and A* pathfinders for global backtracking."""

from __future__ import annotations

import heapq
import math
from typing import Dict, Iterable, List, Optional, Set, Tuple

from ccpp.grid import CARDINALS, CellState, Coord


def _is_traversable(known_map: List[List[int]], r: int, c: int) -> bool:
    rows, cols = len(known_map), len(known_map[0])
    if not (0 <= r < rows and 0 <= c < cols):
        return False
    return known_map[r][c] in (CellState.FREE, CellState.COVERED)


def has_traversable_los(known_map: List[List[int]], a: Coord, b: Coord) -> bool:
    """Check if straight line between `a` and `b` stays within known traversable cells."""
    r0, c0 = a
    r1, c1 = b
    dr = r1 - r0
    dc = c1 - c0
    steps = max(abs(dr), abs(dc)) * 3
    if steps == 0:
        return _is_traversable(known_map, r0, c0)

    for i in range(steps + 1):
        t = i / steps
        rf = r0 + dr * t
        cf = c0 + dc * t
        ri = int(round(rf))
        ci = int(round(cf))
        if not _is_traversable(known_map, ri, ci):
            return False
    return True


def _min_target_dist(node: Coord, targets: Iterable[Coord]) -> float:
    r, c = node
    best = float("inf")
    for tr, tc in targets:
        d = math.hypot(r - tr, c - tc)
        if d < best:
            best = d
    return best


def _reconstruct(parent: Dict[Coord, Coord], goal: Coord) -> List[Coord]:
    path: List[Coord] = [goal]
    cur = goal
    while cur in parent and parent[cur] != cur:
        cur = parent[cur]
        path.append(cur)
    path.reverse()
    return path


def multi_target_theta_star(
    known_map: List[List[int]],
    start: Coord,
    targets: Set[Coord],
) -> Optional[List[Coord]]:
    """Find shortest any-angle path from `start` to any cell in `targets` using Multi-target Theta*."""
    if not targets:
        return None
    if start in targets:
        return [start]

    rows, cols = len(known_map), len(known_map[0])
    g_score: Dict[Coord, float] = {start: 0.0}
    parent: Dict[Coord, Coord] = {start: start}
    closed: Set[Coord] = set()

    h0 = _min_target_dist(start, targets)
    open_heap: List[Tuple[float, float, Coord]] = [(h0, 0.0, start)]

    neighbors_8 = [
        (-1, 0), (1, 0), (0, -1), (0, 1),
        (-1, -1), (-1, 1), (1, -1), (1, 1),
    ]

    while open_heap:
        _, g_cur, cur = heapq.heappop(open_heap)
        if cur in closed:
            continue
        if cur in targets:
            return _reconstruct(parent, cur)

        closed.add(cur)
        r, c = cur

        for dr, dc in neighbors_8:
            nr, nc = r + dr, c + dc
            if not (0 <= nr < rows and 0 <= nc < cols):
                continue
            nxt = (nr, nc)
            if nxt in closed:
                continue
            if not _is_traversable(known_map, nr, nc):
                continue
            # Chặn đi chéo cắt góc qua vật cản hoặc ô UNKNOWN (cả 2 ô kề cạnh đều phải đi được)
            if dr != 0 and dc != 0:
                if not (_is_traversable(known_map, r + dr, c) and _is_traversable(known_map, r, c + dc)):
                    continue

            # Điểm cốt lõi của Theta*: kiểm tra xem có thể đi thẳng từ nút cha `p_cur` tới `nxt` không
            p_cur = parent[cur]
            if has_traversable_los(known_map, p_cur, nxt):
                # Đi tắt trực tiếp từ `p_cur` tới `nxt` (any-angle), bỏ qua `cur` để rút ngắn đường
                new_g = g_score[p_cur] + math.hypot(nr - p_cur[0], nc - p_cur[1])
                cand_parent = p_cur
            else:
                # Không thông thoáng -> đi qua `cur` như A* thông thường
                new_g = g_cur + math.hypot(dr, dc)
                cand_parent = cur

            # Trừ sai số dấu phẩy động 1e-9 để tránh cập nhật lặp lại vô ích
            if new_g < g_score.get(nxt, float("inf")) - 1e-9:
                g_score[nxt] = new_g
                parent[nxt] = cand_parent
                f_val = new_g + _min_target_dist(nxt, targets)
                heapq.heappush(open_heap, (f_val, new_g, nxt))

    return None


def waypoints_to_grid_cells(known_map: List[List[int]], waypoints: List[Coord]) -> List[Coord]:
    """Sample discrete traversable grid cells along Theta* any-angle waypoints for animation."""
    if not waypoints:
        return []
    cells: List[Coord] = [waypoints[0]]
    for i in range(len(waypoints) - 1):
        a = waypoints[i]
        b = waypoints[i + 1]
        # Nội suy tuyến tính dọc theo đoạn thẳng nối 2 waypoint của Theta* để robot di chuyển từng bước trên lưới
        steps = max(abs(b[0] - a[0]), abs(b[1] - a[1]))
        if steps == 0:
            continue
        for s in range(1, steps + 1):
            t = s / steps
            r = int(round(a[0] + (b[0] - a[0]) * t))
            c = int(round(a[1] + (b[1] - a[1]) * t))
            if (r, c) != cells[-1] and _is_traversable(known_map, r, c):
                cells.append((r, c))
        if waypoints[i + 1] != cells[-1]:
            cells.append(waypoints[i + 1])
    return cells


def multi_target_astar(
    known_map: List[List[int]],
    start: Coord,
    targets: Set[Coord],
) -> Optional[List[Coord]]:
    """Find shortest 4-connected grid path from `start` to any cell in `targets` using A*."""
    if not targets:
        return None
    if start in targets:
        return [start]

    rows, cols = len(known_map), len(known_map[0])
    g_score: Dict[Coord, int] = {start: 0}
    parent: Dict[Coord, Coord] = {start: start}
    closed: Set[Coord] = set()

    def h_manhattan(node: Coord) -> int:
        return min(abs(node[0] - t[0]) + abs(node[1] - t[1]) for t in targets)

    open_heap: List[Tuple[int, int, Coord]] = [(h_manhattan(start), 0, start)]

    while open_heap:
        _, g_cur, cur = heapq.heappop(open_heap)
        if cur in closed:
            continue
        if cur in targets:
            return _reconstruct(parent, cur)

        closed.add(cur)
        r, c = cur
        for dr, dc in CARDINALS:
            nr, nc = r + dr, c + dc
            if not (0 <= nr < rows and 0 <= nc < cols):
                continue
            nxt = (nr, nc)
            if nxt in closed or not _is_traversable(known_map, nr, nc):
                continue
            new_g = g_cur + 1
            if new_g < g_score.get(nxt, 10**9):
                g_score[nxt] = new_g
                parent[nxt] = cur
                heapq.heappush(open_heap, (new_g + h_manhattan(nxt), new_g, nxt))

    return None
