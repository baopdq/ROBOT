"""Local sensor models: Line-of-Sight (LOS) with occlusion and Occlusion-Free (OFS)."""

from __future__ import annotations

from typing import List, Literal, Tuple

from ccpp.grid import CellState, Coord, GridMap

SensorMode = Literal["LOS", "OFS"]


def has_line_of_sight(true_grid: List[List[int]], a: Coord, b: Coord) -> bool:
    """Check whether cell b is visible from cell a without obstacle occlusion.

    Uses a supercover-style grid traversal from the center of cell `a` to the
    center of cell `b`. Intermediate obstacle cells block visibility, while the
    target obstacle cell `b` itself remains observable.
    """
    r0, c0 = a
    r1, c1 = b
    dr = r1 - r0
    dc = c1 - c0
    # Lấy mật độ mẫu gấp đôi khoảng cách Chebyshev để không bỏ sót ô nào trên tia nhìn
    steps = max(abs(dr), abs(dc)) * 2
    if steps == 0:
        return True

    for i in range(1, steps):
        t = i / steps
        rf = r0 + dr * t
        cf = c0 + dc * t
        ri = int(round(rf))
        ci = int(round(cf))
        # Bỏ qua ô xuất phát và chính ô đích (vật cản ở ô đích vẫn được phép nhìn thấy)
        if (ri, ci) == a or (ri, ci) == b:
            continue
        if true_grid[ri][ci] == 1:
            return False

        # Xử lý trường hợp tia đi đúng qua mép/góc giữa các ô (tọa độ lẻ .5) để tránh nhìn xuyên góc tường
        if abs(rf - round(rf)) == 0.5 or abs(cf - round(cf)) == 0.5:
            r_floor = int(rf // 1)
            c_floor = int(cf // 1)
            if 0 <= r_floor < len(true_grid) and 0 <= c_floor < len(true_grid[0]):
                if (r_floor, c_floor) not in (a, b) and true_grid[r_floor][c_floor] == 1:
                    return False
    return True


def sense_environment(
    env: GridMap,
    known_map: List[List[int]],
    pos: Coord,
    radius: int,
    mode: SensorMode = "LOS",
) -> List[List[int]]:
    """Reveal cells within circular sensor radius `radius` using LOS or OFS.

    Returns a list of newly revealed `[r, c, state]` entries.
    Never overwrites already COVERED cells.
    """
    r0, c0 = pos
    r2 = radius * radius
    revealed: List[List[int]] = []

    r_min = max(0, r0 - radius)
    r_max = min(env.rows - 1, r0 + radius)
    c_min = max(0, c0 - radius)
    c_max = min(env.cols - 1, c0 + radius)

    for r in range(r_min, r_max + 1):
        dr = r - r0
        for c in range(c_min, c_max + 1):
            dc = c - c0
            # Chỉ quét các ô nằm trong hình tròn bán kính `radius` (dr^2 + dc^2 <= radius^2)
            if dr * dr + dc * dc > r2:
                continue
            # Chỉ cập nhật ô chưa biết; không ghi đè ô đã FREE/COVERED/OBSTACLE
            if known_map[r][c] != CellState.UNKNOWN:
                continue
            # Với chế độ LOS, kiểm tra tia nhìn có bị vật cản che khuất hay không
            if mode == "LOS" and (r, c) != pos:
                if not has_line_of_sight(env.grid, pos, (r, c)):
                    continue

            state = CellState.OBSTACLE if env.grid[r][c] == 1 else CellState.FREE
            known_map[r][c] = int(state)
            revealed.append([r, c, int(state)])

    return revealed
