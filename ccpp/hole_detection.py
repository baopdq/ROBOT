"""Hole detection via 4-configuration trigger, gate raycast, and bounded local BFS."""

from __future__ import annotations

from collections import deque
from typing import List, Optional, Set, Tuple

from ccpp.grid import CARDINALS, CellState, Coord, add_coord, turn_left, turn_right


def _cell_state(known_map: List[List[int]], c: Coord) -> int:
    r, col = c
    if 0 <= r < len(known_map) and 0 <= col < len(known_map[0]):
        return known_map[r][col]
    return CellState.OBSTACLE


def _verify_hole_from_seed(
    known_map: List[List[int]],
    robot_pos: Coord,
    heading: Coord,
    seed: Coord,
    side_dir: Coord,
    radius: int,
) -> Optional[Tuple[Coord, List[Coord]]]:
    """Cast gate ray parallel to `heading` from `seed` and verify bounded hole via BFS.

    Returns `(seed, ordered_hole_cells)` if a fully observable, bounded hole is found;
    otherwise returns `None`.
    """
    # Step 1: Cast ray parallel to F within sensor radius (i^2 + 1 <= radius^2)
    gate: List[Coord] = []
    max_i = int((max(0, radius * radius - 1)) ** 0.5)
    found_wall = False

    for i in range(max_i + 1):
        cand = (seed[0] + i * heading[0], seed[1] + i * heading[1])
        st = _cell_state(known_map, cand)
        if st == CellState.FREE:
            gate.append(cand)
        elif st in (CellState.OBSTACLE, CellState.COVERED):
            found_wall = True
            break
        else:
            # UNKNOWN along gate -> hole boundary is not fully observable
            return None

    if not found_wall or not gate:
        return None

    gate_set: Set[Coord] = set(gate)
    # Cells on the robot's main-corridor side parallel to the gate must not be crossed
    main_side_barrier: Set[Coord] = {
        (g[0] - side_dir[0], g[1] - side_dir[1]) for g in gate
    }
    main_side_barrier.add(robot_pos)

    # Step 2: Bounded BFS from gate cells into the hole interior
    visited: Set[Coord] = set(gate_set)
    q: deque[Coord] = deque(gate)
    max_hole_cells = max(12, int(3.2 * radius * radius))

    while q:
        cur = q.popleft()
        if len(visited) > max_hole_cells:
            return None
        for dr, dc in CARDINALS:
            nxt = (cur[0] + dr, cur[1] + dc)
            if nxt in visited or nxt in main_side_barrier:
                continue
            st = _cell_state(known_map, nxt)
            if st == CellState.UNKNOWN:
                # Open to unexplored space -> not a verified closed hole
                return None
            if st == CellState.FREE:
                visited.add(nxt)
                q.append(nxt)

    # Order cells starting from seed for clean local coverage
    ordered = sorted(
        visited,
        key=lambda p: (abs(p[0] - seed[0]) + abs(p[1] - seed[1]), p[0], p[1]),
    )
    return seed, ordered


def detect_hole(
    known_map: List[List[int]],
    pos: Coord,
    heading: Coord,
    planned_turn: Optional[Coord],
    radius: int,
) -> Optional[Tuple[Coord, List[Coord]]]:
    """Check the 4 local configurations (a-d) for a verified bounded hole.

    Configurations:
      (a) Forward mode, Left candidate: c_L1 is FREE, c_L1B is OBSTACLE/COVERED
      (b) Forward mode, Right candidate: c_R1 is FREE, c_R1B is OBSTACLE/COVERED
      (c) Turning R (F blocked/covered), Left candidate c_L1 is FREE
      (d) Turning L (F blocked/covered), Right candidate c_R1 is FREE
    """
    left = turn_left(heading)
    right = turn_right(heading)

    c_f1 = add_coord(pos, heading)
    c_l1 = add_coord(pos, left)
    c_r1 = add_coord(pos, right)
    c_l1b = (c_l1[0] - heading[0], c_l1[1] - heading[1])
    c_r1b = (c_r1[0] - heading[0], c_r1[1] - heading[1])

    f_free = _cell_state(known_map, c_f1) == CellState.FREE

    candidates: List[Tuple[Coord, Coord]] = []
    if f_free:
        # (a) Left candidate in forward mode
        if (
            _cell_state(known_map, c_l1) == CellState.FREE
            and _cell_state(known_map, c_l1b) in (CellState.OBSTACLE, CellState.COVERED)
        ):
            candidates.append((c_l1, left))
        # (b) Right candidate in forward mode
        if (
            _cell_state(known_map, c_r1) == CellState.FREE
            and _cell_state(known_map, c_r1b) in (CellState.OBSTACLE, CellState.COVERED)
        ):
            candidates.append((c_r1, right))
    else:
        # (c) Turning R -> check Left candidate
        if planned_turn == right and _cell_state(known_map, c_l1) == CellState.FREE:
            candidates.append((c_l1, left))
        # (d) Turning L -> check Right candidate
        if planned_turn == left and _cell_state(known_map, c_r1) == CellState.FREE:
            candidates.append((c_r1, right))

    for seed, side_dir in candidates:
        res = _verify_hole_from_seed(known_map, pos, heading, seed, side_dir, radius)
        if res is not None:
            return res
    return None
