"""
2D Inflated-Grid A* Global Path Planner with Line-of-Sight Smoothing (Theta*-style).
"""

import heapq
import math
from typing import Dict, List, Optional, Tuple

import cv2
import numpy as np


def world_to_grid(x: float, y: float, origin: List[float], resolution: float, height: int) -> Tuple[int, int]:
    col = int(math.floor((x - origin[0]) / resolution))
    row = (height - 1) - int(math.floor((y - origin[1]) / resolution))
    return row, col


def grid_to_world(row: int, col: int, origin: List[float], resolution: float, height: int) -> Tuple[float, float]:
    x = origin[0] + (col + 0.5) * resolution
    y = origin[1] + ((height - 1 - row) + 0.5) * resolution
    return x, y


def inflate_occupancy_grid(grid_pgm: np.ndarray, resolution: float, inflation_radius_m: float) -> np.ndarray:
    """Return boolean blocked mask (True = blocked/inflated) from PGM uint8 grid."""
    occ = (grid_pgm < 127).astype(np.uint8)
    rad_px = max(1, int(math.ceil(inflation_radius_m / max(1e-4, resolution))))
    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * rad_px + 1, 2 * rad_px + 1))
    inflated = cv2.dilate(occ, kernel)
    return inflated > 0


def _nearest_free_cell(blocked: np.ndarray, row: int, col: int, max_radius: int = 25) -> Optional[Tuple[int, int]]:
    h, w = blocked.shape
    row = max(0, min(h - 1, row))
    col = max(0, min(w - 1, col))
    if not blocked[row, col]:
        return row, col
    for r in range(1, max_radius + 1):
        for dr in range(-r, r + 1):
            for dc in (-r, r) if abs(dr) < r else range(-r, r + 1):
                nr, nc = row + dr, col + dc
                if 0 <= nr < h and 0 <= nc < w and not blocked[nr, nc]:
                    return nr, nc
    return None


def _line_of_sight_free(blocked: np.ndarray, p0: Tuple[int, int], p1: Tuple[int, int]) -> bool:
    r0, c0 = p0
    r1, c1 = p1
    steps = max(abs(r1 - r0), abs(c1 - c0))
    if steps == 0:
        return not blocked[r0, c0]
    for i in range(steps + 1):
        t = i / float(steps)
        r = int(round(r0 + t * (r1 - r0)))
        c = int(round(c0 + t * (c1 - c0)))
        if blocked[r, c]:
            return False
    return True


def _smooth_grid_path(blocked: np.ndarray, cells: List[Tuple[int, int]]) -> List[Tuple[int, int]]:
    if len(cells) <= 2:
        return cells
    smoothed = [cells[0]]
    idx = 0
    while idx < len(cells) - 1:
        next_idx = len(cells) - 1
        while next_idx > idx + 1:
            if _line_of_sight_free(blocked, cells[idx], cells[next_idx]):
                break
            next_idx -= 1
        smoothed.append(cells[next_idx])
        idx = next_idx
    return smoothed


def plan_global_path(
    grid_pgm: Optional[np.ndarray],
    map_meta: Optional[Dict],
    start_xy: Tuple[float, float],
    goal_xy: Tuple[float, float],
    inflation_radius_m: float = 0.45,
    extra_obstacles_world: Optional[np.ndarray] = None,
) -> Optional[List[Tuple[float, float]]]:
    """
    Plan a collision-free smoothed 2D path [[x, y], ...] from start_xy to goal_xy.
    Falls back to straight-line path if no occupancy grid is loaded yet.
    """
    if grid_pgm is None or map_meta is None:
        return [start_xy, goal_xy]

    res = float(map_meta.get("resolution", 0.05))
    origin = map_meta.get("origin", [0.0, 0.0, 0.0])
    h, w = grid_pgm.shape

    work_grid = grid_pgm.copy()
    if extra_obstacles_world is not None and len(extra_obstacles_world) > 0:
        obs = np.asarray(extra_obstacles_world, dtype=np.float32).reshape(-1, 2)
        cols = np.floor((obs[:, 0] - origin[0]) / res).astype(np.int32)
        rows = (h - 1) - np.floor((obs[:, 1] - origin[1]) / res).astype(np.int32)
        valid = (cols >= 0) & (cols < w) & (rows >= 0) & (rows < h)
        work_grid[rows[valid], cols[valid]] = 0

    blocked = inflate_occupancy_grid(work_grid, res, inflation_radius_m)

    sr, sc = world_to_grid(start_xy[0], start_xy[1], origin, res, h)
    gr, gc = world_to_grid(goal_xy[0], goal_xy[1], origin, res, h)

    start_cell = _nearest_free_cell(blocked, sr, sc)
    goal_cell = _nearest_free_cell(blocked, gr, gc)
    if start_cell is None or goal_cell is None:
        return None
    if start_cell == goal_cell:
        return [start_xy, goal_xy]

    # Fast 8-connected A*
    neighbors = [
        (-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0),
        (-1, -1, 1.4142), (-1, 1, 1.4142), (1, -1, 1.4142), (1, 1, 1.4142),
    ]
    g_score: Dict[Tuple[int, int], float] = {start_cell: 0.0}
    came_from: Dict[Tuple[int, int], Tuple[int, int]] = {}
    open_heap = [(math.hypot(goal_cell[0] - start_cell[0], goal_cell[1] - start_cell[1]), 0.0, start_cell)]
    closed = set()

    found = False
    max_expansions = 120000
    expansions = 0

    while open_heap and expansions < max_expansions:
        _, cur_g, cur = heapq.heappop(open_heap)
        if cur in closed:
            continue
        closed.add(cur)
        expansions += 1

        if cur == goal_cell:
            found = True
            break

        cr, cc = cur
        for dr, dc, cost in neighbors:
            nr, nc = cr + dr, cc + dc
            if not (0 <= nr < h and 0 <= nc < w) or blocked[nr, nc]:
                continue
            nxt = (nr, nc)
            if nxt in closed:
                continue
            ng = cur_g + cost
            if ng < g_score.get(nxt, float("inf")):
                g_score[nxt] = ng
                came_from[nxt] = cur
                f = ng + math.hypot(goal_cell[0] - nr, goal_cell[1] - nc)
                heapq.heappush(open_heap, (f, ng, nxt))

    if not found:
        return None

    cells = []
    cur = goal_cell
    while cur in came_from:
        cells.append(cur)
        cur = came_from[cur]
    cells.append(start_cell)
    cells.reverse()

    smoothed = _smooth_grid_path(blocked, cells)
    world_path = [start_xy]
    for r, c in smoothed[1:-1]:
        world_path.append(grid_to_world(r, c, origin, res, h))
    world_path.append(goal_xy)
    return world_path
