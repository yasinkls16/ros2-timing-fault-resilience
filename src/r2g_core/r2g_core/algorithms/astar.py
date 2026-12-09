"""Izgara uzerinde A* yol planlama + gorus hatti (line-of-sight) ile yol kisaltma."""
from __future__ import annotations

import heapq
import math
from collections import deque

import numpy as np
from scipy import ndimage

SQRT2 = math.sqrt(2.0)
_NEI = [(1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
        (1, 1, SQRT2), (1, -1, SQRT2), (-1, 1, SQRT2), (-1, -1, SQRT2)]


def downsample_max(occ: np.ndarray, k: int) -> np.ndarray:
    """k x k bloklarda 'herhangi biri doluysa dolu' kurali ile kucultme."""
    if k <= 1:
        return occ.astype(bool)
    h, w = occ.shape
    h2, w2 = (h // k) * k, (w // k) * k
    return occ[:h2, :w2].reshape(h2 // k, k, w2 // k, k).max(axis=(1, 3)).astype(bool)


def build_costmap(occ: np.ndarray, res: float, inflate_m: float, soft_m: float = 0.8, soft_gain: float = 4.0):
    """(gecilemez maske, hucre basi ek maliyet) dondurur."""
    dist = ndimage.distance_transform_edt(~occ) * res
    lethal = dist <= inflate_m
    soft = np.clip((soft_m - dist) / max(1e-6, soft_m - inflate_m), 0.0, 1.0) * soft_gain
    return lethal, soft.astype(np.float32)


def nearest_free(lethal: np.ndarray, cell, max_r: int = 12):
    """Hucre gecilemezse en yakin serbest hucreyi (BFS) bulur."""
    cy, cx = cell
    h, w = lethal.shape
    cy, cx = min(max(cy, 0), h - 1), min(max(cx, 0), w - 1)
    if not lethal[cy, cx]:
        return cy, cx
    seen = {(cy, cx)}
    dq = deque([(cy, cx, 0)])
    while dq:
        y, x, d = dq.popleft()
        if d > max_r:
            break
        for dx, dy, _ in _NEI:
            ny, nx = y + dy, x + dx
            if 0 <= ny < h and 0 <= nx < w and (ny, nx) not in seen:
                if not lethal[ny, nx]:
                    return ny, nx
                seen.add((ny, nx))
                dq.append((ny, nx, d + 1))
    return None


def astar(lethal: np.ndarray, soft: np.ndarray, start, goal):
    """start/goal: (iy, ix). Hucre listesi dondurur ya da None."""
    h, w = lethal.shape
    if lethal[start] or lethal[goal]:
        return None
    gy, gx = goal
    open_heap = [(0.0, 0.0, start)]
    g_cost = {start: 0.0}
    parent = {}
    closed = set()
    while open_heap:
        _, g, cur = heapq.heappop(open_heap)
        if cur in closed:
            continue
        if cur == goal:
            path = [cur]
            while cur in parent:
                cur = parent[cur]
                path.append(cur)
            return path[::-1]
        closed.add(cur)
        cy, cx = cur
        for dx, dy, step in _NEI:
            ny, nx = cy + dy, cx + dx
            if not (0 <= ny < h and 0 <= nx < w) or lethal[ny, nx]:
                continue
            if dx and dy and (lethal[cy, nx] or lethal[ny, cx]):
                continue  # kose kesme yok
            ng = g + step * (1.0 + float(soft[ny, nx]))
            nb = (ny, nx)
            if ng < g_cost.get(nb, math.inf):
                g_cost[nb] = ng
                parent[nb] = cur
                ddx, ddy = abs(nx - gx), abs(ny - gy)
                hcost = (ddx + ddy) + (SQRT2 - 2.0) * min(ddx, ddy)
                heapq.heappush(open_heap, (ng + hcost, ng, nb))
    return None


def line_free(lethal: np.ndarray, a, b) -> bool:
    (y0, x0), (y1, x1) = a, b
    n = int(max(abs(y1 - y0), abs(x1 - x0)) * 2) + 1
    ys = np.round(np.linspace(y0, y1, n)).astype(int)
    xs = np.round(np.linspace(x0, x1, n)).astype(int)
    return not lethal[ys, xs].any()


def shortcut(lethal: np.ndarray, soft: np.ndarray, path, max_soft: float = 1.5):
    """Gorus hatti olan dugumleri birlestirerek yolu kisaltir (engele fazla yaklasmadan)."""
    if not path or len(path) < 3:
        return path
    out = [path[0]]
    i = 0
    while i < len(path) - 1:
        j = len(path) - 1
        while j > i + 1:
            if line_free(lethal, path[i], path[j]):
                (y0, x0), (y1, x1) = path[i], path[j]
                n = int(max(abs(y1 - y0), abs(x1 - x0))) + 1
                ys = np.round(np.linspace(y0, y1, n)).astype(int)
                xs = np.round(np.linspace(x0, x1, n)).astype(int)
                if float(soft[ys, xs].max()) <= max_soft:
                    break
            j -= 1
        out.append(path[j])
        i = j
    return out


def densify(points_xy: np.ndarray, spacing: float) -> np.ndarray:
    if len(points_xy) < 2:
        return points_xy
    out = [points_xy[0]]
    for a, b in zip(points_xy[:-1], points_xy[1:]):
        d = float(np.linalg.norm(b - a))
        n = max(1, int(math.ceil(d / spacing)))
        for k in range(1, n + 1):
            out.append(a + (b - a) * (k / n))
    return np.array(out)


def plan_path(occ: np.ndarray, res: float, start_xy, goal_xy, inflate_m: float = 0.4, k_down: int = 2,
              spacing: float = 0.1):
    """Tam hat: kucult -> maliyet haritasi -> A* -> kisalt -> siklastir. (N,2) dizi ya da None."""
    grid = downsample_max(occ, k_down)
    r = res * k_down
    lethal, soft = build_costmap(grid, r, inflate_m)
    to_cell = lambda p: (int(p[1] / r), int(p[0] / r))  # noqa: E731
    s = nearest_free(lethal, to_cell(start_xy))
    g = nearest_free(lethal, to_cell(goal_xy))
    if s is None or g is None:
        return None
    cells = astar(lethal, soft, s, g)
    if cells is None:
        return None
    cells = shortcut(lethal, soft, cells)
    pts = np.array([[(c[1] + 0.5) * r, (c[0] + 0.5) * r] for c in cells], dtype=float)
    if np.hypot(*(pts[-1] - np.array(goal_xy))) < 2 * r and g == to_cell(goal_xy):
        pts[-1] = goal_xy
    return densify(pts, spacing)
