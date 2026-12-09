"""Dunya tanimi (YAML) -> izgara haritalar ve isin izleme. ROS'tan bagimsizdir."""
from __future__ import annotations

import math
import os

import numpy as np
import yaml

POST_RADIUS = 0.12


def default_world_path() -> str:
    env = os.environ.get('R2G_WORLD')
    if env:
        return env
    try:
        from ament_index_python.packages import get_package_share_directory

        return os.path.join(get_package_share_directory('r2g_sim'), 'worlds', 'factory.yaml')
    except Exception:
        here = os.path.dirname(os.path.abspath(__file__))
        return os.path.normpath(os.path.join(here, '..', '..', '..', 'simulation', 'r2g_sim', 'worlds', 'factory.yaml'))


class World:
    def __init__(self, path: str | None = None):
        self.path = path or default_world_path()
        with open(self.path, encoding='utf-8') as f:
            d = yaml.safe_load(f)
        self.name = d.get('name', 'world')
        self.w, self.h = (float(v) for v in d['size'])
        self.res = float(d.get('resolution', 0.05))
        self.static = [tuple(map(float, r)) for r in d.get('static', [])]
        self.unknown = [tuple(map(float, r)) for r in d.get('unknown', [])]
        self.dynamic = d.get('dynamic', []) or []
        self.landmarks = np.array(d.get('landmarks', []), dtype=float).reshape(-1, 2)
        self.start = tuple(map(float, d.get('start', [1.0, 1.0, 0.0])))
        self.waypoints = [tuple(map(float, p)) for p in d.get('waypoints', [])]
        self.nx = int(round(self.w / self.res))
        self.ny = int(round(self.h / self.res))

    # ------------------------------------------------------------ rasterlestirme
    def _paint_rect(self, grid: np.ndarray, rect, res: float, value=1) -> None:
        x, y, w, h = rect
        ix0 = max(0, int(math.floor(x / res + 1e-9)))
        iy0 = max(0, int(math.floor(y / res + 1e-9)))
        ix1 = min(grid.shape[1], int(math.ceil((x + w) / res - 1e-9)))
        iy1 = min(grid.shape[0], int(math.ceil((y + h) / res - 1e-9)))
        if ix1 > ix0 and iy1 > iy0:
            grid[iy0:iy1, ix0:ix1] = value

    def _paint_posts(self, grid: np.ndarray, res: float, value=1) -> None:
        r = POST_RADIUS
        n = int(math.ceil(r / res)) + 1
        for lx, ly in self.landmarks:
            cx, cy = int(lx / res), int(ly / res)
            for dy in range(-n, n + 1):
                for dx in range(-n, n + 1):
                    px, py = (cx + dx + 0.5) * res, (cy + dy + 0.5) * res
                    if (px - lx) ** 2 + (py - ly) ** 2 <= r * r:
                        iy, ix = cy + dy, cx + dx
                        if 0 <= iy < grid.shape[0] and 0 <= ix < grid.shape[1]:
                            grid[iy, ix] = value

    def prior_grid(self, res: float) -> np.ndarray:
        """Onceden bilinen kat plani: duvarlar, raflar, reflektor direkleri."""
        g = np.zeros((int(round(self.h / res)), int(round(self.w / res))), dtype=np.uint8)
        for r in self.static:
            self._paint_rect(g, r, res)
        self._paint_posts(g, res)
        return g

    def base_truth_grid(self) -> np.ndarray:
        """Gercek dunya (hareketsiz kisim). 1: engel, 2: reflektor diregi."""
        g = np.zeros((self.ny, self.nx), dtype=np.uint8)
        for r in self.static:
            self._paint_rect(g, r, self.res)
        for r in self.unknown:
            self._paint_rect(g, r, self.res)
        self._paint_posts(g, self.res, value=2)
        return g

    def paint_dynamic(self, grid: np.ndarray, rects) -> np.ndarray:
        for r in rects:
            self._paint_rect(grid, r, self.res)
        return grid


def raycast(grid: np.ndarray, res: float, x: float, y: float, yaw: float, angles: np.ndarray,
            max_range: float, step: float | None = None):
    """Vektorlestirilmis isin izleme. (ranges, hit_values) dondurur; isabet yoksa inf."""
    step = step or res
    ds = np.arange(1, int(max_range / step) + 1) * step
    a = yaw + angles
    px = x + np.outer(np.cos(a), ds)
    py = y + np.outer(np.sin(a), ds)
    ix = np.floor(px / res).astype(np.int32)
    iy = np.floor(py / res).astype(np.int32)
    inb = (ix >= 0) & (iy >= 0) & (ix < grid.shape[1]) & (iy < grid.shape[0])
    val = np.ones(ix.shape, dtype=np.uint8)  # harita disi = duvar
    val[inb] = grid[iy[inb], ix[inb]]
    occ = val > 0
    first = occ.argmax(axis=1)
    hit = occ.any(axis=1)
    rows = np.arange(len(angles))
    ranges = np.where(hit, ds[first], np.inf)
    hit_val = np.where(hit, val[rows, first], 0)
    return ranges, hit_val
