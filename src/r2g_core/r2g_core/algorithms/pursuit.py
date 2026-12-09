"""Regulated Pure Pursuit yol takip kontrolcusu (diferansiyel surus)."""
from __future__ import annotations

import math

import numpy as np


class PurePursuit:
    def __init__(self, v_max=1.0, w_max=1.6, lookahead_min=0.45, lookahead_gain=0.45, a_goal=0.8,
                 goal_tol=0.12):
        self.v_max, self.w_max = v_max, w_max
        self.l_min, self.l_gain = lookahead_min, lookahead_gain
        self.a_goal, self.goal_tol = a_goal, goal_tol
        self._idx = 0
        self._path = None

    def set_path(self, path_xy: np.ndarray) -> None:
        self._path = path_xy if path_xy is not None and len(path_xy) >= 1 else None
        self._idx = 0

    def compute(self, pose, v_now: float = 0.0, front_clearance: float = math.inf):
        """(v, w, hedefe_kalan) dondurur."""
        if self._path is None:
            return 0.0, 0.0, 0.0
        x, y, th = pose
        p = self._path
        # en yakin nokta: geri sarmamak icin yalnizca ileriye dogru ara
        win = p[self._idx:self._idx + 60]
        d = np.hypot(win[:, 0] - x, win[:, 1] - y)
        self._idx += int(np.argmin(d))
        remaining = float(np.hypot(p[-1, 0] - x, p[-1, 1] - y))
        if self._idx >= len(p) - 1 and remaining < self.goal_tol:
            return 0.0, 0.0, remaining
        look = self.l_min + self.l_gain * abs(v_now)
        j = self._idx
        while j < len(p) - 1 and math.hypot(p[j, 0] - x, p[j, 1] - y) < look:
            j += 1
        tx, ty = p[j]
        dx, dy = tx - x, ty - y
        lx = math.cos(th) * dx + math.sin(th) * dy
        ly = -math.sin(th) * dx + math.cos(th) * dy
        dist = math.hypot(lx, ly)
        heading_err = math.atan2(ly, lx)
        if abs(heading_err) > 1.0:           # hedef yana/arkaya dustu: yerinde don
            return 0.0, float(np.clip(2.0 * heading_err, -self.w_max, self.w_max)), remaining
        kappa = 2.0 * ly / max(1e-3, dist * dist)
        v = self.v_max
        v = min(v, self.w_max * 0.7 / max(1e-3, abs(kappa)))          # viraj regulasyonu
        v = min(v, math.sqrt(2.0 * self.a_goal * max(0.0, remaining)) + 0.05)   # hedefe yaklasma
        v *= max(0.25, math.cos(heading_err))
        if math.isfinite(front_clearance):                              # yakinlik regulasyonu
            v = min(v, max(0.12, 0.9 * (front_clearance - 0.35)))
        w = float(np.clip(v * kappa, -self.w_max, self.w_max))
        return float(max(0.0, v)), w, remaining
