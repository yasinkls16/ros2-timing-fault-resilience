"""Log-odds doluluk izgarasi (occupancy grid) haritalama."""
from __future__ import annotations

import numpy as np


class LogOddsMap:
    def __init__(self, prior_occ: np.ndarray, res: float, l_occ=0.9, l_free=-0.45, l_min=-3.0, l_max=3.5,
                 l_init=-1.0):
        self.res = res
        self.static = prior_occ.astype(bool)      # kat plani: asla silinmez
        self.l = np.full(prior_occ.shape, l_init, dtype=np.float32)
        self.l[self.static] = l_max
        self.l_occ, self.l_free, self.l_min, self.l_max = l_occ, l_free, l_min, l_max
        self.l_init = l_init

    def integrate(self, pose, angles: np.ndarray, ranges: np.ndarray, max_range: float) -> None:
        x, y, th = pose
        h, w = self.l.shape
        res = self.res
        hit = np.isfinite(ranges) & (ranges < max_range - 1e-3)
        r_free = np.where(hit, ranges - res, max_range)
        ds = np.arange(res * 0.5, max_range, res)
        a = th + angles
        ca, sa = np.cos(a), np.sin(a)
        mask = ds[None, :] < r_free[:, None]
        px = (x + ca[:, None] * ds[None, :])[mask]
        py = (y + sa[:, None] * ds[None, :])[mask]
        ix = np.floor(px / res).astype(np.int32)
        iy = np.floor(py / res).astype(np.int32)
        ok = (ix >= 0) & (iy >= 0) & (ix < w) & (iy < h)
        free_idx = np.unique(iy[ok] * w + ix[ok])

        ex = x + ca[hit] * ranges[hit]
        ey = y + sa[hit] * ranges[hit]
        jx = np.floor(ex / res).astype(np.int32)
        jy = np.floor(ey / res).astype(np.int32)
        ok2 = (jx >= 0) & (jy >= 0) & (jx < w) & (jy < h)
        occ_idx = np.unique(jy[ok2] * w + jx[ok2])

        flat = self.l.reshape(-1)
        free_idx = np.setdiff1d(free_idx, occ_idx, assume_unique=True)
        flat[free_idx] += self.l_free
        flat[occ_idx] += self.l_occ
        np.clip(flat, self.l_min, self.l_max, out=flat)
        self.l[self.static] = self.l_max

    def occupied(self, thresh: float = 0.4) -> np.ndarray:
        return self.l > thresh

    def as_int8(self) -> np.ndarray:
        return np.where(self.l > 0.4, 100, 0).astype(np.int8)
