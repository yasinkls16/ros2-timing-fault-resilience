"""Odometri + reflektor (menzil/kerteriz) fuzyonu yapan EKF. Gecikmis olcumleri destekler.

Durum: x = [x, y, theta] (harita cercevesi). Tahmin adimi odometri artimlariyla,
duzeltme adimi bilinen konumlu reflektorlere yapilan menzil-kerteriz olcumleriyle yapilir.

Gecikmis olcum: olcum ``ts`` aninda alinmis ama ``simdi`` ulasmis olabilir (algilama
gecikmesi, ag). Bu durumda durum, ``ts``'den bu yana biriken odometri hareketi geri
alinarak ``ts`` anina tasinir, duzeltme orada uygulanir ve hareket yeniden eklenir.
"""
from __future__ import annotations

import math
from collections import deque

import numpy as np


def _wrap(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def compose(p, d):
    """p (+) d : d, p'nin govde cercevesinde tanimli bagil hareket."""
    c, s = math.cos(p[2]), math.sin(p[2])
    return np.array([p[0] + c * d[0] - s * d[1], p[1] + s * d[0] + c * d[1], _wrap(p[2] + d[2])])


def relative(a, b):
    """a'dan b'ye bagil hareket (a'nin govde cercevesinde): a (+) rel = b."""
    c, s = math.cos(a[2]), math.sin(a[2])
    dx, dy = b[0] - a[0], b[1] - a[1]
    return np.array([c * dx + s * dy, -s * dx + c * dy, _wrap(b[2] - a[2])])


def inverse_compose(p, d):
    """q oyle ki q (+) d = p."""
    th = _wrap(p[2] - d[2])
    c, s = math.cos(th), math.sin(th)
    return np.array([p[0] - (c * d[0] - s * d[1]), p[1] - (s * d[0] + c * d[1]), th])


class LandmarkEKF:
    def __init__(self, landmarks: np.ndarray, x0, p0=(0.05, 0.05, 0.02),
                 sigma_r=0.05, sigma_b=0.03, gate_m=0.8, buffer_s=5.0):
        self.lm = np.asarray(landmarks, dtype=float).reshape(-1, 2)
        self.x = np.array(x0, dtype=float)
        self.P = np.diag(np.square(p0))
        self.R = np.diag([sigma_r ** 2, sigma_b ** 2])
        self.gate = gate_m
        self.buffer_s = buffer_s
        self._odom = deque()  # (t_ns, x, y, th) ham odometri
        self._last_odom = None
        self.stats = {'accepted': 0, 'rejected_gate': 0, 'rejected_time': 0}

    # ---------------------------------------------------------------- tahmin
    def predict(self, t_ns: int, odom_pose) -> None:
        o = np.array(odom_pose, dtype=float)
        if self._last_odom is not None:
            d = relative(self._last_odom, o)
            th = self.x[2]
            c, s = math.cos(th), math.sin(th)
            F = np.array([[1, 0, -s * d[0] - c * d[1]], [0, 1, c * d[0] - s * d[1]], [0, 0, 1]])
            dist, rot = math.hypot(d[0], d[1]), abs(d[2])
            # Surec gurultusu yola gore DOGRUSAL artar (rastgele yuruyus): duzeltme gelmezse
            # sigma ~ sqrt(yol) buyur ve sistematik odometri hatalarini (olcek, jiroskop sapmasi)
            # kapsayacak kadar tutucudur -> guard "konum belirsiz" durumunu durustce gorur.
            q_t = 0.02 * dist + 0.002 * rot + 1e-9
            q_r = 0.004 * dist + 0.01 * rot + 2e-5
            G = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
            Q = G @ np.diag([q_t, q_t * 0.25, q_r]) @ G.T
            self.x = compose(self.x, d)
            self.P = F @ self.P @ F.T + Q
        self._last_odom = o
        self._odom.append((t_ns, o[0], o[1], o[2]))
        while self._odom and t_ns - self._odom[0][0] > self.buffer_s * 1e9:
            self._odom.popleft()

    def odom_at(self, t_ns: int):
        """Tampondan ``t_ns`` anindaki odometri pozunu enterpole eder; yoksa None."""
        if not self._odom or t_ns < self._odom[0][0] or t_ns > self._odom[-1][0] + 60_000_000:
            return None
        prev = self._odom[0]
        for cur in self._odom:
            if cur[0] >= t_ns:
                span = cur[0] - prev[0]
                a = 0.0 if span <= 0 else (t_ns - prev[0]) / span
                dth = _wrap(cur[3] - prev[3])
                return np.array([prev[1] + a * (cur[1] - prev[1]), prev[2] + a * (cur[2] - prev[2]),
                                 _wrap(prev[3] + a * dth)])
            prev = cur
        return np.array(self._odom[-1][1:])

    # ---------------------------------------------------------------- duzeltme
    def update(self, t_meas_ns: int, observations) -> int:
        """observations: robot govde cercevesinde (x, y) reflektor merkezleri. Kabul sayisini dondurur."""
        if self._last_odom is None or len(self.lm) == 0:
            return 0
        o_past = self.odom_at(t_meas_ns)
        if o_past is None:
            self.stats['rejected_time'] += len(observations)
            return 0
        delta = relative(o_past, self._last_odom)  # ts -> simdi hareket
        x = inverse_compose(self.x, delta)          # ts anindaki tahmin
        P = self.P.copy()
        n_ok = 0
        for ox, oy in observations:
            r_meas, b_meas = math.hypot(ox, oy), math.atan2(oy, ox)
            gx = x[0] + r_meas * math.cos(x[2] + b_meas)
            gy = x[1] + r_meas * math.sin(x[2] + b_meas)
            d2 = np.sum((self.lm - np.array([gx, gy])) ** 2, axis=1)
            j = int(np.argmin(d2))
            gate = min(2.5, self.gate + 2.0 * math.sqrt(max(0.0, P[0, 0] + P[1, 1])))   # belirsizlikle genisler
            if d2[j] > gate ** 2:
                self.stats['rejected_gate'] += 1
                continue
            dx, dy = self.lm[j, 0] - x[0], self.lm[j, 1] - x[1]
            q = dx * dx + dy * dy
            if q < 1e-6:
                continue
            r = math.sqrt(q)
            z_hat = np.array([r, _wrap(math.atan2(dy, dx) - x[2])])
            H = np.array([[-dx / r, -dy / r, 0.0], [dy / q, -dx / q, -1.0]])
            S = H @ P @ H.T + self.R
            K = P @ H.T @ np.linalg.inv(S)
            innov = np.array([r_meas - z_hat[0], _wrap(b_meas - z_hat[1])])
            x = x + K @ innov
            x[2] = _wrap(x[2])
            P = (np.eye(3) - K @ H) @ P
            n_ok += 1
        if n_ok:
            self.x = compose(x, delta)
            self.P = 0.5 * (P + P.T)
            self.stats['accepted'] += n_ok
        return n_ok

    @property
    def sigma_xy(self) -> float:
        return float(math.sqrt(max(0.0, self.P[0, 0] + self.P[1, 1])))
