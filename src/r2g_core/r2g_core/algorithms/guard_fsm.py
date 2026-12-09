"""Guvenlik bekcisi (guard) karar mantigi: veri tazeligi + yakinlik -> hiz siniri.

Durumlar (kademeli bozulma / graceful degradation):
  NOMINAL   : tum kritik akislar taze, komut oldugu gibi gecer (yakinlik siniri haric)
  DEGRADED  : veri yasliyor ya da konum belirsizligi yuksek -> hiz tavani dusurulur
  SAFE_STOP : kritik akis kesildi / asiri bayat -> kontrollu durus
Geri donus histerezislidir: kosullar ``recover_hold_s`` boyunca temiz kalmadan seviye dusmez.
ROS'tan bagimsiz saf mantiktir; birim testleri dogrudan bu sinifi sinar.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

NOMINAL, DEGRADED, SAFE_STOP = 0, 1, 2
STATE_NAMES = {NOMINAL: 'NOMINAL', DEGRADED: 'DEGRADED', SAFE_STOP: 'SAFE_STOP'}


@dataclass
class GuardConfig:
    # esikler (ms)
    cmd_arrival_warn_ms: float = 200.0
    cmd_arrival_stop_ms: float = 450.0
    cmd_age_warn_ms: float = 300.0
    cmd_age_stop_ms: float = 700.0
    scan_arrival_stop_ms: float = 450.0
    scan_age_warn_ms: float = 350.0
    scan_age_stop_ms: float = 800.0
    pose_sigma_warn_m: float = 0.45
    pose_sigma_stop_m: float = 1.20
    use_age_checks: bool = True          # False: yalnizca varis (arrival) gozcusu
    use_arrival_checks: bool = True
    recover_hold_s: float = 1.0
    # hiz sinirlari
    v_degraded: float = 0.35
    w_degraded: float = 0.8
    v_max: float = 1.0
    w_max: float = 1.6
    # yakinlik (fren mesafesi) sinirlayici
    a_brake: float = 1.0
    d_margin: float = 0.22
    reaction_s: float = 0.15


@dataclass
class GuardInputs:
    cmd_arrival_ms: float = math.inf     # son komutun varisindan beri gecen sure (yerel monoton saat)
    cmd_age_ms: float = math.inf         # komutun turedigi olcumun yasi (zaman damgasi)
    scan_arrival_ms: float = math.inf
    scan_age_ms: float = math.inf
    pose_sigma_m: float = 0.0
    d_ahead: float = math.inf            # hareket yonundeki en yakin engel (govde kenarindan)
    v_cmd: float = 0.0
    w_cmd: float = 0.0
    qos_fault: bool = False              # DDS deadline/liveliness olayi aktif


@dataclass
class GuardOutput:
    state: int = SAFE_STOP
    v: float = 0.0
    w: float = 0.0
    reasons: list = field(default_factory=list)
    v_prox_limit: float = math.inf


class GuardFSM:
    def __init__(self, cfg: GuardConfig | None = None):
        self.cfg = cfg or GuardConfig()
        self.state = SAFE_STOP           # fail-safe: saglik kanitlanana kadar dur
        self._clean_since = None         # mevcut seviyenin altina inmek icin temiz kalinan an
        self.transitions = []            # (t, eski, yeni, neden)

    def _required_level(self, i: GuardInputs):
        c = self.cfg
        stop, warn = [], []
        if c.use_arrival_checks:
            if i.cmd_arrival_ms > c.cmd_arrival_stop_ms:
                stop.append('cmd_lost')
            elif i.cmd_arrival_ms > c.cmd_arrival_warn_ms:
                warn.append('cmd_late')
            if i.scan_arrival_ms > c.scan_arrival_stop_ms:
                stop.append('scan_lost')
        if c.use_age_checks:
            if i.cmd_age_ms > c.cmd_age_stop_ms:
                stop.append('cmd_stale')
            elif i.cmd_age_ms > c.cmd_age_warn_ms:
                warn.append('cmd_aging')
            if i.scan_age_ms > c.scan_age_stop_ms:
                stop.append('scan_stale')
            elif i.scan_age_ms > c.scan_age_warn_ms:
                warn.append('scan_aging')
        if i.pose_sigma_m > c.pose_sigma_stop_m:
            stop.append('pose_lost')
        elif i.pose_sigma_m > c.pose_sigma_warn_m:
            warn.append('pose_uncertain')
        if i.qos_fault:
            warn.append('qos_event')
        if stop:
            return SAFE_STOP, stop + warn
        if warn:
            return DEGRADED, warn
        return NOMINAL, []

    def step(self, t: float, i: GuardInputs) -> GuardOutput:
        c = self.cfg
        need, reasons = self._required_level(i)
        old = self.state
        if need > self.state:                       # kotulesme: aninda
            self.state = need
            self._clean_since = None
        elif need < self.state:                     # iyilesme: histerezisli, kademe kademe
            if self._clean_since is None:
                self._clean_since = t
            elif t - self._clean_since >= c.recover_hold_s:
                self.state -= 1
                self._clean_since = t if need < self.state else None
        else:
            self._clean_since = None
        if self.state != old:
            self.transitions.append((t, old, self.state, '+'.join(reasons) or 'recovered'))

        # yakinlik siniri: v <= sqrt(2 a (d - marj)) ; d, tepki suresi kadar kisaltilir
        d_eff = i.d_ahead - c.d_margin - max(0.0, i.v_cmd) * c.reaction_s
        v_prox = math.sqrt(2.0 * c.a_brake * d_eff) if d_eff > 0 else 0.0

        out = GuardOutput(state=self.state, reasons=reasons, v_prox_limit=v_prox)
        if self.state == SAFE_STOP:
            return out
        v_cap, w_cap = (c.v_degraded, c.w_degraded) if self.state == DEGRADED else (c.v_max, c.w_max)
        v = max(0.0, min(i.v_cmd, v_cap, v_prox))
        out.v = v
        out.w = max(-w_cap, min(w_cap, i.w_cmd))
        if v < i.v_cmd - 1e-3 and v_prox < min(i.v_cmd, v_cap):
            out.reasons = reasons + ['proximity']
        return out
