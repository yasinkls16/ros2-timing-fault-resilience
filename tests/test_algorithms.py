"""Algoritma birim testleri (ROS gerektirmez):  pixi run test"""
import math
import os
import sys

import numpy as np
import pytest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'src', 'r2g_core'))

from r2g_core.algorithms import astar  # noqa: E402
from r2g_core.algorithms.ekf import LandmarkEKF, compose, inverse_compose, relative  # noqa: E402
from r2g_core.algorithms.gridmap import LogOddsMap  # noqa: E402
from r2g_core.algorithms.guard_fsm import DEGRADED, NOMINAL, SAFE_STOP, GuardConfig, GuardFSM, GuardInputs  # noqa: E402
from r2g_core.algorithms.link_model import LinkDirection  # noqa: E402
from r2g_core.algorithms.pursuit import PurePursuit  # noqa: E402
from r2g_core.world import World, raycast  # noqa: E402

WORLD = os.path.join(ROOT, 'simulation', 'r2g_sim', 'worlds', 'factory.yaml')


# ------------------------------------------------------------------ dunya / lidar
def test_world_loads_and_landmarks_are_separable():
    w = World(WORLD)
    assert w.prior_grid(0.1).shape == (140, 240)
    d = np.linalg.norm(w.landmarks[:, None] - w.landmarks[None], axis=2) + np.eye(len(w.landmarks)) * 99
    assert d.min() > 1.2, 'en yakin komsu iliskilendirmesi icin reflektorler birbirine cok yakin olmamali'
    start = w.prior_grid(0.05)[int(w.start[1] / 0.05), int(w.start[0] / 0.05)]
    assert start == 0


def test_raycast_hits_wall_at_expected_range():
    w = World(WORLD)
    g = w.base_truth_grid()
    r, val = raycast(g, w.res, 2.0, 3.0, 0.0, np.array([math.pi, -math.pi / 2]), 8.0)
    assert r[0] == pytest.approx(1.8, abs=0.06)      # sol duvar x=0.2
    assert r[1] == pytest.approx(2.8, abs=0.06)      # alt duvar y=0.2
    assert val[0] == 1
    r2, val2 = raycast(g, w.res, 2.0, 2.0, 0.0, np.array([math.pi]), 8.0)
    assert val2[0] == 2 and r2[0] < 1.7              # (0.34, 2.0)'daki reflektor diregi duvardan once


# ------------------------------------------------------------------ EKF
def _observe(pose, lms, max_r=8.0):
    out = []
    for lx, ly in lms:
        d = relative(np.array(pose), np.array([lx, ly, 0.0]))
        if math.hypot(d[0], d[1]) < max_r:
            out.append((d[0], d[1]))
    return out


def test_pose_algebra_roundtrip():
    p, d = np.array([1.0, 2.0, 0.7]), np.array([0.3, -0.1, 0.2])
    q = compose(p, d)
    assert np.allclose(relative(p, q), d)
    assert np.allclose(inverse_compose(q, d), p)


def _drive(ekf, lms, steps, delay_steps=0, use_lm=True, scale=1.05, bias=0.004):
    """Daire uzerinde surus; odometri olcek hatali + sapmali. Son gercek pozu dondurur."""
    true = np.array([5.0, 5.0, 0.0])
    odo = true.copy()
    hist = []
    dt = 0.02
    for k in range(steps):
        d = np.array([0.8 * dt, 0.0, 0.3 * dt])
        true = compose(true, d)
        odo = compose(odo, np.array([d[0] * scale, 0.0, d[2] + bias * dt]))
        t = int(k * dt * 1e9)
        ekf.predict(t, odo)
        hist.append((t, true.copy()))
        if use_lm and k % 5 == 0 and k >= delay_steps:
            tm, pm = hist[k - delay_steps]
            ekf.update(tm, _observe(pm, lms))
    return true


def test_ekf_corrects_odometry_drift():
    lms = np.array([[3, 3], [9, 3], [9, 9], [3, 9], [6, 12.0]])
    free = LandmarkEKF(lms, [5, 5, 0])
    true = _drive(free, lms, 1500, use_lm=False)
    err_free = np.hypot(*(free.x[:2] - true[:2]))
    fused = LandmarkEKF(lms, [5, 5, 0])
    true = _drive(fused, lms, 1500)
    err = np.hypot(*(fused.x[:2] - true[:2]))
    assert err < 0.08 and err < 0.2 * err_free
    assert free.sigma_xy > 0.3, 'duzeltme yokken belirsizlik durustce buyumeli'
    assert fused.sigma_xy < 0.1


def test_ekf_handles_delayed_measurements():
    """0.5 s gecikmis olcumler (ag/islem gecikmesi) dogru zaman anina uygulanmali."""
    lms = np.array([[3, 3], [9, 3], [9, 9], [3, 9], [6, 12.0]])
    ekf = LandmarkEKF(lms, [5, 5, 0])
    true = _drive(ekf, lms, 1500, delay_steps=25)
    assert np.hypot(*(ekf.x[:2] - true[:2])) < 0.12


def test_ekf_rejects_measurement_outside_buffer():
    ekf = LandmarkEKF(np.array([[1.0, 0.0]]), [0, 0, 0], buffer_s=1.0)
    for k in range(200):
        ekf.predict(int(k * 0.02e9), (0.0, 0.0, 0.0))
    assert ekf.update(int(-5e9), [(1.0, 0.0)]) == 0            # cok eski
    assert ekf.update(int(10e9), [(1.0, 0.0)]) == 0            # gelecekten (saat kaymasi)
    assert ekf.stats['rejected_time'] == 2


# ------------------------------------------------------------------ planlama
def test_astar_finds_path_and_detours_blocked_aisle():
    w = World(WORLD)
    occ = w.prior_grid(0.1).astype(bool)
    p = astar.plan_path(occ, 0.1, (2.0, 2.0), (18.0, 8.5))
    assert p is not None
    direct = float(np.sum(np.hypot(*np.diff(p, axis=0).T)))
    occ2 = occ.copy()
    occ2[75:95, 150:160] = True          # B2-B3 koridorunun sol girisini kapat (palet yigini)
    p2 = astar.plan_path(occ2, 0.1, (2.0, 2.0), (18.0, 8.5))
    assert p2 is not None
    detour = float(np.sum(np.hypot(*np.diff(p2, axis=0).T)))
    assert detour > direct + 2.0
    for x, y in p2:                      # yol hicbir engel hucresinden gecmemeli
        assert not occ2[int(y / 0.1), int(x / 0.1)]


def test_astar_returns_none_when_goal_enclosed():
    occ = np.zeros((60, 60), dtype=bool)
    occ[20:40, 20] = occ[20:40, 39] = occ[20, 20:40] = occ[39, 20:40] = True
    assert astar.plan_path(occ, 0.1, (1.0, 1.0), (3.0, 3.0)) is None


# ------------------------------------------------------------------ haritalama
def test_gridmap_marks_obstacle_and_clears_when_gone():
    m = LogOddsMap(np.zeros((100, 100), dtype=bool), 0.1)
    ang = np.linspace(-0.3, 0.3, 31)
    for _ in range(5):
        m.integrate((2.0, 5.0, 0.0), ang, np.full(31, 3.0), 8.0)
    assert m.occupied()[50, 50]                      # (5.0, 5.0)'te engel
    assert not m.occupied()[50, 35]                  # yol boyunca serbest
    for _ in range(12):
        m.integrate((2.0, 5.0, 0.0), ang, np.full(31, np.inf), 8.0)
    assert not m.occupied()[50, 50]                  # engel gitti -> silindi


def test_gridmap_never_erases_static_prior():
    prior = np.zeros((50, 50), dtype=bool)
    prior[25, 30] = True
    m = LogOddsMap(prior, 0.1)
    for _ in range(50):
        m.integrate((1.0, 2.55, 0.0), np.array([0.0]), np.array([np.inf]), 8.0)
    assert m.occupied()[25, 30]


# ------------------------------------------------------------------ kontrol
def test_pure_pursuit_tracks_and_stops_at_goal():
    path = astar.densify(np.array([[0.0, 0.0], [4.0, 0.0], [4.0, 3.0]]), 0.1)
    pp = PurePursuit()
    pp.set_path(path)
    pose = np.array([0.0, 0.2, 0.0])
    v = 0.0
    for _ in range(600):
        v, w, rem = pp.compute(pose, v)
        pose = compose(pose, np.array([v * 0.05, 0.0, w * 0.05]))
    assert np.hypot(pose[0] - 4.0, pose[1] - 3.0) < 0.15
    assert v == 0.0


def test_pure_pursuit_slows_for_front_clearance():
    pp = PurePursuit()
    pp.set_path(astar.densify(np.array([[0.0, 0.0], [10.0, 0.0]]), 0.1))
    v_free, _, _ = pp.compute((0.0, 0.0, 0.0), 1.0)
    v_near, _, _ = pp.compute((0.0, 0.0, 0.0), 1.0, front_clearance=0.6)
    assert v_near < 0.5 * v_free


# ------------------------------------------------------------------ guard
def _healthy(v=1.0):
    return GuardInputs(cmd_arrival_ms=30, cmd_age_ms=60, scan_arrival_ms=50, scan_age_ms=60, v_cmd=v, d_ahead=10)


def _warm(fsm, t=0.0):
    while fsm.state != NOMINAL:
        fsm.step(t, _healthy())
        t += 0.05
    return t


def test_guard_starts_failsafe_and_needs_sustained_health():
    fsm = GuardFSM()
    assert fsm.state == SAFE_STOP
    assert fsm.step(0.0, _healthy()).v == 0.0
    assert fsm.step(0.5, _healthy()).state == SAFE_STOP          # henuz 1 s temiz kalmadi
    t = _warm(fsm)
    assert 1.9 <= t <= 2.3                                        # STOP -> DEGRADED -> NOMINAL, her biri 1 s


def test_guard_degrades_then_stops_on_stale_command():
    fsm = GuardFSM()
    t = _warm(fsm)
    i = _healthy()
    i.cmd_age_ms = 350
    o = fsm.step(t, i)
    assert o.state == DEGRADED and o.v == pytest.approx(fsm.cfg.v_degraded)
    i.cmd_age_ms = 900
    o = fsm.step(t + 0.05, i)
    assert o.state == SAFE_STOP and o.v == 0.0 and 'cmd_stale' in o.reasons


def test_guard_stops_when_command_stream_lost():
    fsm = GuardFSM()
    t = _warm(fsm)
    i = _healthy()
    i.cmd_arrival_ms = 500                 # kontrolcu coktu: yeni mesaj yok
    assert fsm.step(t, i).state == SAFE_STOP


def test_guard_age_check_can_be_disabled_arrival_only():
    """Sabit ag gecikmesi: mesajlar duzenli GELIR ama ESKIDIR. Yalnizca varis gozcusu bunu goremez."""
    fsm = GuardFSM(GuardConfig(use_age_checks=False))
    t = _warm(fsm)
    i = _healthy()
    i.cmd_age_ms = 2000
    assert fsm.step(t, i).state == NOMINAL
    fsm2 = GuardFSM()
    t = _warm(fsm2)
    assert fsm2.step(t, i).state == SAFE_STOP


def test_guard_blind_without_lidar_stops():
    fsm = GuardFSM()
    t = _warm(fsm)
    i = _healthy()
    i.scan_arrival_ms = 600
    assert fsm.step(t, i).state == SAFE_STOP


def test_guard_proximity_limit_is_braking_distance():
    fsm = GuardFSM()
    t = _warm(fsm)
    i = _healthy(v=1.0)
    i.d_ahead = 0.6
    o = fsm.step(t, i)
    d_eff = 0.6 - fsm.cfg.d_margin - 1.0 * fsm.cfg.reaction_s
    assert o.v == pytest.approx(math.sqrt(2 * fsm.cfg.a_brake * d_eff), rel=1e-6)
    i.d_ahead = 0.15
    assert fsm.step(t + 0.05, i).v == 0.0
    assert fsm.state == NOMINAL            # yakinlik siniri durum degistirmez, yalnizca hizi keser


def test_guard_recovery_has_hysteresis():
    fsm = GuardFSM()
    t = _warm(fsm)
    bad = _healthy()
    bad.cmd_arrival_ms = 1000
    fsm.step(t, bad)
    assert fsm.state == SAFE_STOP
    fsm.step(t + 0.1, _healthy())
    fsm.step(t + 0.6, _healthy())
    assert fsm.state == SAFE_STOP          # 1 s dolmadi
    fsm.step(t + 0.7, bad)                 # tekrar bozuldu -> sayac sifirlanir
    fsm.step(t + 0.8, _healthy())
    fsm.step(t + 1.5, _healthy())
    assert fsm.state == SAFE_STOP
    fsm.step(t + 1.9, _healthy())
    assert fsm.state == DEGRADED


def test_guard_pose_uncertainty_degrades():
    fsm = GuardFSM()
    t = _warm(fsm)
    i = _healthy()
    i.pose_sigma_m = 0.6
    assert fsm.step(t, i).state == DEGRADED
    i.pose_sigma_m = 1.5
    assert fsm.step(t + 0.05, i).state == SAFE_STOP


# ------------------------------------------------------------------ ag baglantisi modeli
def _run_link(link, n=1000, period=0.01, size=1000, prio=0, t_end=None):
    out, t = [], 0.0
    for k in range(n):
        t = k * period
        link.push(t, k, size, prio)
        out += link.pop_ready(t)
    out += link.pop_ready(t_end if t_end is not None else t + 10.0)
    return out


def test_link_constant_delay_and_order():
    link = LinkDirection()
    link.set('delay_ms', 100)
    out = _run_link(link, n=200)
    assert [i for i, _ in out] == list(range(200))
    assert all(d == pytest.approx(0.1, abs=1e-9) for _, d in out)


def test_link_loss_rate():
    link = LinkDirection(seed=3)
    link.set('loss', 0.3)
    out = _run_link(link, n=5000)
    assert 0.27 < 1 - len(out) / 5000 < 0.33


def test_link_jitter_keeps_order_and_bounds():
    link = LinkDirection(seed=5)
    link.set('delay_ms', 50)
    link.set('jitter_ms', 20)
    out = _run_link(link, n=500)
    assert [i for i, _ in out] == sorted(i for i, _ in out)
    assert min(d for _, d in out) >= 0.05 - 1e-9


def test_link_bandwidth_overload_fills_queue_and_drops():
    """Talep 800 kbps, hat 400 kbps: kuyruk dolar, gecikme ~ kuyruk/hiz olur, yarisi duser (bufferbloat)."""
    link = LinkDirection()
    link.set('rate_kbps', 400)
    link.set('queue_kb', 20)
    out = _run_link(link, n=2000, period=0.01, size=1000)
    assert 0.4 < len(out) / 2000 < 0.6
    steady = [d for _, d in out[len(out) // 2:]]
    assert np.mean(steady) == pytest.approx(20_000 / (400_000 / 8), rel=0.2)   # ~0.4 s


def test_link_small_queue_bounds_delay():
    link = LinkDirection()
    link.set('rate_kbps', 400)
    link.set('queue_kb', 3)
    out = _run_link(link, n=2000, period=0.01, size=1000)
    assert np.mean([d for _, d in out[len(out) // 2:]]) < 0.09


def test_link_priority_protects_critical_stream():
    link = LinkDirection()
    link.set('rate_kbps', 300)
    link.set('queue_kb', 6)
    link.set('priority', 1)
    out, t = [], 0.0
    for k in range(3000):
        t = k * 0.01
        link.push(t, ('lo', k), 2900, 1)       # buyuk, dusuk oncelikli (lidar)
        if k % 2 == 0:
            link.push(t, ('hi', k), 300, 2)    # kucuk, yuksek oncelikli (odometri)
        out += link.pop_ready(t)
    hi = [d for (kind, _), d in out if kind == 'hi']
    lo = [d for (kind, _), d in out if kind == 'lo']
    assert len(hi) > 0.95 * 1500, 'yuksek oncelikli akis neredeyse kayipsiz gecmeli'
    assert np.percentile(hi, 95) < 0.12
    assert len(lo) < 0.5 * 3000, 'dusuk oncelikli akis kisilmali'


def test_link_outage_drops_everything():
    link = LinkDirection()
    link.set('down', 1)
    assert _run_link(link, n=100) == []
    assert link.stats['drop_down'] == 100


def test_link_reliable_stream_survives_loss_as_delay():
    """RELIABLE akista kayip, dusme degil yeniden gonderim gecikmesi olarak gorunur."""
    link = LinkDirection(seed=7)
    link.set('loss', 0.5)
    link.set('rto_ms', 100)
    out, t = [], 0.0
    for k in range(400):
        t = k * 0.05
        link.push(t, k, 200, 0, reliable=True)
        out += link.pop_ready(t)
    out += link.pop_ready(t + 30.0)
    assert len(out) == 400, 'guvenilir akista hicbir mesaj kaybolmamali'
    assert link.stats['retx'] > 250                       # ~%50 kayip -> mesaj basina ~1 yeniden gonderim
    assert [i for i, _ in out] == list(range(400)), 'guvenilir akista sira korunur'
    # sirali teslim nedeniyle geciken bir mesaj arkasindakileri de bekletir (head-of-line blocking):
    # ortalama gecikme tek mesajin beklenen yeniden gonderim suresinden (~0.1 s) buyuktur
    assert 0.1 < np.mean([d for _, d in out]) < 0.6


def test_link_reliable_stream_held_during_outage():
    """Kesintide BEST_EFFORT duser; RELIABLE bekletilir ve hat gelince teslim edilir (or. /goal)."""
    link = LinkDirection()
    link.set('down', 1)
    link.push(0.0, 'scan', 100, 0, reliable=False)
    link.push(0.0, 'goal', 100, 0, reliable=True)
    assert link.pop_ready(1.0) == []
    link.set('down', 0)
    out = link.pop_ready(5.0)
    assert [i for i, _ in out] == ['goal']
    assert out[0][1] == pytest.approx(5.0)
