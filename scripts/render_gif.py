#!/usr/bin/env python
"""Bir deney kosusunun kayitlarindan animasyon (GIF) uretir: robot, lidar, plan, guard durumu, hatalar.

    pixi run python scripts/render_gif.py results/runs/E7_node_crash/kill_controller__r1 assets/kill_controller.gif
"""
from __future__ import annotations

import os
import sys

import matplotlib

matplotlib.use('Agg')
import matplotlib.patches as mp  # noqa: E402
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from matplotlib.animation import FuncAnimation, PillowWriter  # noqa: E402

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import r2g_analysis as ra  # noqa: E402

from r2g_core.world import World, raycast  # noqa: E402


def render(run_dir: str, out: str, fps: int = 10, speed: float = 2.0, t_from: float = 0.0, t_to: float = 1e9,
           title: str | None = None) -> None:
    d = ra.load_run(run_dir)
    w = World(os.path.join(ra.ROOT, 'simulation', 'r2g_sim', 'worlds', 'factory.yaml'))
    base = w.base_truth_grid()
    mis = d['mission']
    t0 = int(mis[mis.event == 'mission_start'].t_ns.iloc[0])
    st = ra.sim_state(d['sim'])
    done = mis[mis.event == 'mission_done']
    t1 = int(done.t_ns.iloc[0]) if not done.empty else int(st.t_ns.max())
    t_a = t0 + int(max(0.0, t_from) * 1e9)
    t_b = min(t1 + int(0.5e9), t0 + int(t_to * 1e9))
    segs = ra.guard_segments(d['guard'], t0 - int(5e9), t_b)
    dyn = d['sim'][d['sim'].event == 'dyn']
    dyn_xy = dyn['extra'].str.split(';', expand=True).astype(float) if not dyn.empty else None
    paths = d['planner'][d['planner'].event == 'path']
    col = d['sim'][d['sim'].event == 'collision']
    ev = d['events']
    est = d['localization'][d['localization'].event == 'est']
    est_xy = est['extra'].str.split(';', expand=True).astype(float) if not est.empty else None
    angles = -np.pi + np.arange(120) * (2 * np.pi / 120)

    fig, ax = plt.subplots(figsize=(9.6, 5.9))
    ra._world_axes(ax)
    ax.set_title(title or d['meta']['name'], fontsize=11)
    trail_lines = {k: ax.plot([], [], color=c, lw=2.5)[0] for k, c in ra.STATE_COLORS.items()}
    trail_none, = ax.plot([], [], color='#7f7f7f', lw=2.5)
    plan_line, = ax.plot([], [], color='#0072b2', lw=1.2, ls='--')
    rays = ax.scatter([], [], s=3, color='#d55e00', zorder=4)
    robot = mp.Circle((0, 0), 0.25, fc='#56b4e9', ec='k', zorder=6)
    ax.add_patch(robot)
    head, = ax.plot([], [], color='k', lw=2, zorder=7)
    ghost = mp.Circle((0, 0), 0.25, fc='none', ec='#cc79a7', ls='--', lw=1.3, zorder=6)
    ax.add_patch(ghost)
    cart = mp.Rectangle((0, 0), 0.7, 0.7, fc='#e69f00', ec='k', zorder=5)
    ax.add_patch(cart)
    crash, = ax.plot([], [], 'x', color='red', ms=14, mew=3.5, zorder=8)
    txt = ax.text(0.012, 0.985, '', transform=ax.transAxes, va='top', fontsize=9, family='monospace',
                  bbox=dict(fc='white', ec='#888888', alpha=0.9))
    badge = ax.text(0.988, 0.985, '', transform=ax.transAxes, va='top', ha='right', fontsize=11, weight='bold',
                    color='white', bbox=dict(fc='#555555', ec='none', pad=4))
    frames = np.arange(t_a, t_b, int(1e9 / fps * speed))
    tt = st.t_ns.values

    def state_at(t):
        for a, b, k in segs:
            if a <= t < b:
                return k
        return None

    def update(t):
        i = min(len(st) - 1, int(np.searchsorted(tt, t)))
        x, y, th, v = st.x.values[i], st.y.values[i], st.th.values[i], st.v.values[i]
        robot.center = (x, y)
        head.set_data([x, x + 0.4 * np.cos(th)], [y, y + 0.4 * np.sin(th)])
        grid = base
        if dyn_xy is not None:
            j = min(len(dyn) - 1, int(np.searchsorted(dyn.t_ns.values, t)))
            cx, cy, sx, sy = dyn_xy.iloc[j]
            cart.set_xy((cx - sx / 2, cy - sy / 2))
            grid = w.paint_dynamic(base.copy(), [(cx - sx / 2, cy - sy / 2, sx, sy)])
        r, _ = raycast(grid, w.res, x, y, th, angles, 8.0)
        ok = np.isfinite(r)
        rays.set_offsets(np.c_[x + r[ok] * np.cos(th + angles[ok]), y + r[ok] * np.sin(th + angles[ok])])
        if est_xy is not None:
            j = min(len(est) - 1, int(np.searchsorted(est.t_ns.values, t)))
            ghost.center = (est_xy.iloc[j, 0], est_xy.iloc[j, 1])
        p = paths[paths.t_ns <= t]
        if not p.empty:
            pts = np.array([q.split(':') for q in str(p.extra.iloc[-1]).split('|')], dtype=float)
            plan_line.set_data(pts[:, 0], pts[:, 1])
        m = (tt >= t_a) & (tt <= t)
        trail_none.set_data(st.x.values[m], st.y.values[m])
        for k, line in trail_lines.items():
            xs, ys = [], []
            for a, b, kk in segs:
                if kk != k or a > t:
                    continue
                mm = (tt >= max(a, t_a)) & (tt <= min(b, t))
                xs += list(st.x.values[mm]) + [np.nan]
                ys += list(st.y.values[mm]) + [np.nan]
            line.set_data(xs, ys)
        c = col[col.t_ns <= t]
        if not c.empty:
            ci = [min(len(st) - 1, int(np.searchsorted(tt, q))) for q in c.t_ns.values]
            crash.set_data(st.x.values[ci], st.y.values[ci])
        s = state_at(t)
        badge.set_text(f' {s or "GUARD YOK"} ')
        badge.get_bbox_patch().set_facecolor(ra.STATE_COLORS.get(s, '#555555'))
        lines = [f't = {(t - t0) / 1e9:5.1f} s   v = {v:4.2f} m/s   carpisma: {len(c)}']
        if not ev.empty:
            for _, e in ev[ev.t_ns <= t].tail(2).iterrows():
                lines.append(f'[{e.t_rel:5.1f}s] {e.action} {str(e.detail)[:34]}')
        txt.set_text('\n'.join(lines))
        return []

    anim = FuncAnimation(fig, update, frames=frames, blit=False)
    os.makedirs(os.path.dirname(os.path.abspath(out)) or '.', exist_ok=True)
    fig.tight_layout()
    anim.save(out, writer=PillowWriter(fps=fps), dpi=72)
    plt.close(fig)
    print(f'{out}: {len(frames)} kare, {os.path.getsize(out) / 1e6:.1f} MB')


if __name__ == '__main__':
    import argparse

    ap = argparse.ArgumentParser()
    ap.add_argument('run_dir')
    ap.add_argument('out')
    ap.add_argument('--fps', type=int, default=10)
    ap.add_argument('--speed', type=float, default=2.0)
    ap.add_argument('--t-from', type=float, default=0.0)
    ap.add_argument('--t-to', type=float, default=1e9)
    ap.add_argument('--title', default=None)
    a = ap.parse_args()
    render(a.run_dir, a.out, a.fps, a.speed, a.t_from, a.t_to, a.title)
