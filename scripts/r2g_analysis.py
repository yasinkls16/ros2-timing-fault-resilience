"""Bir deney kosusunun (run dizini) olcumlerini ozetler ve grafiklerini cizer."""
from __future__ import annotations

import json
import math
import os
import sys

import numpy as np
import pandas as pd

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'src', 'r2g_core'))

STATE_COLORS = {'NOMINAL': '#2e9e5b', 'DEGRADED': '#e6a100', 'SAFE_STOP': '#d1352b'}


def _load(run_dir: str, name: str) -> pd.DataFrame:
    p = os.path.join(run_dir, f'{name}.csv')
    if not os.path.exists(p):
        return pd.DataFrame(columns=['t_ns', 'event', 'key', 'stamp_ns', 'value', 'extra'])
    df = pd.read_csv(p, dtype={'event': str, 'key': str, 'extra': str}, on_bad_lines='skip')
    df['value'] = pd.to_numeric(df['value'], errors='coerce')
    return df


def _stats(x, prefix: str) -> dict:
    x = np.asarray(x, dtype=float)
    x = x[np.isfinite(x)]
    if x.size == 0:
        return {f'{prefix}_n': 0}
    return {f'{prefix}_n': int(x.size), f'{prefix}_mean': round(float(x.mean()), 3),
            f'{prefix}_p50': round(float(np.percentile(x, 50)), 3),
            f'{prefix}_p95': round(float(np.percentile(x, 95)), 3),
            f'{prefix}_p99': round(float(np.percentile(x, 99)), 3), f'{prefix}_max': round(float(x.max()), 3)}


def load_run(run_dir: str) -> dict:
    d = {n: _load(run_dir, n) for n in ('sim', 'perception', 'localization', 'mapping', 'planner', 'controller',
                                         'guard', 'mission', 'monitor', 'link')}
    for name in ('events', 'resources'):
        p = os.path.join(run_dir, f'{name}.csv')
        d[name] = pd.read_csv(p) if os.path.exists(p) and os.path.getsize(p) > 0 else pd.DataFrame()
    with open(os.path.join(run_dir, 'meta.json'), encoding='utf-8') as f:
        d['meta'] = json.load(f)
    return d


def sim_state(sim: pd.DataFrame) -> pd.DataFrame:
    s = sim[sim.event == 'state'].copy()
    if s.empty:
        return pd.DataFrame(columns=['t_ns', 'v', 'x', 'y', 'th', 'w', 'col'])
    parts = s['extra'].str.split(';', expand=True).astype(float)
    return pd.DataFrame({'t_ns': s.t_ns.values, 'v': s.value.values, 'x': parts[0].values, 'y': parts[1].values,
                         'th': parts[2].values, 'w': parts[3].values, 'col': parts[4].values})


def guard_segments(guard: pd.DataFrame, t0: int, t1: int):
    """[(t_bas, t_bit, durum)] - gorev penceresine kirpilmis."""
    g = guard[guard.event == 'state'].sort_values('t_ns')
    segs = []
    rows = list(zip(g.t_ns.values, g.key.values))
    for i, (t, st) in enumerate(rows):
        te = rows[i + 1][0] if i + 1 < len(rows) else t1
        a, b = max(t, t0), min(te, t1)
        if b > a:
            segs.append((a, b, st))
    return segs


def summarize(run_dir: str) -> dict:
    d = load_run(run_dir)
    meta = d['meta']
    out = {'name': meta['name'], 'mode': meta['mode'], 'rmw': meta.get('rmw'), 'result': meta.get('result')}
    mis = d['mission']
    ms = mis[mis.event == 'mission_start']
    if ms.empty:
        out['mission_success'] = False
        _save(run_dir, out)
        return out
    t0 = int(ms.t_ns.iloc[0])
    done = mis[mis.event == 'mission_done']
    sim = d['sim']
    t1 = int(done.t_ns.iloc[0]) if not done.empty else int(sim.t_ns.max())
    out['mission_success'] = not done.empty
    out['mission_time_s'] = round((t1 - t0) / 1e9, 2)
    out['waypoints_reached'] = int((mis.event == 'reached').sum())
    out['waypoints_total'] = int(ms.value.iloc[0])
    win = lambda df: df[(df.t_ns >= t0) & (df.t_ns <= t1)]  # noqa: E731

    # --- simulator: guvenlik ve hareket
    st = win(sim_state(sim))
    out['collisions'] = int((win(sim).event == 'collision').sum())
    cl = win(sim[sim.event == 'clearance'])
    out['min_clearance_m'] = round(float(cl.value.min()), 3) if not cl.empty else None
    if len(st) > 1:
        out['path_len_m'] = round(float(np.sum(np.hypot(np.diff(st.x), np.diff(st.y)))), 2)
        out['mean_speed'] = round(out['path_len_m'] / max(1e-6, out['mission_time_s']), 3)
    cmd = win(sim[sim.event == 'cmd_rx'])
    live = cmd[cmd.key != 'SAFE_STOP']
    out.update(_stats(live.value, 'loop_age_ms'))            # olcum -> aktuator ucdan uca veri yasi
    if len(cmd) > 2:
        out.update(_stats(np.abs(np.diff(cmd.t_ns.values) / 1e6 - 50.0), 'cmd_arrival_jitter_ms'))

    # --- kontrol dongusu periyot sapmasi
    tick = win(d['controller'][d['controller'].event == 'tick'])
    out.update(_stats(np.abs(tick.value), 'ctrl_jitter_ms'))

    # --- algilama
    per = win(d['perception'])
    out.update(_stats(per[per.event == 'scan_rx'].value, 'scan_rx_age_ms'))
    out.update(_stats(per[per.event == 'scan_done'].value, 'percep_out_age_ms'))
    out['scan_processed_hz'] = round(len(per[per.event == 'scan_done']) / max(1e-6, (t1 - t0) / 1e9), 2)

    # --- konum kestirimi hatasi (gercek poz ile zaman eslestirmeli)
    est = win(d['localization'][d['localization'].event == 'est'])
    if not est.empty and len(st) > 2:
        e = est['extra'].str.split(';', expand=True).astype(float)
        ts = est.stamp_ns.values.astype(float)
        gx = np.interp(ts, st.t_ns.values.astype(float), st.x.values)
        gy = np.interp(ts, st.t_ns.values.astype(float), st.y.values)
        err = np.hypot(e[0].values - gx, e[1].values - gy)
        out['loc_err_rms_m'] = round(float(np.sqrt(np.mean(err ** 2))), 4)
        out['loc_err_max_m'] = round(float(err.max()), 4)
    lm = win(d['localization'][d['localization'].event == 'lm_update'])
    out.update(_stats(lm.value, 'lm_age_ms'))
    out['lm_rejected_old'] = int((win(d['localization']).event == 'lm_rejected_old').sum())

    # --- haritalama / planlama
    mp = win(d['mapping'])
    out['map_scans_used'] = int((mp.event == 'scan_used').sum())
    out['map_scans_skipped'] = int((mp.event == 'scan_skipped').sum())
    pl = win(d['planner'][d['planner'].event == 'plan'])
    out.update(_stats(pl.value, 'plan_ms'))
    if not pl.empty:
        out['first_plan_delay_ms'] = round(float(pl.t_ns.iloc[0] - t0) / 1e6, 1)   # hedef -> ilk plan
    early = tick[tick.t_ns <= t0 + 3e9]
    if not early.empty:
        out['startup_stall_ms'] = round(float(np.abs(early.value).max()), 1)       # ilk 3 sn'deki en uzun takilma

    # --- guard
    segs = guard_segments(d['guard'], t0, t1)
    total = max(1, t1 - t0)
    for s in ('NOMINAL', 'DEGRADED', 'SAFE_STOP'):
        out[f'guard_{s.lower()}_pct'] = round(100.0 * sum(b - a for a, b, k in segs if k == s) / total, 2)
    out['guard_transitions'] = max(0, len(segs) - 1)
    gq = win(d['guard'])
    out['qos_deadline_events'] = int((gq.event == 'qos_deadline_missed').sum())

    # --- izleme: konu basina ortalama hiz / yas
    mon = win(d['monitor'][d['monitor'].event == 'topic'])
    topics = {}
    for name, grp in mon.groupby('key'):
        ex = grp['extra'].str.split(';', expand=True).apply(pd.to_numeric, errors='coerce')
        topics[name] = {'hz': round(float(grp.value.mean()), 2), 'age_ms': round(float(ex[0].mean()), 2),
                        'age_p95_ms': round(float(ex[1].mean()), 2), 'jitter_ms': round(float(ex[2].mean()), 2)}
    out['topics'] = topics

    # --- kaynak kullanimi
    res = d['resources']
    if not res.empty:
        r = res[(res.t_ns >= t0) & (res.t_ns <= t1)]
        if not r.empty:
            per_node = r.groupby('node').agg(cpu=('cpu_pct', 'mean'), rss=('rss_mb', 'mean'))
            out['cpu_total_pct'] = round(float(per_node.cpu.sum()), 1)
            out['rss_total_mb'] = round(float(per_node.rss.sum()), 1)
            out['cpu_by_node'] = {k: round(float(v), 1) for k, v in per_node.cpu.items()}
            out['n_processes'] = int(len(per_node))

    # --- ag baglantisi
    lk = win(d['link'][d['link'].event == 'link'])
    if not lk.empty:
        link = {}
        for dirn, grp in lk.groupby('key'):
            ex = grp['extra'].str.split(';', expand=True).astype(float)
            link[dirn] = {'delay_ms': round(float(grp.value[ex[1] > 0].mean()), 2) if (ex[1] > 0).any() else None,
                          'in': int(ex[0].sum()), 'out': int(ex[1].sum()), 'dropped': int(ex[2].sum()),
                          'kbps': round(float(ex[3].mean()), 1), 'backlog_max_kb': round(float(ex[4].max()) / 1000, 1)}
        out['link'] = link

    # --- hata olaylari: tespit gecikmesi, durus mesafesi, toparlanma
    ev = d['events']
    faults = []
    if not ev.empty:
        gs = d['guard'][d['guard'].event == 'state'].sort_values('t_ns')
        stall = sim_state(sim)
        for _, e in ev.iterrows():
            if e.action in ('start', 'unfreeze', 'stress_stop'):
                kind = 'restore'
            elif e.action == 'knob' and _is_restore(e.detail):
                kind = 'restore'
            else:
                kind = 'fault'
            rec = {'t_rel': float(e.t_rel), 'action': e.action, 'detail': str(e.detail), 'kind': kind}
            after = gs[gs.t_ns > e.t_ns]
            if str(e.detail) == 'guard':
                after = after.iloc[0:0]      # bekcinin kendisi oldu: kendi kaydindan tespit suresi cikmaz
            if kind == 'fault':
                trip = after[after.value > 0]
                if not trip.empty and (trip.t_ns.iloc[0] - e.t_ns) < 15e9:
                    rec['detect_ms'] = round(float(trip.t_ns.iloc[0] - e.t_ns) / 1e6, 1)
                    rec['detect_state'] = trip.key.iloc[0]
                    rec['detect_reason'] = str(trip.extra.iloc[0])
                stop = after[after.key == 'SAFE_STOP']
                if not stop.empty and (stop.t_ns.iloc[0] - e.t_ns) < 15e9:
                    rec['stop_ms'] = round(float(stop.t_ns.iloc[0] - e.t_ns) / 1e6, 1)
                seg = stall[(stall.t_ns >= e.t_ns) & (stall.t_ns <= e.t_ns + 6e9)]
                if len(seg) > 2:
                    halted = seg[seg.v.abs() < 0.02]
                    if not halted.empty:
                        upto = seg[seg.t_ns <= halted.t_ns.iloc[0]]
                        rec['halt_ms'] = round(float(halted.t_ns.iloc[0] - e.t_ns) / 1e6, 1)
                        rec['dist_to_halt_m'] = round(float(np.sum(np.hypot(np.diff(upto.x), np.diff(upto.y)))), 3)
                    rec['dist_in_3s_m'] = round(float(np.sum(np.hypot(
                        np.diff(seg[seg.t_ns <= e.t_ns + 3e9].x), np.diff(seg[seg.t_ns <= e.t_ns + 3e9].y)))), 3)
            else:
                nom = after[after.key == 'NOMINAL']
                if not nom.empty:
                    rec['recover_ms'] = round(float(nom.t_ns.iloc[0] - e.t_ns) / 1e6, 1)
            faults.append(rec)
    out['faults'] = faults
    _save(run_dir, out)
    return out


def _is_restore(detail: str) -> bool:
    try:
        vals = json.loads(detail.split(':', 1)[1].replace(';', ','))
        return all(float(v) == 0.0 for v in vals.values())
    except Exception:
        return False


def _save(run_dir: str, out: dict) -> None:
    with open(os.path.join(run_dir, 'summary.json'), 'w', encoding='utf-8') as f:
        json.dump(out, f, indent=1, ensure_ascii=False)


def print_summary(s: dict) -> None:
    keys = ['mission_success', 'mission_time_s', 'waypoints_reached', 'collisions', 'min_clearance_m',
            'loop_age_ms_mean', 'loop_age_ms_p95', 'loop_age_ms_max', 'ctrl_jitter_ms_mean', 'ctrl_jitter_ms_p99',
            'loc_err_rms_m', 'loc_err_max_m', 'guard_nominal_pct', 'guard_degraded_pct', 'guard_safe_stop_pct',
            'cpu_total_pct', 'rss_total_mb']
    print('  ' + ' | '.join(f'{k}={s.get(k)}' for k in keys if k in s))
    for f in s.get('faults', []):
        print('   fault:', f)


# ----------------------------------------------------------------------------- grafikler


def _world_axes(ax, world_file=None):
    from r2g_core.world import World

    w = World(world_file or os.path.join(ROOT, 'simulation', 'r2g_sim', 'worlds', 'factory.yaml'))
    import matplotlib.patches as mp

    for r in w.static:
        ax.add_patch(mp.Rectangle((r[0], r[1]), r[2], r[3], color='#555555'))
    for r in w.unknown:
        ax.add_patch(mp.Rectangle((r[0], r[1]), r[2], r[3], color='#b5651d', alpha=0.9))
    ax.plot(w.landmarks[:, 0], w.landmarks[:, 1], 'o', color='#f2c200', ms=3, mec='k', mew=0.3)
    for i, (x, y) in enumerate(w.waypoints):
        ax.plot(x, y, '*', color='#0072b2', ms=11)
        ax.annotate(str(i + 1), (x, y), textcoords='offset points', xytext=(6, 6), fontsize=8, color='#0072b2')
    ax.set_xlim(0, w.w)
    ax.set_ylim(0, w.h)
    ax.set_aspect('equal')
    ax.set_xlabel('x [m]')
    ax.set_ylabel('y [m]')
    return w


def plot_run(run_dir: str, title: str | None = None) -> None:
    import matplotlib

    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    d = load_run(run_dir)
    mis = d['mission']
    ms = mis[mis.event == 'mission_start']
    if ms.empty:
        return
    t0 = int(ms.t_ns.iloc[0])
    done = mis[mis.event == 'mission_done']
    st = sim_state(d['sim'])
    t1 = int(done.t_ns.iloc[0]) if not done.empty else int(st.t_ns.max())
    rel = lambda t: (np.asarray(t, dtype=float) - t0) / 1e9  # noqa: E731
    segs = guard_segments(d['guard'], t0, t1)
    ev = d['events']
    title = title or d['meta']['name']

    # --- zaman cizelgesi
    fig, axes = plt.subplots(4, 1, figsize=(11, 8.5), sharex=True,
                             gridspec_kw={'height_ratios': [1.3, 0.35, 1.2, 1.2]})
    ax = axes[0]
    s = st[(st.t_ns >= t0) & (st.t_ns <= t1)]
    ax.plot(rel(s.t_ns), s.v, color='#0072b2', lw=1.2, label='gercek hiz v [m/s]')
    gi = d['guard'][d['guard'].event == 'inputs']
    if not gi.empty:
        gi = gi[(gi.t_ns >= t0) & (gi.t_ns <= t1)]
        ex = gi['extra'].str.split(';', expand=True).astype(float)
        ax.plot(rel(gi.t_ns), ex[4], color='#999999', lw=0.8, ls='--', label='kontrolcu istegi')
    ax.set_ylabel('hiz [m/s]')
    ax.legend(loc='upper right', fontsize=8, ncol=2)
    ax.set_title(title)
    ax = axes[1]
    for a, b, k in segs:
        ax.axvspan(rel(a), rel(b), color=STATE_COLORS.get(k, '#cccccc'))
    ax.set_yticks([])
    ax.set_ylabel('guard', rotation=0, labelpad=22, va='center')
    ax = axes[2]
    cmd = d['sim'][d['sim'].event == 'cmd_rx']
    cmd = cmd[(cmd.t_ns >= t0) & (cmd.t_ns <= t1) & (cmd.key != 'SAFE_STOP')]
    ax.plot(rel(cmd.t_ns), cmd.value, '.', ms=2, color='#d55e00', label='komut veri yasi (olcum→aktuator)')
    per = d['perception'][d['perception'].event == 'scan_done']
    per = per[(per.t_ns >= t0) & (per.t_ns <= t1)]
    ax.plot(rel(per.t_ns), per.value, '.', ms=2, color='#009e73', label='algilama cikis yasi')
    ax.set_yscale('symlog', linthresh=100)
    ax.set_ylabel('veri yasi [ms]')
    ax.legend(loc='upper right', fontsize=8, ncol=2)
    ax = axes[3]
    est = d['localization'][d['localization'].event == 'est']
    est = est[(est.t_ns >= t0) & (est.t_ns <= t1)]
    if not est.empty and len(st) > 2:
        est_xy = est['extra'].str.split(';', expand=True).astype(float)
        ts = est.stamp_ns.values.astype(float)
        err = np.hypot(est_xy[0].values - np.interp(ts, st.t_ns.values.astype(float), st.x.values),
                       est_xy[1].values - np.interp(ts, st.t_ns.values.astype(float), st.y.values))
        ax.plot(rel(est.t_ns), err, color='#cc79a7', lw=1, label='konum hatasi [m]')
        ax.plot(rel(est.t_ns), est.value, color='#555555', lw=0.8, ls=':', label='EKF sigma_xy [m]')
    cl = d['sim'][d['sim'].event == 'clearance']
    cl = cl[(cl.t_ns >= t0) & (cl.t_ns <= t1)]
    ax.plot(rel(cl.t_ns), cl.value.clip(upper=2.0), color='#56b4e9', lw=0.8, label='engel acikligi [m] (≤2)')
    ax.set_ylabel('[m]')
    ax.set_xlabel('gorev zamani [s]')
    ax.legend(loc='upper right', fontsize=8, ncol=3)
    col = d['sim'][d['sim'].event == 'collision']
    for a in axes:
        a.grid(alpha=0.25)
        if not ev.empty:
            for _, e in ev.iterrows():
                a.axvline(e.t_rel, color='k', lw=0.8, ls='--')
        for t in col.t_ns:
            a.axvline(rel(t), color='red', lw=1.5)
    if not ev.empty:
        for _, e in ev.iterrows():
            axes[0].annotate(f'{e.action} {str(e.detail)[:28]}', (e.t_rel, axes[0].get_ylim()[1]), fontsize=7,
                             rotation=90, va='top', ha='right')
    fig.tight_layout()
    fig.savefig(os.path.join(run_dir, 'timeline.png'), dpi=110)
    plt.close(fig)

    # --- yorunge
    fig, ax = plt.subplots(figsize=(11, 6.6))
    _world_axes(ax, None)
    sw = st[(st.t_ns >= t0) & (st.t_ns <= t1)]
    ax.plot(sw.x, sw.y, color='#7f7f7f', lw=2.2)      # guard kapaliysa/olmusse yorunge gri kalir
    for a, b, k in segs:
        q = st[(st.t_ns >= a) & (st.t_ns <= b)]
        ax.plot(q.x, q.y, color=STATE_COLORS.get(k, '#999999'), lw=2.2)
    if not est.empty:
        ax.plot(est_xy[0], est_xy[1], color='k', lw=0.6, ls=':', label='kestirim')
    for t in col.t_ns:
        q = st.iloc[(st.t_ns - t).abs().argmin()]
        ax.plot(q.x, q.y, 'x', color='red', ms=12, mew=3)
    if not ev.empty:
        for _, e2 in ev.iterrows():
            q = st.iloc[(st.t_ns - e2.t_ns).abs().argmin()]
            ax.plot(q.x, q.y, 'v', color='k', ms=7)
            ax.annotate(f'{e2.action}', (q.x, q.y), textcoords='offset points', xytext=(5, 5), fontsize=7)
    import matplotlib.lines as ml

    hs = [ml.Line2D([], [], color=c, lw=3, label=k) for k, c in STATE_COLORS.items()]
    hs.append(ml.Line2D([], [], color='#7f7f7f', lw=3, label='guard yok'))
    hs.append(ml.Line2D([], [], color='k', lw=0.8, ls=':', label='EKF kestirimi'))
    hs.append(ml.Line2D([], [], color='red', marker='x', lw=0, ms=9, mew=3, label='carpisma'))
    ax.legend(handles=hs, loc='upper center', ncol=6, fontsize=8, bbox_to_anchor=(0.5, 1.09))
    ax.set_title(title, y=1.09)
    fig.tight_layout()
    fig.savefig(os.path.join(run_dir, 'trajectory.png'), dpi=110)
    plt.close(fig)


if __name__ == '__main__':
    for rd in sys.argv[1:]:
        print_summary(summarize(rd))
        plot_run(rd)
