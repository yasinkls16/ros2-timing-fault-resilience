#!/usr/bin/env python
"""Tum deney kosularini toplar: results/summary.csv, results/tables/*.md, results/figures/*.png

    pixi run python scripts/analyze.py            # mevcut summary.json'lari kullan
    pixi run python scripts/analyze.py --redo     # ham CSV'lerden yeniden ozetle
"""
from __future__ import annotations

import argparse
import glob
import json
import os
import re
import sys

import matplotlib

matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
import pandas as pd  # noqa: E402
import yaml  # noqa: E402

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import r2g_analysis as ra  # noqa: E402

ROOT = ra.ROOT
RES = os.path.join(ROOT, 'results')
FIG = os.path.join(RES, 'figures')
TAB = os.path.join(RES, 'tables')
C = {'blue': '#0072b2', 'orange': '#d55e00', 'green': '#009e73', 'yellow': '#e69f00', 'pink': '#cc79a7',
     'sky': '#56b4e9', 'grey': '#7f7f7f', 'red': '#d1352b'}

LABELS = {
    'ok': 'Görev başarısı', 'mission_time_s': 'Görev süresi [s]', 'collisions': 'Çarpışma',
    'min_clearance_m': 'En küçük açıklık [m]', 'loop_age_ms_mean': 'Döngü veri yaşı ort. [ms]',
    'loop_age_ms_p95': 'Döngü veri yaşı p95 [ms]', 'loop_age_ms_p99': 'Döngü veri yaşı p99 [ms]',
    'loop_age_ms_max': 'Döngü veri yaşı maks [ms]', 'ctrl_jitter_ms_mean': 'Kontrol jitter ort. [ms]',
    'ctrl_jitter_ms_p99': 'Kontrol jitter p99 [ms]', 'ctrl_jitter_ms_max': 'Kontrol jitter maks [ms]',
    'cpu_total_pct': 'CPU toplam [% çekirdek]', 'rss_total_mb': 'Bellek (RSS) [MB]', 'n_processes': 'Süreç sayısı',
    'loc_err_rms_m': 'Konum hatası RMS [m]', 'loc_err_max_m': 'Konum hatası maks [m]',
    'percep_out_age_ms_mean': 'Algılama çıkış yaşı ort. [ms]', 'scan_processed_hz': 'İşlenen tarama [Hz]',
    'scan_rx_age_ms_mean': 'Tarama giriş yaşı ort. [ms]', 'scan_rx_age_ms_p95': 'Tarama giriş yaşı p95 [ms]',
    'scan_rx_age_ms_max': 'Tarama giriş yaşı maks [ms]', 'lm_age_ms_mean': 'Reflektör gözlem yaşı [ms]',
    'guard_nominal_pct': 'NOMINAL [%]', 'guard_degraded_pct': 'DEGRADED [%]', 'guard_safe_stop_pct': 'SAFE_STOP [%]',
    'qos_deadline_events': 'DDS deadline olayı', 'link_up_delay_ms': 'Uplink gecikme [ms]',
    'link_up_dropped': 'Uplink düşen', 'link_down_dropped': 'Downlink düşen', 'link_up_kbps': 'Uplink [kbps]',
    'link_up_backlog_max_kb': 'Uplink kuyruk maks [kB]', 'map_scans_skipped': 'Atlanan tarama (harita)',
    'lm_rejected_old': 'Reddedilen eski gözlem', 'fault_detect_ms': 'Tespit [ms]',
    'fault_detect_reason': 'Tespit nedeni', 'fault_stop_ms': 'SAFE_STOP [ms]', 'fault_halt_ms': 'Tam duruş [ms]',
    'fault_dist_to_halt_m': 'Duruş mesafesi [m]', 'fault_dist_in_3s_m': '3 sn içinde kat edilen [m]',
    'restore_recover_ms': 'Toparlanma [ms]', 'waypoints': 'Yol noktası',
    'first_plan_delay_ms': 'Hedef→ilk plan [ms]', 'startup_stall_ms': 'İlk 3 sn en uzun takılma [ms]',
}
TABLE_COLS = {
    'E1': ['ok', 'mission_time_s', 'loop_age_ms_mean', 'loop_age_ms_p95', 'loop_age_ms_max', 'ctrl_jitter_ms_mean',
           'ctrl_jitter_ms_p99', 'cpu_total_pct', 'rss_total_mb', 'n_processes', 'loc_err_rms_m'],
    'E2': ['ok', 'mission_time_s', 'collisions', 'ctrl_jitter_ms_p99', 'ctrl_jitter_ms_max', 'loop_age_ms_p95',
           'loop_age_ms_max', 'percep_out_age_ms_mean', 'scan_processed_hz', 'guard_degraded_pct',
           'guard_safe_stop_pct'],
    'E3': ['ok', 'mission_time_s', 'collisions', 'min_clearance_m', 'scan_rx_age_ms_mean', 'scan_rx_age_ms_max',
           'scan_processed_hz', 'lm_age_ms_mean', 'loc_err_rms_m', 'guard_degraded_pct'],
    'E4': ['ok', 'waypoints', 'mission_time_s', 'collisions', 'min_clearance_m', 'loop_age_ms_mean',
           'guard_nominal_pct', 'guard_degraded_pct', 'guard_safe_stop_pct', 'qos_deadline_events', 'loc_err_rms_m'],
    'E5': ['ok', 'waypoints', 'mission_time_s', 'collisions', 'min_clearance_m', 'loop_age_ms_p95',
           'guard_nominal_pct', 'guard_degraded_pct', 'guard_safe_stop_pct', 'qos_deadline_events',
           'link_up_dropped', 'link_down_dropped', 'loc_err_rms_m'],
    'E6': ['ok', 'waypoints', 'mission_time_s', 'collisions', 'link_up_delay_ms', 'link_up_dropped', 'link_up_kbps',
           'link_up_backlog_max_kb', 'loop_age_ms_mean', 'guard_nominal_pct', 'guard_safe_stop_pct',
           'loc_err_rms_m'],
    'E7': ['ok', 'mission_time_s', 'collisions', 'min_clearance_m', 'fault_detect_ms', 'fault_detect_reason',
           'fault_stop_ms', 'fault_dist_to_halt_m', 'fault_dist_in_3s_m', 'restore_recover_ms'],
    'E8': ['ok', 'mission_time_s', 'collisions', 'loc_err_rms_m', 'loc_err_max_m', 'lm_rejected_old',
           'map_scans_skipped', 'guard_degraded_pct', 'guard_safe_stop_pct', 'fault_detect_ms', 'fault_stop_ms',
           'restore_recover_ms'],
    'E9': ['ok', 'mission_time_s', 'loop_age_ms_mean', 'loop_age_ms_p95', 'loop_age_ms_max', 'ctrl_jitter_ms_p99',
           'cpu_total_pct', 'rss_total_mb'],
    'E11': ['ok', 'mission_time_s', 'first_plan_delay_ms', 'startup_stall_ms', 'loop_age_ms_max',
            'guard_degraded_pct'],
    'E10': ['ok', 'mission_time_s', 'collisions', 'ctrl_jitter_ms_mean', 'ctrl_jitter_ms_p99', 'ctrl_jitter_ms_max',
            'loop_age_ms_p95', 'loop_age_ms_max', 'guard_degraded_pct', 'guard_safe_stop_pct'],
}


def flatten(s: dict) -> dict:
    out = {k: v for k, v in s.items() if not isinstance(v, (dict, list))}
    for d, v in (s.get('link') or {}).items():
        for k, x in v.items():
            out[f'link_{d}_{k}'] = x
    faults = s.get('faults') or []
    f = next((x for x in faults if x['kind'] == 'fault'), None)
    r = next((x for x in faults if x['kind'] == 'restore'), None)
    if f:
        for k in ('detect_ms', 'detect_reason', 'stop_ms', 'halt_ms', 'dist_to_halt_m', 'dist_in_3s_m'):
            out[f'fault_{k}'] = f.get(k)
    if r:
        out['restore_recover_ms'] = r.get('recover_ms')
    for t, v in (s.get('topics') or {}).items():
        out[f'hz{t.replace("/", "_")}'] = v['hz']
    return out


def collect(redo: bool) -> pd.DataFrame:
    rows = []
    for rd in sorted(glob.glob(os.path.join(RES, 'runs', '*', '*'))):
        if not os.path.isdir(rd) or not os.path.exists(os.path.join(rd, 'meta.json')):
            continue
        sp = os.path.join(rd, 'summary.json')
        if redo or not os.path.exists(sp):
            s = ra.summarize(rd)
        else:
            with open(sp, encoding='utf-8') as f:
                s = json.load(f)
        row = flatten(s)
        row['exp'] = os.path.basename(os.path.dirname(rd))
        m = re.match(r'(.+)__r(\d+)$', os.path.basename(rd))
        row['run'], row['rep'] = (m.group(1), int(m.group(2))) if m else (os.path.basename(rd), 1)
        row['ok'] = bool(s.get('mission_success'))
        row['waypoints'] = f"{s.get('waypoints_reached', 0)}/{s.get('waypoints_total', '?')}"
        rows.append(row)
    return pd.DataFrame(rows)


def _fmt(vals: pd.Series, col: str) -> str:
    if col == 'ok':
        return f'{int(vals.sum())}/{len(vals)}'
    v = vals.dropna()
    if v.empty:
        return '–'
    num = pd.to_numeric(v, errors='coerce')
    if num.isna().any():
        return ' / '.join(sorted(set(map(str, v))))
    v = num.astype(float)
    m = float(v.mean())
    digits = 3 if abs(m) < 1 else (2 if abs(m) < 10 else (1 if abs(m) < 1000 else 0))
    if len(v) > 1 and v.std() > 0:
        return f'{m:.{digits}f} ± {v.std():.{digits}f}'
    return f'{m:.{digits}f}'


def tables(df: pd.DataFrame, suite: dict) -> None:
    os.makedirs(TAB, exist_ok=True)
    for exp, spec in suite['experiments'].items():
        sub = df[df.exp == exp]
        if sub.empty:
            continue
        cols = [c for c in TABLE_COLS[exp.split('_')[0]] if c in sub.columns]
        order = [r['name'] for r in spec['runs']]
        lines = [f'**{exp} — {spec["title"]}** (tekrar: {spec.get("repeats", 1)})', '',
                 '| Koşu | ' + ' | '.join(LABELS.get(c, c) for c in cols) + ' |', '|---' * (len(cols) + 1) + '|']
        for name in order:
            g = sub[sub.run == name]
            if g.empty:
                continue
            lines.append(f'| `{name}` | ' + ' | '.join(_fmt(g[c], c) for c in cols) + ' |')
        with open(os.path.join(TAB, f'{exp}.md'), 'w', encoding='utf-8') as f:
            f.write('\n'.join(lines) + '\n')


# ----------------------------------------------------------------------------- sekiller


def _agg(df, exp, col):
    sub = df[df.exp == exp]
    if col not in sub.columns:
        return pd.Series(dtype=float), pd.Series(dtype=float)
    g = pd.to_numeric(sub[col], errors='coerce').groupby(sub['run'], sort=False)
    return g.mean(), g.std().fillna(0)


def _bars(ax, names, mean, std, color, ylabel, labels=None, title=None):
    x = np.arange(len(names))
    vals = [mean.get(n, np.nan) for n in names]
    ax.bar(x, vals, yerr=[std.get(n, 0) for n in names], color=color, capsize=3, edgecolor='k', lw=0.5)
    ax.set_xticks(x)
    ax.set_xticklabels(labels or names, rotation=25, ha='right', fontsize=8)
    ax.set_ylabel(ylabel)
    ax.grid(axis='y', alpha=0.3)
    for xi, v in zip(x, vals):
        if v == v:
            ax.annotate(f'{v:.3g}', (xi, v), ha='center', va='bottom', fontsize=7, xytext=(0, 2),
                        textcoords='offset points')
    if title:
        ax.set_title(title, fontsize=10)


def _save(fig, name):
    os.makedirs(FIG, exist_ok=True)
    fig.tight_layout()
    fig.savefig(os.path.join(FIG, name), dpi=120)
    plt.close(fig)


def fig_e1(df):
    exp = 'E1_deployment'
    if (df.exp == exp).sum() == 0:
        return
    names = ['central_single', 'central_multi', 'distributed', 'split_edge', 'split_cloud']
    lab = ['merkezi\n(tek iş parç.)', 'merkezi\n(çok iş parç.)', 'dağıtık\n(9 süreç)', 'robot+edge\n(20 ms hat)',
           'robot+bulut\n(20 ms hat)']
    fig, axs = plt.subplots(1, 4, figsize=(15, 3.9))
    for ax, col, color, yl in ((axs[0], 'loop_age_ms_mean', C['blue'], 'ölçüm→aktüatör veri yaşı, ort. [ms]'),
                               (axs[1], 'ctrl_jitter_ms_p99', C['orange'], 'kontrol periyodu sapması p99 [ms]'),
                               (axs[2], 'cpu_total_pct', C['green'], 'CPU [% tek çekirdek]'),
                               (axs[3], 'rss_total_mb', C['pink'], 'bellek (RSS) [MB]')):
        m, s = _agg(df, exp, col)
        _bars(ax, names, m, s, color, yl, lab)
    fig.suptitle('E1 — Yerleşim karşılaştırması (hatasız, 3 tekrar ortalaması ± std)', fontsize=11)
    _save(fig, 'E1_deployment.png')


def fig_e2(df):
    exp = 'E2_compute_load'
    if (df.exp == exp).sum() == 0:
        return
    loads = [0, 60, 120]
    series = {'merkezi, tek iş parçacığı': ['central_single_load0', 'central_single_load60', 'central_single_load120'],
              'merkezi, çok iş parçacığı': ['central_single_load0', 'central_multi_load60', 'central_multi_load120'],
              'dağıtık (ayrı süreçler)': ['distributed_load0', 'distributed_load60', 'distributed_load120']}
    fig, axs = plt.subplots(1, 3, figsize=(14, 3.9))
    for ax, col, yl in ((axs[0], 'ctrl_jitter_ms_p99', 'kontrol periyodu sapması p99 [ms]'),
                        (axs[1], 'loop_age_ms_p95', 'döngü veri yaşı p95 [ms]'),
                        (axs[2], 'mission_time_s', 'görev süresi [s]')):
        m, s = _agg(df, exp, col)
        for (lab, runs), color, mk in zip(series.items(), (C['orange'], C['yellow'], C['blue']), 'os^'):
            ax.errorbar(loads, [m.get(r, np.nan) for r in runs], yerr=[s.get(r, 0) for r in runs], color=color,
                        marker=mk, capsize=3, label=lab)
        ax.set_xlabel('algılama işlem süresi [ms/tarama]')
        ax.set_ylabel(yl)
        ax.set_xticks(loads)
        ax.grid(alpha=0.3)
    axs[0].legend(fontsize=8)
    fig.suptitle('E2 — Ağır algılama yükünün kontrol döngüsüne etkisi (tarama periyodu 100 ms)', fontsize=11)
    _save(fig, 'E2_compute_load.png')


def fig_e3(df):
    exp = 'E3_qos_queue'
    if (df.exp == exp).sum() == 0:
        return
    names = ['be_depth1', 'be_depth5', 'be_depth20', 'rel_depth1', 'rel_depth5', 'rel_depth20']
    lab = ['BEST_EFFORT\nderinlik 1', 'BEST_EFFORT\nderinlik 5', 'BEST_EFFORT\nderinlik 20', 'RELIABLE\nderinlik 1',
           'RELIABLE\nderinlik 5', 'RELIABLE\nderinlik 20']
    fig, axs = plt.subplots(1, 3, figsize=(14, 3.9))
    for ax, col, color, yl in ((axs[0], 'scan_rx_age_ms_mean', C['orange'], 'işlenen taramanın yaşı, ort. [ms]'),
                               (axs[1], 'mission_time_s', C['blue'], 'görev süresi [s]'),
                               (axs[2], 'min_clearance_m', C['green'], 'en küçük engel açıklığı [m]')):
        m, s = _agg(df, exp, col)
        _bars(ax, names, m, s, color, yl, lab)
    fig.suptitle('E3 — Yavaş abonede (130 ms/tarama, kaynak 10 Hz) QoS seçiminin gerçek etkisi', fontsize=11)
    _save(fig, 'E3_qos_queue.png')


def _sweep(df, exp, groups, xs, cols, xlabel, title, fname):
    if (df.exp == exp).sum() == 0:
        return
    fig, axs = plt.subplots(1, len(cols), figsize=(4.6 * len(cols), 3.9))
    for ax, (col, yl) in zip(np.atleast_1d(axs), cols):
        m, _ = _agg(df, exp, col)
        for (lab, runs, color, mk) in groups:
            pts = [(x, m.get(r, np.nan)) for x, r in zip(xs[lab] if isinstance(xs, dict) else xs, runs)]
            ax.plot([p[0] for p in pts], [p[1] for p in pts], color=color, marker=mk, label=lab)
        ax.set_xlabel(xlabel)
        ax.set_ylabel(yl)
        ax.grid(alpha=0.3)
    np.atleast_1d(axs)[0].legend(fontsize=8)
    fig.suptitle(title, fontsize=11)
    _save(fig, fname)


def fig_e4(df):
    groups = [('robot+edge (döngü robotta)', ['edge_d0', 'edge_d100', 'edge_d200', 'edge_d400'], C['blue'], 'o'),
              ('robot+bulut (döngü ağ üstünden)', ['cloud_d0', 'cloud_d50', 'cloud_d100', 'cloud_d200', 'cloud_d400'],
               C['orange'], 's'),
              ('robot+bulut, yaş kontrolü KAPALI', ['cloud_d100_noage', 'cloud_d200_noage', 'cloud_d400_noage'],
               C['red'], 'x')]
    xs = {groups[0][0]: [0, 100, 200, 400], groups[1][0]: [0, 50, 100, 200, 400], groups[2][0]: [100, 200, 400]}
    _sweep(df, 'E4_link_delay', groups, xs,
           [('loop_age_ms_mean', 'döngü veri yaşı ort. [ms]'), ('mission_time_s', 'görev süresi [s] (100 = bitmedi)'),
            ('guard_safe_stop_pct', 'SAFE_STOP süresi [%]'), ('min_clearance_m', 'en küçük açıklık [m]'),
            ('collisions', 'çarpışma sayısı')],
           'tek yön hat gecikmesi [ms]', 'E4 — Ağ gecikmesine dayanıklılık: kontrol döngüsünün kapandığı yer',
           'E4_link_delay.png')


def fig_e5(df):
    groups = [('robot+edge', ['edge_loss10', 'edge_loss30', 'edge_loss60'], C['blue'], 'o'),
              ('robot+bulut', ['cloud_loss10', 'cloud_loss30', 'cloud_loss60'], C['orange'], 's')]
    _sweep(df, 'E5_link_loss', groups, [10, 30, 60],
           [('mission_time_s', 'görev süresi [s]'), ('guard_degraded_pct', 'DEGRADED süresi [%]'),
            ('guard_safe_stop_pct', 'SAFE_STOP süresi [%]'), ('loc_err_rms_m', 'konum hatası RMS [m]')],
           'paket kaybı [%]', 'E5 — Paket kaybına dayanıklılık', 'E5_link_loss.png')


def fig_e6(df):
    exp = 'E6_bandwidth'
    if (df.exp == exp).sum() == 0:
        return
    names = ['cloud_unlimited', 'cloud_300k_fifo_q64', 'cloud_300k_fifo_q6', 'cloud_300k_prio_q6']
    lab = ['sınırsız', '300 kbps\nFIFO, 64 kB kuyruk', '300 kbps\nFIFO, 6 kB kuyruk', '300 kbps\nöncelikli, 6 kB']
    fig, axs = plt.subplots(1, 4, figsize=(15, 3.9))
    for ax, col, color, yl in ((axs[0], 'link_up_delay_ms', C['orange'], 'uplink gecikmesi ort. [ms]'),
                               (axs[1], 'loop_age_ms_mean', C['blue'], 'döngü veri yaşı ort. [ms]'),
                               (axs[2], 'guard_safe_stop_pct', C['red'], 'SAFE_STOP süresi [%]'),
                               (axs[3], 'mission_time_s', C['green'], 'görev süresi [s] (100 = bitmedi)')):
        m, s = _agg(df, exp, col)
        _bars(ax, names, m, s, color, yl, lab)
    fig.suptitle('E6 — Bant genişliği paylaşımı (talep ≈ 520 kbps: lidar + odometri; hat 300 kbps)', fontsize=11)
    _save(fig, 'E6_bandwidth.png')


def fig_e7(df):
    exp = 'E7_node_crash'
    sub = df[df.exp == exp].set_index('run')
    if sub.empty:
        return
    fig, axs = plt.subplots(1, 3, figsize=(15, 4.2))
    order = [n for n in ['kill_controller', 'freeze_controller', 'kill_localization', 'freeze_localization',
                         'kill_guard_basewatchdog'] if n in sub.index]
    lab = [n.replace('_', '\n') for n in order]
    x = np.arange(len(order))
    det = [sub.loc[n].get('fault_detect_ms', np.nan) for n in order]
    stp = [sub.loc[n].get('fault_stop_ms', np.nan) for n in order]
    hlt = [sub.loc[n].get('fault_halt_ms', np.nan) for n in order]
    axs[0].bar(x - 0.27, det, 0.27, color=C['yellow'], label='ilk tespit (DEGRADED)', edgecolor='k', lw=0.5)
    axs[0].bar(x, stp, 0.27, color=C['red'], label='SAFE_STOP kararı', edgecolor='k', lw=0.5)
    axs[0].bar(x + 0.27, hlt, 0.27, color=C['grey'], label='robot tam durdu', edgecolor='k', lw=0.5)
    axs[0].set_xticks(x)
    axs[0].set_xticklabels(lab, fontsize=8)
    axs[0].set_ylabel('hata anından itibaren [ms]')
    axs[0].legend(fontsize=8)
    axs[0].grid(axis='y', alpha=0.3)
    axs[0].set_title('Tespit ve tepki süreleri', fontsize=10)
    pairs = [('kill_controller', 'kill_controller_noguard'), ('kill_localization', 'kill_localization_noguard'),
             ('kill_guard_basewatchdog', 'kill_guard_nowatchdog')]
    pairs = [p for p in pairs if p[0] in sub.index and p[1] in sub.index]
    x = np.arange(len(pairs))
    axs[1].bar(x - 0.2, [sub.loc[a].get('fault_dist_in_3s_m', np.nan) for a, _ in pairs], 0.4, color=C['green'],
               label='korumalı', edgecolor='k', lw=0.5)
    axs[1].bar(x + 0.2, [sub.loc[b].get('fault_dist_in_3s_m', np.nan) for _, b in pairs], 0.4, color=C['red'],
               label='korumasız', edgecolor='k', lw=0.5)
    axs[1].set_xticks(x)
    axs[1].set_xticklabels(['kontrolcü çöktü\n(guard var / yok)', 'lokalizasyon çöktü\n(guard var / yok)',
                            'guard çöktü\n(sürücü gözcüsü var / yok)'][:len(pairs)], fontsize=8)
    axs[1].set_ylabel('hatadan sonraki 3 sn içinde kontrolsüz gidilen yol [m]')
    axs[1].legend(fontsize=8)
    axs[1].grid(axis='y', alpha=0.3)
    axs[1].set_title('Hata sonrası kontrolsüz hareket', fontsize=10)
    axs[2].bar(x - 0.2, [sub.loc[a].collisions for a, _ in pairs], 0.4, color=C['green'], edgecolor='k', lw=0.5)
    axs[2].bar(x + 0.2, [sub.loc[b].collisions for _, b in pairs], 0.4, color=C['red'], edgecolor='k', lw=0.5)
    axs[2].set_xticks(x)
    axs[2].set_xticklabels(['kontrolcü', 'lokalizasyon', 'guard'][:len(pairs)], fontsize=8)
    axs[2].set_ylabel('çarpışma sayısı')
    axs[2].grid(axis='y', alpha=0.3)
    axs[2].set_title('Çarpışmalar (yeşil: korumalı, kırmızı: korumasız)', fontsize=10)
    fig.suptitle('E7 — Düğüm çökmesi: tespit, güvenli tepki ve korumanın etkisi', fontsize=11)
    _save(fig, 'E7_node_crash.png')


def fig_e8(df):
    exp = 'E8_sensor_time'
    if (df.exp == exp).sum() == 0:
        return
    names = ['skew_m250', 'skew_m100', 'skew_0', 'skew_p100', 'skew_p250']
    xs = [-250, -100, 0, 100, 250]
    fig, axs = plt.subplots(1, 3, figsize=(14, 3.9))
    for ax, col, color, yl in ((axs[0], 'loc_err_rms_m', C['pink'], 'konum hatası RMS [m]'),
                               (axs[1], 'loc_err_max_m', C['orange'], 'konum hatası maks [m]'),
                               (axs[2], 'guard_degraded_pct', C['yellow'], 'DEGRADED süresi [%]')):
        m, _ = _agg(df, exp, col)
        ax.plot(xs, [m.get(n, np.nan) for n in names], color=color, marker='o')
        ax.set_xlabel('lidar saatinin kayması [ms]  (− geride, + ileride)')
        ax.set_ylabel(yl)
        ax.grid(alpha=0.3)
    fig.suptitle('E8 — Sensörler arası saat kaymasının füzyona ve tazelik denetimine etkisi', fontsize=11)
    _save(fig, 'E8_clock_skew.png')


def fig_e9(df):
    exp = 'E9_dds_vendor'
    if (df.exp == exp).sum() == 0:
        return
    names, lab = ['fastdds', 'cyclonedds'], ['Fast DDS', 'Cyclone DDS']
    fig, axs = plt.subplots(1, 4, figsize=(13, 3.6))
    for ax, col, color, yl in ((axs[0], 'loop_age_ms_mean', C['blue'], 'döngü veri yaşı ort. [ms]'),
                               (axs[1], 'ctrl_jitter_ms_p99', C['orange'], 'kontrol jitter p99 [ms]'),
                               (axs[2], 'cpu_total_pct', C['green'], 'CPU [% tek çekirdek]'),
                               (axs[3], 'rss_total_mb', C['pink'], 'bellek (RSS) [MB]')):
        m, s = _agg(df, exp, col)
        _bars(ax, names, m, s, color, yl, lab)
    fig.suptitle('E9 — DDS uygulaması karşılaştırması (dağıtık yerleşim, 3 tekrar)', fontsize=11)
    _save(fig, 'E9_dds_vendor.png')


def fig_e10(df):
    exp = 'E10_cpu_contention'
    if (df.exp == exp).sum() == 0:
        return
    names = ['cores2_idle', 'cores2_stress', 'cores2_stress_prio']
    lab = ['2 çekirdek\nyük yok', '2 çekirdek\n+6 yük süreci', '2 çekirdek +6 yük\nkritik düğümler\nyüksek öncelik']
    fig, axs = plt.subplots(1, 4, figsize=(14, 4.0))
    for ax, col, color, yl in ((axs[0], 'ctrl_jitter_ms_p99', C['orange'], 'kontrol jitter p99 [ms]'),
                               (axs[1], 'loop_age_ms_p95', C['blue'], 'döngü veri yaşı p95 [ms]'),
                               (axs[2], 'guard_safe_stop_pct', C['red'], 'SAFE_STOP süresi [%]'),
                               (axs[3], 'mission_time_s', C['green'], 'görev süresi [s]')):
        m, s = _agg(df, exp, col)
        _bars(ax, names, m, s, color, yl, lab)
    fig.suptitle('E10 — İşlemci çekişmesi ve süreç önceliğinin etkisi', fontsize=11)
    _save(fig, 'E10_cpu_contention.png')


def fig_e11(df):
    exp = 'E11_startup_discovery'
    if (df.exp == exp).sum() == 0:
        return
    names = ['fastdds_shm_ungated', 'fastdds_udp_ungated', 'cyclonedds_ungated', 'fastdds_shm_gated']
    lab = ['Fast DDS (SHM)\nhemen başla', 'Fast DDS (UDP)\nhemen başla', 'Cyclone DDS\nhemen başla',
           'Fast DDS (SHM)\nhazır olunca başla']
    fig, axs = plt.subplots(1, 3, figsize=(13, 3.9))
    for ax, col, color, yl in ((axs[0], 'first_plan_delay_ms', C['blue'], 'hedef → ilk plan [ms]'),
                               (axs[1], 'startup_stall_ms', C['red'], 'ilk 3 sn içindeki en uzun takılma [ms]'),
                               (axs[2], 'guard_degraded_pct', C['yellow'], 'DEGRADED süresi [%]')):
        m, s = _agg(df, exp, col)
        _bars(ax, names, m, s, color, yl, lab)
    fig.suptitle('E11 — Açılışta keşif gecikmesi ve eşleşme anındaki sistem geneli takılma', fontsize=11)
    _save(fig, 'E11_startup_discovery.png')


def fig_qos_bench():
    files = sorted(glob.glob(os.path.join(RES, 'qos_bench', '*.csv')))
    if not files:
        return
    b = pd.concat([pd.read_csv(f) for f in files], ignore_index=True)
    b['rmw'] = b['rmw'].str.replace('rmw_', '').str.replace('_cpp', '')
    b.to_csv(os.path.join(RES, 'qos_bench', 'all.csv'), index=False)
    fig, axs = plt.subplots(1, 4, figsize=(16, 4.0))
    a = b[b.group == 'A_payload']
    styles = {('fastrtps', 'BEST_EFFORT'): (C['blue'], 'o', '--'), ('fastrtps', 'RELIABLE'): (C['blue'], 's', '-'),
              ('cyclonedds', 'BEST_EFFORT'): (C['orange'], 'o', '--'), ('cyclonedds', 'RELIABLE'): (C['orange'], 's', '-')}
    for (rmw, rel), g in a.groupby(['rmw', 'reliability']):
        col, mk, ls = styles.get((rmw, rel), (C['grey'], 'x', ':'))
        g = g.sort_values('size')
        axs[0].plot(g['size'] / 1000, g.lat_p50_ms, color=col, marker=mk, ls=ls, label=f'{rmw} {rel}')
        axs[1].plot(g['size'] / 1000, g.loss_pct, color=col, marker=mk, ls=ls, label=f'{rmw} {rel}')
    for ax, yl in ((axs[0], 'gecikme medyan [ms]'), (axs[1], 'kayıp [%]')):
        ax.set_xscale('log')
        ax.set_xlabel('mesaj boyutu [kB] (50 Hz)')
        ax.set_ylabel(yl)
        ax.grid(alpha=0.3, which='both')
    axs[0].set_yscale('log')
    axs[0].legend(fontsize=7)
    axs[0].set_title('A) Boyuta göre gecikme', fontsize=10)
    axs[1].set_title('A) Boyuta göre kayıp', fontsize=10)
    s = b[b.group == 'B_slow_sub']
    for (rmw, rel), g in s.groupby(['rmw', 'reliability']):
        col, mk, ls = styles.get((rmw, rel), (C['grey'], 'x', ':'))
        g = g.sort_values('depth')
        axs[2].plot(g.depth, g.lat_mean_ms, color=col, marker=mk, ls=ls, label=f'{rmw} {rel}')
        axs[3].plot(g.depth, g.loss_pct, color=col, marker=mk, ls=ls, label=f'{rmw} {rel}')
    for ax, yl in ((axs[2], 'işlenen verinin yaşı ort. [ms]'), (axs[3], 'kayıp [%]')):
        ax.set_xscale('log')
        ax.set_xlabel('KEEP_LAST derinliği\n(yayın 100 Hz, abone 30 ms/mesaj)')
        ax.set_ylabel(yl)
        ax.grid(alpha=0.3, which='both')
    axs[2].set_yscale('log')
    axs[2].set_title('B) Yavaş abone: veri yaşı', fontsize=10)
    axs[3].set_title('B) Yavaş abone: kayıp', fontsize=10)
    fig.suptitle('QoS mikro-kıyaslama (ayrı süreçlerde 1 yayıncı + 1 abone)', fontsize=11)
    _save(fig, 'QoS_bench.png')
    os.makedirs(TAB, exist_ok=True)
    cols = ['group', 'rmw', 'size', 'rate_hz', 'reliability', 'depth', 'sub_proc_ms', 'received', 'sent', 'loss_pct',
            'lat_mean_ms', 'lat_p50_ms', 'lat_p99_ms', 'lat_max_ms', 'throughput_mbps']
    with open(os.path.join(TAB, 'QoS_bench.md'), 'w', encoding='utf-8') as f:
        f.write('| ' + ' | '.join(cols) + ' |\n' + '|---' * len(cols) + '|\n')
        for _, r in b.sort_values(['group', 'rmw', 'reliability', 'size', 'depth']).iterrows():
            f.write('| ' + ' | '.join(str(r[c]) for c in cols) + ' |\n')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--redo', action='store_true')
    ap.add_argument('--plots', action='store_true', help='her kosu icin timeline/trajectory grafiklerini de yenile')
    a = ap.parse_args()
    df = collect(a.redo)
    if a.plots:
        for rd in sorted(glob.glob(os.path.join(RES, 'runs', '*', '*'))):
            if os.path.exists(os.path.join(rd, 'meta.json')):
                ra.plot_run(rd)
    if df.empty:
        print('kosu bulunamadi')
        return
    first = ['exp', 'run', 'rep', 'ok', 'waypoints']
    df = df[first + [c for c in df.columns if c not in first]]
    df.to_csv(os.path.join(RES, 'summary.csv'), index=False)
    with open(os.path.join(ROOT, 'scenarios', 'suite.yaml'), encoding='utf-8') as f:
        suite = yaml.safe_load(f)
    tables(df, suite)
    for fn in (fig_e1, fig_e2, fig_e3, fig_e4, fig_e5, fig_e6, fig_e7, fig_e8, fig_e9, fig_e10, fig_e11):
        fn(df)
    fig_qos_bench()
    print(f'{len(df)} kosu -> results/summary.csv, tables/, figures/')


if __name__ == '__main__':
    main()
