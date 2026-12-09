"""QoS mikro-kiyaslama: ayri sureclerde bir yayinci + bir abone; gecikme, kayip ve veri hacmi olcer.

Iki soruya deneysel yanit arar:
  A) Mesaj boyutu buyudukce gecikme / kayip / throughput nasil degisir? (RELIABLE ve BEST_EFFORT)
  B) Abone yayincidan YAVAS oldugunda guvenilirlik ve kuyruk derinligi (KEEP_LAST N) gercekte ne yapar?

    pixi run python -m r2g_chaos.qos_bench --out results/qos_bench/fastdds.csv
"""
from __future__ import annotations

import argparse
import csv
import json
import os
import subprocess
import sys
import time


def _qos(reliable: bool, depth: int):
    from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy

    return QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=depth,
                      reliability=ReliabilityPolicy.RELIABLE if reliable else ReliabilityPolicy.BEST_EFFORT)


def run_pub(a) -> None:
    import rclpy
    from sensor_msgs.msg import CompressedImage

    from r2g_core.common import enable_fine_timer

    enable_fine_timer()
    rclpy.init()
    node = rclpy.create_node('qos_bench_pub')
    pub = node.create_publisher(CompressedImage, '/qos_bench', _qos(a.reliable, a.depth))
    payload = bytes(a.size)
    t_wait = time.monotonic() + 8.0
    while pub.get_subscription_count() == 0 and time.monotonic() < t_wait:
        rclpy.spin_once(node, timeout_sec=0.05)
    time.sleep(0.3)
    n = int(a.rate * a.duration)
    period = 1.0 / a.rate
    t0 = time.perf_counter()
    msg = CompressedImage()
    msg.data = payload
    for k in range(n):
        target = t0 + k * period
        while time.perf_counter() < target:
            time.sleep(0.0002)
        msg.header.stamp = node.get_clock().now().to_msg()
        msg.format = str(k)
        pub.publish(msg)
    time.sleep(0.5)
    node.destroy_node()
    rclpy.shutdown()


def run_sub(a) -> None:
    import numpy as np
    import rclpy
    from rclpy.time import Time
    from sensor_msgs.msg import CompressedImage

    rclpy.init()
    node = rclpy.create_node('qos_bench_sub')
    lat, seqs, last = [], [], [time.monotonic()]

    def cb(m):
        now = node.get_clock().now()
        lat.append((now - Time.from_msg(m.header.stamp)).nanoseconds / 1e6)   # islemeye baslandigi andaki veri yasi
        seqs.append(int(m.format))
        last[0] = time.monotonic()
        if a.proc_ms > 0:
            time.sleep(a.proc_ms / 1000.0)

    node.create_subscription(CompressedImage, '/qos_bench', cb, _qos(a.reliable, a.depth))
    t_end = time.monotonic() + a.duration + 20.0
    while time.monotonic() < t_end:
        rclpy.spin_once(node, timeout_sec=0.1)
        if seqs and time.monotonic() - last[0] > 1.5:
            break
    n_sent = int(a.rate * a.duration)
    arr = np.array(lat) if lat else np.array([np.nan])
    span = (max(seqs) - min(seqs) + 1) / a.rate if len(seqs) > 1 else float('nan')
    res = {'received': len(seqs), 'sent': n_sent, 'loss_pct': round(100.0 * (1 - len(set(seqs)) / n_sent), 2),
           'lat_mean_ms': round(float(np.nanmean(arr)), 3), 'lat_p50_ms': round(float(np.nanpercentile(arr, 50)), 3),
           'lat_p99_ms': round(float(np.nanpercentile(arr, 99)), 3), 'lat_max_ms': round(float(np.nanmax(arr)), 3),
           'throughput_mbps': round(len(seqs) * a.size * 8 / 1e6 / span, 3) if span == span and span > 0 else 0.0}
    with open(a.result, 'w', encoding='utf-8') as f:
        json.dump(res, f)
    node.destroy_node()
    rclpy.shutdown()


SWEEP = (
    # (grup, boyut[bayt], hiz[Hz], guvenilir, derinlik, abone islem suresi[ms])
    [('A_payload', s, 50.0, rel, 10, 0.0) for s in (1_000, 64_000, 512_000, 2_000_000) for rel in (False, True)]
    + [('B_slow_sub', 1_000, 100.0, rel, d, 30.0) for rel in (False, True) for d in (1, 10, 100)]
)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--role', default='main', choices=['main', 'pub', 'sub'])
    ap.add_argument('--size', type=int, default=1000)
    ap.add_argument('--rate', type=float, default=100.0)
    ap.add_argument('--reliable', type=int, default=0)
    ap.add_argument('--depth', type=int, default=10)
    ap.add_argument('--proc-ms', type=float, default=0.0)
    ap.add_argument('--duration', type=float, default=4.0)
    ap.add_argument('--result', default='')
    ap.add_argument('--out', default='results/qos_bench/bench.csv')
    a = ap.parse_args()
    a.reliable = bool(a.reliable)
    if a.role == 'pub':
        return run_pub(a)
    if a.role == 'sub':
        return run_sub(a)

    os.makedirs(os.path.dirname(os.path.abspath(a.out)), exist_ok=True)
    tmp = os.path.abspath(a.out) + '.tmp.json'
    rows = []
    for grp, size, rate, rel, depth, proc in SWEEP:
        common = ['--size', str(size), '--rate', str(rate), '--reliable', str(int(rel)), '--depth', str(depth),
                  '--proc-ms', str(proc), '--duration', str(a.duration)]
        if os.path.exists(tmp):
            os.remove(tmp)
        sub = subprocess.Popen([sys.executable, '-m', 'r2g_chaos.qos_bench', '--role', 'sub', '--result', tmp] + common)
        time.sleep(1.5)
        pub = subprocess.Popen([sys.executable, '-m', 'r2g_chaos.qos_bench', '--role', 'pub'] + common)
        pub.wait(timeout=120)
        sub.wait(timeout=120)
        with open(tmp, encoding='utf-8') as f:
            res = json.load(f)
        row = {'group': grp, 'rmw': os.environ.get('RMW_IMPLEMENTATION', 'default'), 'size': size, 'rate_hz': rate,
               'reliability': 'RELIABLE' if rel else 'BEST_EFFORT', 'depth': depth, 'sub_proc_ms': proc, **res}
        rows.append(row)
        print(row, flush=True)
    os.remove(tmp)
    with open(a.out, 'w', newline='', encoding='utf-8') as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)


if __name__ == '__main__':
    main()
