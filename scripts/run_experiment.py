#!/usr/bin/env python
"""Deney calistirici: bir senaryoyu (YAML) baslatir, hatalari zaman cizelgesine gore enjekte eder,
surec kaynak kullanimini ornekler ve tum olcumleri results/runs/<ad>/ altina yazar.

Kullanim:
    pixi run python scripts/run_experiment.py --scenario scenarios/demo_distributed.yaml
Yerlesim kipleri (mode):
    central      : tum dugumler tek surec (all_in_one), executor: single | multi
    distributed  : dugum basina bir surec, ayni makine
    split_edge   : robot = {sim, lokalizasyon, kontrol, guard, gorev} ; edge = {algilama, harita, planlama}
    split_cloud  : robot = {sim, guard} ; edge = geri kalan her sey (kontrol dongusu agin ustunden kapanir)
"""
from __future__ import annotations

import argparse
import csv
import json
import os
import platform
import subprocess
import sys
import time

import psutil
import yaml

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SRC_PATHS = [os.path.join(ROOT, 'src', 'r2g_core'), os.path.join(ROOT, 'src', 'r2g_chaos'),
             os.path.join(ROOT, 'simulation', 'r2g_sim')]
sys.path.insert(0, os.path.join(ROOT, 'src', 'r2g_bringup'))
from r2g_bringup.deploy import ALL_NODES as ALL, DEPLOY, EXECUTABLES  # noqa: E402

MODULES = {n: e[2] for n, e in EXECUTABLES.items()}


def clean_shm() -> int:
    """Fast DDS paylasimli bellek artiklarini siler.

    Sert oldurulen (TerminateProcess / kill -9) surecler SHM segmentlerini ve port kilitlerini
    geride birakir; birikince yeni katilimcilarin acilisini geciktirir ve calisan tum sureclerde
    ayni anda yuzlerce ms'lik takilmalara yol acar. Kullanimdaki dosyalar silinemez, yani guvenlidir.
    """
    n = 0
    for d in (r'C:\ProgramData\eprosima\fastrtps_interprocess', '/dev/shm'):
        if not os.path.isdir(d):
            continue
        for f in os.listdir(d):
            if f.startswith('fastrtps_') or f.startswith('sem.fastrtps_'):
                try:
                    os.remove(os.path.join(d, f))
                    n += 1
                except OSError:
                    pass
    return n


def deep_update(dst: dict, src: dict) -> dict:
    for k, v in (src or {}).items():
        if isinstance(v, dict) and isinstance(dst.get(k), dict):
            deep_update(dst[k], v)
        else:
            dst[k] = v
    return dst


class Runner:
    def __init__(self, scenario: dict, out_root: str, tag: str = ''):
        self.sc = scenario
        self.name = scenario['name'] + (f'__{tag}' if tag else '')
        self.run_dir = os.path.join(out_root, self.name)
        if os.path.exists(self.run_dir):
            import shutil

            shutil.rmtree(self.run_dir)
        os.makedirs(os.path.join(self.run_dir, 'logs'))
        self.mode = scenario.get('mode', 'distributed')
        self.procs: dict[str, subprocess.Popen] = {}
        self.ps: dict[str, psutil.Process] = {}
        self.stress: list[subprocess.Popen] = []
        self.cmdlines: dict[str, list] = {}
        self.events = []
        self.env = dict(os.environ)
        self.env.update({
            'PYTHONPATH': os.pathsep.join(SRC_PATHS + [self.env.get('PYTHONPATH', '')]),
            'R2G_RUN_DIR': self.run_dir,
            'R2G_WORLD': os.path.join(ROOT, 'simulation', 'r2g_sim', 'worlds', scenario.get('world', 'factory.yaml')),
            'RMW_IMPLEMENTATION': scenario.get('rmw', 'rmw_fastrtps_cpp'),
            'ROS_DOMAIN_ID': str(scenario.get('domain_id', 42)),
            'ROS_AUTOMATIC_DISCOVERY_RANGE': 'LOCALHOST',
            'PYTHONUNBUFFERED': '1',
        })
        if 'cyclone' in self.env['RMW_IMPLEMENTATION']:
            # Cyclone DDS bu kurulumda LOCALHOST kesif kipinde 127.0.0.1'e yazamiyor; alt ag kesfi kullan
            self.env['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'SUBNET'
        if os.environ.get('ROS_DISTRO', '') in ('humble', 'galactic', 'foxy'):
            # eski surumlerde ROS_AUTOMATIC_DISCOVERY_RANGE yok; ayni is ROS_LOCALHOST_ONLY ile yapilir
            self.env['ROS_LOCALHOST_ONLY'] = '0' if 'cyclone' in self.env['RMW_IMPLEMENTATION'] else '1'
        self.env.update({k: str(v) for k, v in (scenario.get('env') or {}).items()})
        os.environ.update({k: self.env[k] for k in ('RMW_IMPLEMENTATION', 'ROS_DOMAIN_ID',
                                                    'ROS_AUTOMATIC_DISCOVERY_RANGE')})
        self._build_params()

    # ------------------------------------------------------------------ parametreler
    def _build_params(self) -> None:
        sc = self.sc
        params: dict = {'sim': {'publish_viz': bool(sc.get('viz', False))},
                        'mission': {'waypoint_count': int(sc.get('waypoint_count', 0)),
                                    'autostart': not bool(sc.get('gate_start', True))},
                        'localization': {'publish_tf': bool(sc.get('viz', False))}}
        dep = DEPLOY[self.mode]
        deep_update(params, dep['params'])
        if dep['relays']:
            params['link'] = {'relays': dep['relays']}
            deep_update(params['link'], sc.get('link') or {})
        deep_update(params, sc.get('params') or {})
        doc = {n: {'ros__parameters': p} for n, p in params.items() if p}
        self.params_file = os.path.join(self.run_dir, 'params.yaml')
        with open(self.params_file, 'w', encoding='utf-8') as f:
            yaml.safe_dump(doc, f, sort_keys=False)
        self.remaps = dep['remaps']
        self.node_list = list(dep['nodes'])
        for n in sc.get('disable_nodes') or []:
            if n in self.node_list:
                self.node_list.remove(n)

    # ------------------------------------------------------------------ surecler
    def _cmd(self, node: str) -> list:
        cmd = [sys.executable, '-m', MODULES[node]]
        if node == 'central':
            cmd += ['--executor', self.sc.get('executor', 'single'), '--threads', str(self.sc.get('threads', 4))]
        cmd += ['--ros-args', '--params-file', self.params_file]
        for r in self.remaps.get(node, []):
            cmd += ['-r', r]
        return cmd

    def start(self, node: str) -> None:
        cmd = self._cmd(node)
        log = open(os.path.join(self.run_dir, 'logs', f'{node}.log'), 'a', encoding='utf-8')
        flags = subprocess.CREATE_NEW_PROCESS_GROUP if sys.platform == 'win32' else 0
        p = subprocess.Popen(cmd, env=self.env, stdout=log, stderr=subprocess.STDOUT, cwd=ROOT, creationflags=flags)
        self.procs[node] = p
        try:
            ps = psutil.Process(p.pid)
            ps.cpu_percent(None)
            aff = (self.sc.get('affinity_nodes') or {}).get(node, self.sc.get('affinity'))
            if aff:
                ps.cpu_affinity(list(aff))
            prio = (self.sc.get('priority') or {}).get(node)
            if prio:
                self._set_priority(ps, prio)
            self.ps[node] = ps
        except psutil.Error:
            pass

    @staticmethod
    def _set_priority(ps: psutil.Process, level: str) -> None:
        try:
            if sys.platform == 'win32':
                ps.nice({'high': psutil.HIGH_PRIORITY_CLASS, 'realtime': psutil.REALTIME_PRIORITY_CLASS,
                         'low': psutil.BELOW_NORMAL_PRIORITY_CLASS}.get(level, psutil.NORMAL_PRIORITY_CLASS))
            else:
                ps.nice({'high': -10, 'realtime': -20, 'low': 10}.get(level, 0))
        except psutil.Error as e:
            print(f'  [uyari] oncelik ayarlanamadi: {e}')

    def kill(self, node: str) -> None:
        p = self.procs.get(node)
        if p and p.poll() is None:
            p.kill()
            p.wait(timeout=5)

    def stop_all(self, chaos_pub=None, node=None) -> None:
        for p in self.stress:
            if p.poll() is None:
                p.kill()
        if chaos_pub is not None:
            # once duzgun kapanis iste (DDS temiz kapansin), yanit vermeyeni oldur
            import rclpy
            from std_msgs.msg import String

            for ps in self.ps.values():
                try:
                    ps.resume()
                except psutil.Error:
                    pass
            t_end = time.monotonic() + 4.0
            while time.monotonic() < t_end and any(p.poll() is None for p in self.procs.values()):
                chaos_pub.publish(String(data=json.dumps({'target': '*', 'shutdown': True})))
                rclpy.spin_once(node, timeout_sec=0.2)
        for n, p in self.procs.items():
            if p.poll() is None:
                print(f'  [uyari] {n} duzgun kapanmadi -> olduruluyor')
                p.kill()
        for p in list(self.procs.values()) + self.stress:
            try:
                p.wait(timeout=5)
            except Exception:
                pass

    # ------------------------------------------------------------------ hata enjeksiyonu
    def apply(self, ev: dict, chaos_pub, t_rel: float) -> None:
        import rclpy  # noqa: F401
        from std_msgs.msg import String

        a = ev['action']
        detail = ''
        if a == 'kill':
            self.kill(ev['node'])
            detail = ev['node']
        elif a == 'start':
            self.start(ev['node'])
            detail = ev['node']
        elif a == 'freeze':
            self.ps[ev['node']].suspend()
            detail = ev['node']
        elif a == 'unfreeze':
            self.ps[ev['node']].resume()
            detail = ev['node']
        elif a == 'knob':
            chaos_pub.publish(String(data=json.dumps({'target': ev['target'], 'set': ev['set']})))
            detail = f"{ev['target']}:{json.dumps(ev['set'], separators=(',', ':'))}"
        elif a == 'stress':
            n = int(ev.get('procs', psutil.cpu_count()))
            for _ in range(n):
                p = subprocess.Popen([sys.executable, '-m', 'r2g_chaos.cpu_stress'], env=self.env, cwd=ROOT)
                aff = self.sc.get('affinity')
                if aff:
                    try:
                        psutil.Process(p.pid).cpu_affinity(list(aff))
                    except psutil.Error:
                        pass
                self.stress.append(p)
            detail = f'{n} procs'
        elif a == 'stress_stop':
            for p in self.stress:
                p.kill()
            self.stress = []
        else:
            raise ValueError(f'bilinmeyen eylem: {a}')
        self.events.append((time.time_ns(), round(t_rel, 3), a, detail.replace(',', ';')))
        print(f'  [t={t_rel:6.2f}s] {a} {detail}')

    # ------------------------------------------------------------------ ana dongu
    def run(self) -> dict:
        import rclpy
        from rclpy.node import Node
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
        from std_msgs.msg import String

        sc = self.sc
        meta = {'scenario': sc, 'name': self.name, 'mode': self.mode, 'platform': platform.platform(),
                'python': sys.version.split()[0], 'cpu_count': psutil.cpu_count(),
                'rmw': self.env['RMW_IMPLEMENTATION'], 't_launch_ns': time.time_ns()}
        meta['shm_cleaned'] = clean_shm()
        print(f'== {self.name}  (mode={self.mode}, rmw={meta["rmw"]})')
        rclpy.init()
        node = Node('experiment_runner')
        status = {'state': 'waiting'}
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        node.create_subscription(String, '/mission/status', lambda m: status.update(json.loads(m.data)), latched)
        chaos = node.create_publisher(String, '/chaos/cmd', QoSProfile(depth=20))
        from std_msgs.msg import Header

        seen = set()
        node.create_subscription(Header, '/heartbeat', lambda h: seen.add(h.frame_id),
                                 QoSProfile(depth=50, reliability=ReliabilityPolicy.BEST_EFFORT))
        expected = {n: (ALL if n == 'central' else [n]) for n in self.node_list}
        restarts = 0
        t_check = time.monotonic() + float(sc.get('startup_check_s', 9.0))
        gate = bool(sc.get('gate_start', True))
        start_pub = node.create_publisher(String, '/mission/start', latched)
        t_ready = None
        start_sent = False
        res_f = open(os.path.join(self.run_dir, 'resources.csv'), 'w', newline='', encoding='utf-8')
        res_w = csv.writer(res_f)
        res_w.writerow(['t_ns', 'node', 'cpu_pct', 'rss_mb'])
        try:
            for n in self.node_list:
                self.start(n)
            faults = sorted(sc.get('faults') or [], key=lambda e: e['t'])
            t_launch = time.monotonic()
            t0 = None
            t_done = None
            next_res = 0.0
            dur_max = float(sc.get('duration_max', 180))
            result = 'timeout'
            while True:
                rclpy.spin_once(node, timeout_sec=0.02)
                mono = time.monotonic()
                if t0 is None:
                    # acilis saglik kontrolu: heartbeat vermeyen sureci yeniden baslat (launch respawn karsiligi)
                    all_seen = all(x in seen for names in expected.values() for x in names)
                    if not all_seen and mono > t_check and restarts < 4:
                        t_check = mono + float(sc.get('startup_check_s', 9.0))
                        for pn, names in expected.items():
                            if not all(x in seen for x in names):
                                print(f'  [uyari] {pn} acilista yanit vermedi -> yeniden baslatiliyor')
                                self.kill(pn)
                                self.start(pn)
                                restarts += 1
                                t_ready = None
                    # gorevi, tum dugumler gorulup DDS eslesmesi oturduktan sonra baslat: geç katilan
                    # dugumun kesfi (Fast DDS'te ~3 s) olcum penceresinin disinda kalir
                    if gate and all_seen and not start_sent:
                        if t_ready is None:
                            t_ready = mono
                        elif mono - t_ready >= float(sc.get('settle_s', 4.0)):
                            start_pub.publish(String(data='go'))
                            start_sent = True
                    if status.get('state') in ('active', 'done'):
                        t0 = mono
                        print(f'  gorev basladi (+{mono - t_launch:.1f}s)')
                    elif mono - t_launch > float(sc.get('startup_timeout', 60)):
                        result = 'startup_failed'
                        break
                    continue
                t_rel = mono - t0
                while faults and faults[0]['t'] <= t_rel:
                    self.apply(faults.pop(0), chaos, t_rel)
                if mono >= next_res:
                    next_res = mono + 0.5
                    now = time.time_ns()
                    for n, ps in list(self.ps.items()):
                        try:
                            res_w.writerow([now, n, round(ps.cpu_percent(None), 1),
                                            round(ps.memory_info().rss / 1e6, 1)])
                        except psutil.Error:
                            pass
                if status.get('state') == 'done' and t_done is None:
                    t_done = mono
                    result = 'done'
                if t_done is not None and mono - t_done > 1.0 and not faults:
                    break
                if t_rel > dur_max:
                    break
            meta.update({'startup_restarts': restarts, 'result': result, 'mission': status, 'wall_s': round(time.monotonic() - t_launch, 2)})
        finally:
            try:
                self.stop_all(chaos, node)
            except Exception as e:
                print(f'  [uyari] kapanis hatasi: {e}')
                self.stop_all()
            res_f.close()
            node.destroy_node()
            rclpy.shutdown()
            with open(os.path.join(self.run_dir, 'events.csv'), 'w', newline='', encoding='utf-8') as f:
                w = csv.writer(f)
                w.writerow(['t_ns', 't_rel', 'action', 'detail'])
                w.writerows(self.events)
            with open(os.path.join(self.run_dir, 'meta.json'), 'w', encoding='utf-8') as f:
                json.dump(meta, f, indent=1, ensure_ascii=False)
        print(f'  sonuc: {meta.get("result")}  gorev={status.get("state")} '
              f'{status.get("idx")}/{status.get("n")}  sure={status.get("elapsed")}s')
        return meta


def load_scenario(path: str, overrides: dict | None = None) -> dict:
    with open(path, encoding='utf-8') as f:
        sc = yaml.safe_load(f)
    sc.setdefault('name', os.path.splitext(os.path.basename(path))[0])
    return deep_update(sc, overrides or {})


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--scenario', required=True)
    ap.add_argument('--out', default=os.path.join(ROOT, 'results', 'runs'))
    ap.add_argument('--tag', default='')
    ap.add_argument('--viz', action='store_true', help='RViz icin gorsellestirme konularini ac')
    ap.add_argument('--no-analyze', action='store_true')
    a = ap.parse_args()
    sc = load_scenario(a.scenario, {'viz': True} if a.viz else None)
    r = Runner(sc, a.out, a.tag)
    r.run()
    if not a.no_analyze:
        sys.path.insert(0, os.path.join(ROOT, 'scripts'))
        import r2g_analysis

        s = r2g_analysis.summarize(r.run_dir)
        r2g_analysis.print_summary(s)
        r2g_analysis.plot_run(r.run_dir)


if __name__ == '__main__':
    main()
