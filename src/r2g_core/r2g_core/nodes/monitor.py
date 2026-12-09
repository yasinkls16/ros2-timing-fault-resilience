"""Sistem izleme: konu basina hiz / veri yasi / jitter ve dugum basina canlilik -> /diagnostics + CSV.

Her saniye bir pencere kapatir; ``ros2 topic echo /diagnostics`` ya da rqt_runtime_monitor ile canli izlenir.
"""
from __future__ import annotations

import time

import numpy as np
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from rosidl_runtime_py.utilities import get_message
from std_msgs.msg import Header

from r2g_core.common import BaseNode, latched_qos, make_qos, ns_to_stamp, run_node, sensor_qos, stamp_to_ns

DEFAULT_TOPICS = [
    # konu, tip, beklenen Hz, qos
    '/scan|sensor_msgs/msg/LaserScan|10|sensor',
    '/odom|nav_msgs/msg/Odometry|50|sensor',
    '/scan_filtered|sensor_msgs/msg/LaserScan|10|sensor',
    '/landmarks|geometry_msgs/msg/PoseArray|10|sensor',
    '/pose|geometry_msgs/msg/PoseWithCovarianceStamped|25|sensor',
    '/map|nav_msgs/msg/OccupancyGrid|2|latched',
    '/plan|nav_msgs/msg/Path|1|latched',
    '/cmd_vel_nav|geometry_msgs/msg/TwistStamped|20|sensor',
    '/cmd_vel|geometry_msgs/msg/TwistStamped|20|sensor',
]
DEFAULT_NODES = ['sim', 'perception', 'localization', 'mapping', 'planner', 'controller', 'guard', 'mission']


class MonitorNode(BaseNode):
    def __init__(self):
        super().__init__('monitor')
        self.declare_parameter('topics', DEFAULT_TOPICS)
        self.declare_parameter('nodes', DEFAULT_NODES)
        self.declare_parameter('node_timeout_s', 1.0)
        self.declare_parameter('print_table', False)
        self.stats = {}
        self.expected = {}
        for spec in self.get_parameter('topics').value:
            name, typ, hz, qos = spec.split('|')
            q = {'sensor': sensor_qos(20), 'latched': latched_qos()}.get(qos, make_qos(depth=20))
            self.stats[name] = {'ages': [], 'arr': [], 'last': None}
            self.expected[name] = float(hz)
            self.create_subscription(get_message(typ), name, lambda m, n=name: self._on_msg(n, m), q)
        self.nodes = {n: None for n in self.get_parameter('nodes').value}
        self.node_state = {n: None for n in self.nodes}
        self.create_subscription(Header, '/heartbeat', self._on_hb, sensor_qos(50))
        self.pub = self.create_publisher(DiagnosticArray, '/diagnostics', make_qos(depth=5))
        self.create_timer(1.0, self._window)

    def _on_msg(self, name, m) -> None:
        s = self.stats[name]
        mono = time.monotonic()
        s['ages'].append((self.now_ns() - stamp_to_ns(m.header.stamp)) / 1e6)
        if s['last'] is not None:
            s['arr'].append((mono - s['last']) * 1000.0)
        s['last'] = mono

    def _on_hb(self, h: Header) -> None:
        if h.frame_id not in self.nodes:
            self.node_state[h.frame_id] = None
        self.nodes[h.frame_id] = time.monotonic()

    def _window(self) -> None:
        now = self.now_ns()
        arr = DiagnosticArray()
        arr.header.stamp = ns_to_stamp(now)
        lines = []
        for name, s in self.stats.items():
            n = len(s['ages'])
            exp = self.expected[name]
            st = DiagnosticStatus(name=f'topic{name}', hardware_id='r2g')
            if n == 0:
                st.level, st.message = DiagnosticStatus.ERROR, 'veri yok'
                mean_age = p95 = jit = float('nan')
            else:
                ages = np.array(s['ages'])
                mean_age, p95 = float(ages.mean()), float(np.percentile(ages, 95))
                jit = float(np.std(s['arr'])) if len(s['arr']) > 1 else 0.0
                low = n < 0.6 * exp
                st.level = DiagnosticStatus.WARN if low else DiagnosticStatus.OK
                st.message = 'dusuk hiz' if low else 'ok'
            st.values = [KeyValue(key='hz', value=str(n)), KeyValue(key='expected_hz', value=str(exp)),
                         KeyValue(key='age_mean_ms', value=f'{mean_age:.2f}'),
                         KeyValue(key='age_p95_ms', value=f'{p95:.2f}'),
                         KeyValue(key='jitter_ms', value=f'{jit:.2f}')]
            arr.status.append(st)
            self.tlog.row(now, 'topic', name, 0, n, f'{mean_age:.3f};{p95:.3f};{jit:.3f}')
            lines.append(f'{name:<18}{n:>4} Hz  yas {mean_age:7.1f} ms  jitter {jit:6.2f} ms')
            s['ages'], s['arr'] = [], []
        mono = time.monotonic()
        to = float(self.get_parameter('node_timeout_s').value)
        for nname, last in list(self.nodes.items()):
            alive = last is not None and (mono - last) < to
            st = DiagnosticStatus(name=f'node/{nname}', hardware_id='r2g')
            st.level = DiagnosticStatus.OK if alive else DiagnosticStatus.ERROR
            st.message = 'alive' if alive else 'heartbeat yok'
            arr.status.append(st)
            if self.node_state[nname] != alive:
                self.node_state[nname] = alive
                self.tlog.row(now, 'node_alive' if alive else 'node_dead', nname, 0, int(alive))
                if not alive and last is not None:
                    self.get_logger().error(f'dugum yanit vermiyor: {nname}')
        self.pub.publish(arr)
        if bool(self.get_parameter('print_table').value):
            dead = [n for n, a in self.node_state.items() if not a]
            print('\n'.join(lines) + f'\nolu dugumler: {dead or "-"}\n', flush=True)


def main():
    run_node(MonitorNode)


if __name__ == '__main__':
    main()
