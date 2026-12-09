"""Guvenlik bekcisi (safety guard): kontrolcu ile aktuator arasindaki son savunma hatti.

* Kendi sabit periyotlu dongusunde calisir; girisler kesilse bile aktuatore HER ZAMAN taze ve
  guvenli bir komut gonderir (fail-safe varsayilan: SAFE_STOP).
* Ham lidari (/scan) algilama zincirinden BAGIMSIZ olarak dinler -> algilama cokse de fren mesafesi
  kontrolu surer (kanal cesitliligi).
* Uc ayri hata dedektoru vardir ve deneylerde karsilastirilir:
    1) varis gozcusu  (arrival watchdog): "mesaj geliyor mu?"   - yerel monoton saat
    2) veri yasi      (data age)        : "gelen veri taze mi?" - zaman damgasi, saat senkronuna bagli
    3) DDS QoS olayi  (deadline / liveliness)                   - ara katman tarafindan uretilir
"""
from __future__ import annotations

import json
import math
import time

import numpy as np
from geometry_msgs.msg import PoseWithCovarianceStamped, TwistStamped
try:                                   # Jazzy ve sonrasi
    from rclpy.event_handler import SubscriptionEventCallbacks
except ImportError:                    # Humble: ayni sinif rclpy.qos_event icinde
    from rclpy.qos_event import SubscriptionEventCallbacks
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

from r2g_core.algorithms.guard_fsm import STATE_NAMES, GuardConfig, GuardFSM, GuardInputs
from r2g_core.common import BaseNode, make_qos, ns_to_stamp, run_node, sensor_qos, stamp_to_ns


class GuardNode(BaseNode):
    def __init__(self):
        super().__init__('guard')
        dp = self.declare_parameter
        dp('enabled', True)              # False: ablasyon - komutu oldugu gibi aktar
        dp('rate_hz', 20.0)
        dp('in_topic', '/cmd_vel_nav')
        dp('use_age_checks', True)
        dp('use_arrival_checks', True)
        dp('use_proximity', True)
        dp('use_qos_events', True)
        dp('deadline_ms', 150.0)         # istenen (requested) DDS deadline
        dp('lease_ms', 500.0)
        dp('robot_radius', 0.25)
        dp('corridor_half_width', 0.36)
        cfg = GuardConfig()
        for k, v in vars(cfg).items():
            if k not in ('use_age_checks', 'use_arrival_checks'):
                dp(k, v)
        g = lambda n: self.get_parameter(n).value  # noqa: E731
        for k in vars(cfg):
            setattr(cfg, k, type(getattr(cfg, k))(g(k)))
        self.fsm = GuardFSM(cfg)
        self.enabled = bool(g('enabled'))
        self.use_prox = bool(g('use_proximity'))
        self.radius = float(g('robot_radius'))
        self.half_w = float(g('corridor_half_width'))

        self.cmd = None                  # (v, w, stamp_ns)
        self.cmd_rx_mono = -math.inf
        self.scan_rx_mono = -math.inf
        self.scan_stamp_ns = 0
        self.d_ahead = math.inf
        self.pose_sigma = 0.0
        self.qos_fault_until = 0.0
        self._angles = None
        self._last_state = None
        self._last_tick = 0

        self.pub = self.create_publisher(TwistStamped, '/cmd_vel', make_qos(depth=1, reliable=False))
        self.pub_state = self.create_publisher(String, '/guard/state', make_qos(depth=10))
        ev = None
        qos_in = make_qos(depth=1, reliable=False)
        if bool(g('use_qos_events')) and self.enabled:
            qos_in = make_qos(depth=1, reliable=False, deadline_ms=float(g('deadline_ms')),
                              lease_ms=float(g('lease_ms')))
            ev = SubscriptionEventCallbacks(deadline=self._on_deadline, liveliness=self._on_liveliness)
        self.create_subscription(TwistStamped, str(g('in_topic')), self._on_cmd, qos_in, event_callbacks=ev)
        self.create_subscription(LaserScan, '/scan', self._on_scan, sensor_qos(1))
        self.create_subscription(PoseWithCovarianceStamped, '/pose', self._on_pose,
                                 make_qos(depth=1, reliable=False))
        self.create_timer(1.0 / float(g('rate_hz')), self._tick)
        self.get_logger().info(f'guard hazir (enabled={self.enabled})')

    # ------------------------------------------------------------------ girisler
    def _on_cmd(self, m: TwistStamped) -> None:
        self.cmd = (float(m.twist.linear.x), float(m.twist.angular.z), stamp_to_ns(m.header.stamp))
        self.cmd_rx_mono = time.monotonic()
        if not self.enabled:             # ablasyon: korumasiz dogrudan aktarim
            m.header.frame_id = 'passthrough'
            self.pub.publish(m)

    def _on_scan(self, m: LaserScan) -> None:
        self.scan_rx_mono = time.monotonic()
        self.scan_stamp_ns = stamp_to_ns(m.header.stamp)
        r = np.asarray(m.ranges, dtype=np.float32)
        if self._angles is None or len(self._angles) != len(r):
            self._angles = m.angle_min + np.arange(len(r)) * m.angle_increment
        ok = np.isfinite(r)
        x = r[ok] * np.cos(self._angles[ok])
        y = r[ok] * np.sin(self._angles[ok])
        ahead = x[(np.abs(y) < self.half_w) & (x > 0.0)]
        self.d_ahead = float(ahead.min() - self.radius) if ahead.size else math.inf

    def _on_pose(self, m: PoseWithCovarianceStamped) -> None:
        self.pose_sigma = float(math.sqrt(max(0.0, m.pose.covariance[0] + m.pose.covariance[7])))

    def _on_deadline(self, ev) -> None:
        self.qos_fault_until = time.monotonic() + 0.3
        self.tlog.row(self.now_ns(), 'qos_deadline_missed', '', 0, ev.total_count)

    def _on_liveliness(self, ev) -> None:
        self.tlog.row(self.now_ns(), 'qos_liveliness', '', 0, ev.alive_count, str(ev.not_alive_count))
        if ev.alive_count == 0:
            self.qos_fault_until = time.monotonic() + 0.3

    # ------------------------------------------------------------------ dongu
    def _tick(self) -> None:
        if not self.enabled:
            return
        mono = time.monotonic()
        now = self.now_ns()
        i = GuardInputs()
        i.cmd_arrival_ms = (mono - self.cmd_rx_mono) * 1000.0
        i.scan_arrival_ms = (mono - self.scan_rx_mono) * 1000.0
        if self.cmd is not None:
            i.v_cmd, i.w_cmd = self.cmd[0], self.cmd[1]
            i.cmd_age_ms = (now - self.cmd[2]) / 1e6
        if self.scan_stamp_ns:
            i.scan_age_ms = (now - self.scan_stamp_ns) / 1e6
        i.pose_sigma_m = self.pose_sigma
        i.d_ahead = self.d_ahead if self.use_prox else math.inf
        i.qos_fault = mono < self.qos_fault_until
        out = self.fsm.step(mono, i)

        cmd = TwistStamped()
        # damga: komutun dayandigi olcum ani korunur; durusta ise "simdi" (guard'in kendi karari)
        cmd.header.stamp = ns_to_stamp(self.cmd[2] if (self.cmd is not None and out.state != 2) else now)
        cmd.header.frame_id = STATE_NAMES[out.state]
        cmd.twist.linear.x, cmd.twist.angular.z = float(out.v), float(out.w)
        self.pub.publish(cmd)

        if out.state != self._last_state:
            self._last_state = out.state
            reason = '+'.join(out.reasons) or 'ok'
            self.tlog.row(now, 'state', STATE_NAMES[out.state], 0, out.state, reason)
            self.tlog.flush()
            self.pub_state.publish(String(data=json.dumps({'state': STATE_NAMES[out.state], 'reasons': out.reasons})))
            self.get_logger().info(f'guard -> {STATE_NAMES[out.state]} ({reason})')
        self._last_tick += 1
        if self._last_tick % 4 == 0:
            self.tlog.row(now, 'inputs', STATE_NAMES[out.state], 0, round(min(i.cmd_age_ms, 1e6), 2),
                          f'{min(i.cmd_arrival_ms, 1e6):.1f};{min(i.scan_age_ms, 1e6):.1f};'
                          f'{min(i.d_ahead, 99):.2f};{out.v:.3f};{i.v_cmd:.3f}')


def main():
    run_node(GuardNode)


if __name__ == '__main__':
    main()
