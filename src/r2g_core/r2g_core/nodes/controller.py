"""Yol takip kontrolcusu (Regulated Pure Pursuit), sabit periyotlu kontrol dongusu.

Komutun zaman damgasi = kullanilan konum olcumunun damgasi. Boylece guard ve simulator,
komutun ne kadar eski bir olcume dayandigini (ucdan uca veri yasi) olcebilir.
Kontrolcu bilerek "saf" tutulmustur: veri bayat olsa da son bildigiyle komut uretir;
bayat veriye karsi koruma ayri bir surecteki guard'in isidir (sorumluluk ayrimi).
"""
from __future__ import annotations

import math

import numpy as np
from geometry_msgs.msg import PoseWithCovarianceStamped, TwistStamped
from nav_msgs.msg import Path
from sensor_msgs.msg import Range

from r2g_core.algorithms.pursuit import PurePursuit
from r2g_core.common import BaseNode, latched_qos, make_qos, ns_to_stamp, quat_to_yaw, run_node, stamp_to_ns


class ControllerNode(BaseNode):
    def __init__(self):
        super().__init__('controller')
        dp = self.declare_parameter
        dp('rate_hz', 20.0)
        dp('v_max', 1.0)
        dp('w_max', 1.6)
        dp('cmd_topic', '/cmd_vel_nav')
        dp('deadline_ms', 100.0)         # sunulan (offered) DDS deadline
        dp('lease_ms', 400.0)            # sunulan liveliness kira suresi
        dp('clearance_timeout_ms', 600.0)
        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.pp = PurePursuit(v_max=float(g('v_max')), w_max=float(g('w_max')))
        self.period_ns = int(1e9 / float(g('rate_hz')))
        self.pose = None
        self.pose_stamp = None
        self.v_last = 0.0
        self.clear = math.inf
        self.clear_rx = 0
        self._last_tick = 0
        self.pub = self.create_publisher(
            TwistStamped, str(g('cmd_topic')),
            make_qos(depth=1, reliable=False, deadline_ms=float(g('deadline_ms')), lease_ms=float(g('lease_ms'))))
        self.create_subscription(PoseWithCovarianceStamped, '/pose', self._on_pose,
                                 make_qos(depth=1, reliable=False))
        self.create_subscription(Path, '/plan', self._on_plan, latched_qos())
        self.create_subscription(Range, '/front_clearance', self._on_clear, make_qos(depth=1, reliable=False))
        self.create_timer(1.0 / float(g('rate_hz')), self._tick)

    def _on_pose(self, m: PoseWithCovarianceStamped) -> None:
        p = m.pose.pose
        self.pose = (p.position.x, p.position.y, quat_to_yaw(p.orientation))
        self.pose_stamp = m.header.stamp

    def _on_plan(self, m: Path) -> None:
        pts = np.array([[p.pose.position.x, p.pose.position.y] for p in m.poses], dtype=float).reshape(-1, 2)
        self.pp.set_path(pts if len(pts) else None)
        self.tlog.row(self.now_ns(), 'plan_rx', '', stamp_to_ns(m.header.stamp),
                      round(self.age_ms(m.header.stamp), 2), str(len(pts)))

    def _on_clear(self, m: Range) -> None:
        self.clear = float(m.range)
        self.clear_rx = self.now_ns()

    def _tick(self) -> None:
        now = self.now_ns()
        if self._last_tick:
            # kontrol dongusu periyot sapmasi (jitter) - zamanlama kalitesinin dogrudan olcusu
            self.tlog.row(now, 'tick', '', 0, round((now - self._last_tick - self.period_ns) / 1e6, 4))
        self._last_tick = now
        self.simulate_load()
        cmd = TwistStamped()
        cmd.header.frame_id = 'controller'
        if self.pose is None:
            cmd.header.stamp = ns_to_stamp(now)
        else:
            clear = self.clear
            if (now - self.clear_rx) / 1e6 > float(self.get_parameter('clearance_timeout_ms').value):
                clear = math.inf        # aciklik bilgisi yok: regulasyonu guard'a birak
            v, w, _ = self.pp.compute(self.pose, self.v_last, clear)
            self.v_last = v
            cmd.header.stamp = self.pose_stamp
            cmd.twist.linear.x, cmd.twist.angular.z = float(v), float(w)
        self.pub.publish(cmd)


def main():
    run_node(ControllerNode)


if __name__ == '__main__':
    main()
