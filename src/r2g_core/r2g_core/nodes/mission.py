"""Gorev yurutucusu: yol noktalarini sirayla hedef olarak yayinlar; ilerlemeyi diske yazar.

Surec cokup yeniden baslarsa checkpoint'ten kaldigi yol noktasindan devam eder (gorev korunur).
"""
from __future__ import annotations

import json
import math

from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from std_msgs.msg import String

from r2g_core.common import BaseNode, latched_qos, make_qos, ns_to_stamp, run_node
from r2g_core.world import World


class MissionNode(BaseNode):
    def __init__(self):
        super().__init__('mission')
        dp = self.declare_parameter
        dp('world_file', '')
        dp('goal_tol', 0.35)
        dp('warmup_s', 2.5)
        dp('waypoint_count', 0)          # 0: hepsi; N: ilk N yol noktasi
        dp('autostart', True)            # False: /mission/start mesaji gelene kadar bekle
        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.world = World(g('world_file') or None)
        self.wps = list(self.world.waypoints)
        n = int(g('waypoint_count'))
        if n > 0:
            self.wps = self.wps[:n]
        self.tol = float(g('goal_tol'))
        self.idx = 0
        self.state = 'waiting'
        self.pose = None
        self.t_first_pose = None
        self.t_start = None
        ck = self.load_checkpoint()
        if ck:
            self.idx, self.state, self.t_start = int(ck['idx']), ck['state'], ck.get('t_start')
            self.get_logger().warn(f'checkpoint: gorev {self.idx}. yol noktasindan suruyor')
        self.pub_goal = self.create_publisher(PoseStamped, '/goal', latched_qos())
        self.pub_status = self.create_publisher(String, '/mission/status', latched_qos())
        self.create_subscription(PoseWithCovarianceStamped, '/pose', self._on_pose, make_qos(depth=1, reliable=False))
        self.go = bool(g('autostart'))
        self.create_subscription(String, '/mission/start', self._on_start, latched_qos())
        self.create_timer(0.1, self._tick)
        self.create_timer(1.0, self._status)
        if self.state == 'active':
            self._send_goal()

    def _on_pose(self, m: PoseWithCovarianceStamped) -> None:
        self.pose = (m.pose.pose.position.x, m.pose.pose.position.y)
        if self.t_first_pose is None:
            self.t_first_pose = self.now_ns()

    def _on_start(self, _m: String) -> None:
        self.go = True

    def _send_goal(self) -> None:
        x, y = self.wps[self.idx]
        m = PoseStamped()
        m.header.stamp = ns_to_stamp(self.now_ns())
        m.header.frame_id = f'wp{self.idx}'
        m.pose.position.x, m.pose.position.y = float(x), float(y)
        m.pose.orientation.w = 1.0
        self.pub_goal.publish(m)
        self.tlog.row(self.now_ns(), 'goal', f'wp{self.idx}', 0, self.idx, f'{x};{y}')

    def _save(self) -> None:
        self.save_checkpoint({'idx': self.idx, 'state': self.state, 't_start': self.t_start})

    def _tick(self) -> None:
        if self.state == 'waiting':
            if self.go and self.t_first_pose and (self.now_ns() - self.t_first_pose) / 1e9 >= float(
                    self.get_parameter('warmup_s').value):
                self.state = 'active'
                self.t_start = self.now_ns()
                self.tlog.row(self.t_start, 'mission_start', '', 0, len(self.wps))
                self._send_goal()
                self._save()
                self._status()
            return
        if self.state != 'active' or self.pose is None:
            return
        x, y = self.wps[self.idx]
        if math.hypot(self.pose[0] - x, self.pose[1] - y) <= self.tol:
            now = self.now_ns()
            self.tlog.row(now, 'reached', f'wp{self.idx}', 0, round((now - self.t_start) / 1e9, 3))
            self.get_logger().info(f'yol noktasi {self.idx + 1}/{len(self.wps)} tamam')
            self.idx += 1
            if self.idx >= len(self.wps):
                self.state = 'done'
                self.tlog.row(now, 'mission_done', '', 0, round((now - self.t_start) / 1e9, 3))
            else:
                self._send_goal()
            self._save()
            self._status()

    def _status(self) -> None:
        el = (self.now_ns() - self.t_start) / 1e9 if self.t_start else 0.0
        self.pub_status.publish(String(data=json.dumps(
            {'state': self.state, 'idx': self.idx, 'n': len(self.wps), 'elapsed': round(el, 2),
             't_start': self.t_start})))


def main():
    run_node(MissionNode)


if __name__ == '__main__':
    main()
