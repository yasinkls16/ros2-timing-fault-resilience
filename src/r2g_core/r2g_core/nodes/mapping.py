"""Haritalama: filtrelenmis tarama + konum tahmini -> doluluk izgarasi (/map).

Zaman eslestirme: her tarama, kendi zaman damgasina en yakin konum ornegiyle eslestirilir.
``sync_tol_ms`` icinde konum yoksa tarama ATLANIR (yanlis pozla haritayi bozmaktansa).
"""
from __future__ import annotations

from array import array
from collections import deque

import numpy as np
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import LaserScan

from r2g_core.algorithms.ekf import _wrap
from r2g_core.algorithms.gridmap import LogOddsMap
from r2g_core.common import BaseNode, latched_qos, make_qos, ns_to_stamp, quat_to_yaw, run_node, stamp_to_ns
from r2g_core.world import World


class MappingNode(BaseNode):
    def __init__(self):
        super().__init__('mapping')
        dp = self.declare_parameter
        dp('world_file', '')
        dp('resolution', 0.1)
        dp('publish_hz', 2.0)
        dp('sync_tol_ms', 120.0)
        dp('beam_step', 2)
        dp('max_pose_sigma', 0.6)
        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.world = World(g('world_file') or None)
        self.res = float(g('resolution'))
        self.map = LogOddsMap(self.world.prior_grid(self.res), self.res)
        self.tol_ns = int(float(g('sync_tol_ms')) * 1e6)
        self.step = max(1, int(g('beam_step')))
        self.poses = deque(maxlen=200)       # (stamp_ns, x, y, th, sigma)
        self.skipped = 0
        self.used = 0
        self._last_scan_stamp = 0
        self.pub = self.create_publisher(OccupancyGrid, '/map', latched_qos())
        self.create_subscription(PoseWithCovarianceStamped, '/pose', self._on_pose,
                                 make_qos(depth=10, reliable=False))
        self.create_subscription(LaserScan, '/scan_filtered', self._on_scan, make_qos(depth=1, reliable=False))
        self.create_timer(1.0 / float(g('publish_hz')), self._publish)

    def _on_pose(self, msg: PoseWithCovarianceStamped) -> None:
        p = msg.pose.pose
        sig = float(np.sqrt(max(0.0, msg.pose.covariance[0] + msg.pose.covariance[7])))
        self.poses.append((stamp_to_ns(msg.header.stamp), p.position.x, p.position.y, quat_to_yaw(p.orientation),
                           sig))

    def _pose_at(self, t_ns: int):
        if not self.poses:
            return None
        best = min(self.poses, key=lambda q: abs(q[0] - t_ns))
        if abs(best[0] - t_ns) > self.tol_ns:
            return None
        # komsu ornekle dogrusal enterpolasyon
        arr = list(self.poses)
        i = arr.index(best)
        j = i + 1 if best[0] <= t_ns else i - 1
        if 0 <= j < len(arr) and arr[j][0] != best[0]:
            a = (t_ns - best[0]) / (arr[j][0] - best[0])
            if 0.0 <= a <= 1.0:
                o = arr[j]
                return (best[1] + a * (o[1] - best[1]), best[2] + a * (o[2] - best[2]),
                        _wrap(best[3] + a * _wrap(o[3] - best[3])), best[4])
        return best[1:]

    def _on_scan(self, msg: LaserScan) -> None:
        t = stamp_to_ns(msg.header.stamp)
        pose = self._pose_at(t)
        if pose is None or pose[3] > float(self.get_parameter('max_pose_sigma').value):
            self.skipped += 1
            self.tlog.row(self.now_ns(), 'scan_skipped', 'no_pose' if pose is None else 'uncertain', t,
                          round(self.age_ms(msg.header.stamp), 2))
            return
        self.simulate_load()
        r = np.asarray(msg.ranges, dtype=np.float32)[::self.step]
        ang = (msg.angle_min + np.arange(len(msg.ranges)) * msg.angle_increment)[::self.step]
        self.map.integrate(pose[:3], ang, r, float(msg.range_max))
        self.used += 1
        self._last_scan_stamp = t
        self.tlog.row(self.now_ns(), 'scan_used', '', t, round(self.age_ms(msg.header.stamp), 2))

    def _publish(self) -> None:
        m = OccupancyGrid()
        # harita damgasi: icerdigi en yeni taramanin olcum ani
        m.header.stamp = ns_to_stamp(self._last_scan_stamp or self.now_ns())
        m.header.frame_id = 'map'
        m.info.resolution = self.res
        m.info.height, m.info.width = self.map.l.shape
        m.info.origin.orientation.w = 1.0
        m.data = array('b', self.map.as_int8().tobytes())
        self.pub.publish(m)


def main():
    run_node(MappingNode)


if __name__ == '__main__':
    main()
