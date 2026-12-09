"""Algilama: lidar filtreleme, reflektor (yer isareti) cikarimi, on aciklik olcumu.

Cikan tum mesajlar, girdi taramasinin zaman damgasini KORUR (veri kokeni).
``proc_delay_ms`` knob'u agir bir algilama modelinin (or. DNN cikarimi) islem suresini taklit eder.
"""
from __future__ import annotations

import math
from array import array

import numpy as np
from geometry_msgs.msg import Pose, PoseArray
from sensor_msgs.msg import LaserScan, Range

from r2g_core.common import BaseNode, make_qos, run_node
from r2g_core.world import POST_RADIUS


def extract_landmarks(angles: np.ndarray, ranges: np.ndarray, intens: np.ndarray, thresh: float = 0.5):
    """Yuksek yansimali ardisik isin gruplarini reflektor merkezlerine cevirir -> [(x, y)] govde cercevesi."""
    m = (intens > thresh) & np.isfinite(ranges)
    n = len(m)
    if not m.any() or m.all():
        return []
    start = int(np.argmin(m))             # yansimasiz bir isindan basla: sarmalamayi duzgun ele al
    out, group = [], []
    for k in range(1, n + 1):
        i = (start + k) % n
        if m[i]:
            group.append(i)
        elif group:
            r = float(np.mean(ranges[group])) + POST_RADIUS * 0.8
            a0 = angles[group[0]]
            a = a0 + float(np.mean([(angles[j] - a0 + math.pi) % (2 * math.pi) - math.pi for j in group]))
            out.append((r * math.cos(a), r * math.sin(a)))
            group = []
    return out


class PerceptionNode(BaseNode):
    def __init__(self):
        super().__init__('perception')
        dp = self.declare_parameter
        dp('scan_reliable', False)
        dp('scan_depth', 1)
        dp('front_half_angle_deg', 28.0)
        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.front = math.radians(float(g('front_half_angle_deg')))
        self.pub_scan = self.create_publisher(LaserScan, '/scan_filtered', make_qos(depth=2, reliable=False))
        self.pub_lm = self.create_publisher(PoseArray, '/landmarks', make_qos(depth=5, reliable=False))
        self.pub_clear = self.create_publisher(Range, '/front_clearance', make_qos(depth=1, reliable=False))
        self.create_subscription(LaserScan, '/scan', self._on_scan,
                                 make_qos(depth=int(g('scan_depth')), reliable=bool(g('scan_reliable'))))
        self._last_stamp = 0

    def _on_scan(self, msg: LaserScan) -> None:
        t_in = self.now_ns()
        age_in = self.age_ms(msg.header.stamp)
        self.simulate_load()
        r = np.asarray(msg.ranges, dtype=np.float32)
        inten = np.asarray(msg.intensities, dtype=np.float32)
        ang = msg.angle_min + np.arange(len(r)) * msg.angle_increment
        # 3'lu medyan filtre (tekil aykiri olcumleri bastirir)
        filt = np.median(np.stack([np.roll(r, 1), r, np.roll(r, -1)]), axis=0)

        out = LaserScan()
        out.header = msg.header
        out.angle_min, out.angle_max, out.angle_increment = msg.angle_min, msg.angle_max, msg.angle_increment
        out.range_min, out.range_max = msg.range_min, msg.range_max
        out.ranges = array('f', filt.astype(np.float32).tobytes())
        out.intensities = msg.intensities
        self.pub_scan.publish(out)

        pa = PoseArray()
        pa.header = msg.header
        for x, y in extract_landmarks(ang, r, inten):
            p = Pose()
            p.position.x, p.position.y = float(x), float(y)
            p.orientation.w = 1.0
            pa.poses.append(p)
        self.pub_lm.publish(pa)

        front = filt[np.abs(ang) < self.front]
        front = front[np.isfinite(front)]
        rg = Range()
        rg.header = msg.header
        rg.radiation_type = Range.INFRARED
        rg.field_of_view = 2 * self.front
        rg.min_range, rg.max_range = msg.range_min, msg.range_max
        rg.range = float(front.min()) if front.size else float(msg.range_max)
        self.pub_clear.publish(rg)

        self.tlog.row(t_in, 'scan_rx', '', 0, round(age_in, 3))
        self.tlog.row(self.now_ns(), 'scan_done', '', 0, round(self.age_ms(msg.header.stamp), 3), str(len(pa.poses)))


def main():
    run_node(PerceptionNode)


if __name__ == '__main__':
    main()
