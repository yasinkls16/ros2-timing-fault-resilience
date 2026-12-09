"""Global planlayici: /map + /pose + /goal -> /plan (A*). Periyodik yeniden planlama yapar."""
from __future__ import annotations

import numpy as np
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid, Path

from r2g_core.algorithms.astar import plan_path
from r2g_core.common import BaseNode, latched_qos, make_qos, run_node, stamp_to_ns


class PlannerNode(BaseNode):
    def __init__(self):
        super().__init__('planner')
        dp = self.declare_parameter
        dp('replan_hz', 1.0)
        dp('inflate_m', 0.40)
        dp('k_down', 2)
        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.inflate = float(g('inflate_m'))
        self.k = int(g('k_down'))
        self.occ = None
        self.res = 0.1
        self.pose = None
        self.pose_stamp = None
        self.goal = None
        self.goal_id = ''
        self.pub = self.create_publisher(Path, '/plan', latched_qos())
        self.create_subscription(OccupancyGrid, '/map', self._on_map, latched_qos())
        self.create_subscription(PoseWithCovarianceStamped, '/pose', self._on_pose,
                                 make_qos(depth=1, reliable=False))
        self.create_subscription(PoseStamped, '/goal', self._on_goal, latched_qos())
        self.create_timer(1.0 / float(g('replan_hz')), self._plan)

    def _on_map(self, m: OccupancyGrid) -> None:
        self.occ = (np.asarray(m.data, dtype=np.int8).reshape(m.info.height, m.info.width) > 50)
        self.res = float(m.info.resolution)

    def _on_pose(self, m: PoseWithCovarianceStamped) -> None:
        self.pose = (m.pose.pose.position.x, m.pose.pose.position.y)
        self.pose_stamp = m.header.stamp

    def _on_goal(self, m: PoseStamped) -> None:
        self.goal = (m.pose.position.x, m.pose.position.y)
        self.goal_id = m.header.frame_id
        self.tlog.row(self.now_ns(), 'goal_rx', self.goal_id, stamp_to_ns(m.header.stamp), 0)
        self._plan()

    def _plan(self) -> None:
        if self.occ is None or self.pose is None or self.goal is None:
            return
        t0 = self.now_ns()
        self.simulate_load()
        pts = plan_path(self.occ, self.res, self.pose, self.goal, self.inflate, self.k)
        path = Path()
        path.header.stamp = self.pose_stamp       # veri kokeni: plan bu konum olcumune dayanir
        path.header.frame_id = 'map'
        if pts is not None:
            for x, y in pts:
                ps = PoseStamped()
                ps.pose.position.x, ps.pose.position.y = float(x), float(y)
                ps.pose.orientation.w = 1.0
                path.poses.append(ps)
        self.pub.publish(path)
        length = float(np.sum(np.hypot(*np.diff(pts, axis=0).T))) if pts is not None and len(pts) > 1 else -1.0
        self.tlog.row(self.now_ns(), 'plan', self.goal_id, stamp_to_ns(self.pose_stamp),
                      round((self.now_ns() - t0) / 1e6, 2), f'{length:.2f}')
        if pts is not None:      # gorsellestirme icin seyreltilmis yol
            self.tlog.row(self.now_ns(), 'path', self.goal_id, 0, len(pts),
                          '|'.join(f'{x:.2f}:{y:.2f}' for x, y in pts[::4]))


def main():
    run_node(PlannerNode)


if __name__ == '__main__':
    main()
