"""2B kinematik robot simulatoru (diferansiyel surus + 360 derece lidar + tekerlek odometrisi).

Bilerek hafif tutulmustur: fizik motoru/GPU yuku olmadigi icin olculen gecikme ve jitter,
simulatorun degil ROS 2 iletisim ve zamanlama katmaninin davranisini yansitir.

Yayinlar : /scan (LaserScan), /odom (Odometry, kayan), /ground_truth (Odometry), /sim/world, TF
Abonelik : /cmd_vel (TwistStamped) - guard'in cikisi
"""
from __future__ import annotations

import math
from array import array

import numpy as np
from geometry_msgs.msg import TransformStamped, TwistStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from sensor_msgs.msg import LaserScan
from tf2_ros import TransformBroadcaster
from visualization_msgs.msg import Marker, MarkerArray

from r2g_core.common import BaseNode, latched_qos, make_qos, ns_to_stamp, run_node, sensor_qos, stamp_to_ns, \
    wrap, yaw_to_quat
from r2g_core.world import World, raycast


class DynObstacle:
    def __init__(self, spec):
        self.size = tuple(map(float, spec['size']))
        self.path = [np.array(p, dtype=float) for p in spec['path']]
        self.speed = float(spec.get('speed', 0.4))
        self.t_start = float(spec.get('t_start', 0.0))
        self.s = 0.0
        self.dir = 1.0
        self.length = float(np.linalg.norm(self.path[1] - self.path[0]))

    @property
    def center(self):
        return self.path[0] + (self.path[1] - self.path[0]) * (self.s / max(1e-6, self.length))

    def rect(self):
        c = self.center
        return (c[0] - self.size[0] / 2, c[1] - self.size[1] / 2, self.size[0], self.size[1])

    def step(self, dt, robot_xy):
        c = self.center
        u = (self.path[1] - self.path[0]) / max(1e-6, self.length) * self.dir
        rel = np.array(robot_xy) - c
        ahead, side = float(rel @ u), float(abs(rel[0] * u[1] - rel[1] * u[0]))
        if 0.0 < ahead < 1.4 and side < 0.9:      # onunde robot var: bekle (surucu frene basar)
            return
        if float(np.linalg.norm(rel)) < 0.85:
            return
        self.s += self.dir * self.speed * dt
        if self.s >= self.length:
            self.s, self.dir = self.length, -1.0
        elif self.s <= 0.0:
            self.s, self.dir = 0.0, 1.0


class SimNode(BaseNode):
    def __init__(self):
        super().__init__('sim')
        dp = self.declare_parameter
        dp('world_file', '')
        dp('physics_hz', 100.0)
        dp('scan_hz', 10.0)
        dp('odom_hz', 50.0)
        dp('beams', 360)
        dp('max_range', 8.0)
        dp('scan_noise', 0.01)
        dp('robot_radius', 0.25)
        dp('v_max', 1.0)
        dp('w_max', 1.6)
        dp('a_max', 1.5)
        dp('alpha_max', 4.0)
        dp('cmd_timeout_ms', 0.0)       # 0: surucude gozcu yok (son komutu surdurur)
        dp('odom_scale_err', 0.03)
        dp('odom_gyro_bias', 0.006)
        dp('odom_noise', 0.02)
        dp('seed', 7)
        dp('publish_viz', True)
        dp('scan_reliable', False)       # /scan yayincisinin guvenilirlik QoS'u
        dp('scan_depth', 5)
        dp('scan_clock_offset_ms', 0.0)  # lidar saatinin odometri saatine gore kaymasi
        g = lambda n: self.get_parameter(n).value  # noqa: E731

        self.world = World(g('world_file') or None)
        self.base_grid = self.world.base_truth_grid()
        self.dyn = [DynObstacle(s) for s in self.world.dynamic]
        self.rng = np.random.default_rng(int(g('seed')))
        self.radius = float(g('robot_radius'))
        self.v_max, self.w_max = float(g('v_max')), float(g('w_max'))
        self.a_max, self.alpha_max = float(g('a_max')), float(g('alpha_max'))
        self.max_range = float(g('max_range'))
        self.scan_noise = float(g('scan_noise'))
        n_b = int(g('beams'))
        self.angles = -math.pi + np.arange(n_b) * (2 * math.pi / n_b)
        self.knobs['cmd_timeout_ms'] = float(g('cmd_timeout_ms'))
        self.knobs['scan_clock_offset_ms'] = float(g('scan_clock_offset_ms'))
        self.knobs['scan_drop'] = 0.0    # 1: lidar surucusu sustu (sensor arizasi)

        # durum
        self.x, self.y, self.th = self.world.start
        self.v = self.w = 0.0
        self.ox, self.oy, self.oth = self.x, self.y, self.th   # odometri (kayan) pozu
        self.cmd_v = self.cmd_w = 0.0
        self.cmd_rx_ns = 0
        self.cmd_stamp_ns = 0
        self.collisions = 0
        self.in_collision = False
        self.dist = 0.0
        self._last_step = self.get_clock().now().nanoseconds
        self._log_div = 0
        r = self.world.res
        k = int(math.ceil(self.radius / r))
        yy, xx = np.mgrid[-k:k + 1, -k:k + 1]
        m = (xx * r) ** 2 + (yy * r) ** 2 <= self.radius ** 2
        self._disc = (yy[m], xx[m])

        self.pub_scan = self.create_publisher(
            LaserScan, '/scan', make_qos(depth=int(g('scan_depth')), reliable=bool(g('scan_reliable'))))
        self.pub_odom = self.create_publisher(Odometry, '/odom', sensor_qos(10))
        self.pub_gt = self.create_publisher(Odometry, '/ground_truth', sensor_qos(10))
        self.create_subscription(TwistStamped, '/cmd_vel', self._on_cmd, make_qos(depth=1, reliable=False))
        self.viz = bool(g('publish_viz'))
        if self.viz:
            self.pub_world = self.create_publisher(OccupancyGrid, '/sim/world', latched_qos())
            self.pub_mark = self.create_publisher(MarkerArray, '/sim/markers', make_qos(depth=2))
            self.tf = TransformBroadcaster(self)
            self.create_timer(1.0, self._publish_world)
            self.create_timer(0.1, self._publish_markers)
        self.create_timer(1.0 / float(g('physics_hz')), self._step)
        self.create_timer(1.0 / float(g('scan_hz')), self._scan)
        self.create_timer(1.0 / float(g('odom_hz')), self._odom)
        self.get_logger().info(f'sim hazir: dunya={self.world.name} {self.world.w}x{self.world.h} m')

    # ------------------------------------------------------------------ dunya
    def _grid_now(self) -> np.ndarray:
        g = self.base_grid.copy()
        return self.world.paint_dynamic(g, [d.rect() for d in self.dyn])

    def _collides(self, grid, x, y) -> bool:
        r = self.world.res
        iy = int(y / r) + self._disc[0]
        ix = int(x / r) + self._disc[1]
        ok = (iy >= 0) & (ix >= 0) & (iy < grid.shape[0]) & (ix < grid.shape[1])
        if not ok.all():
            return True
        return bool(grid[iy, ix].any())

    # ------------------------------------------------------------------ komut
    def _on_cmd(self, msg: TwistStamped) -> None:
        now = self.now_ns()
        self.cmd_v = float(np.clip(msg.twist.linear.x, -self.v_max, self.v_max))
        self.cmd_w = float(np.clip(msg.twist.angular.z, -self.w_max, self.w_max))
        self.cmd_rx_ns = now
        self.cmd_stamp_ns = stamp_to_ns(msg.header.stamp)
        # uctan uca dongu gecikmesi: komutun dayandigi olcum ani -> aktuatore varis
        self.tlog.row(now, 'cmd_rx', msg.header.frame_id, self.cmd_stamp_ns, (now - self.cmd_stamp_ns) / 1e6)

    # ------------------------------------------------------------------ fizik
    def _step(self) -> None:
        t = self.get_clock().now().nanoseconds
        dt = min(0.05, max(1e-4, (t - self._last_step) / 1e9))
        self._last_step = t
        cv, cw = self.cmd_v, self.cmd_w
        to = self.knobs['cmd_timeout_ms']
        if to > 0 and (self.now_ns() - self.cmd_rx_ns) / 1e6 > to:
            cv = cw = 0.0                      # motor surucusu gozcusu
        self.v += float(np.clip(cv - self.v, -self.a_max * dt, self.a_max * dt))
        self.w += float(np.clip(cw - self.w, -self.alpha_max * dt, self.alpha_max * dt))
        for d in self.dyn:
            d.step(dt, (self.x, self.y))
        grid = self._grid_now()
        nx = self.x + self.v * math.cos(self.th) * dt
        ny = self.y + self.v * math.sin(self.th) * dt
        nth = wrap(self.th + self.w * dt)
        hit = self._collides(grid, nx, ny)
        if hit:
            if not self.in_collision:
                self.collisions += 1
                self.tlog.row(self.now_ns(), 'collision', '', 0, self.collisions, f'{self.x:.3f};{self.y:.3f}')
                self.get_logger().warn(f'CARPISMA #{self.collisions} ({self.x:.2f},{self.y:.2f})')
            self.in_collision = True
            self.v = 0.0
            d_tr = 0.0
        else:
            self.in_collision = False
            d_tr = self.v * dt
            self.x, self.y = nx, ny
        d_rot = wrap(nth - self.th)
        self.th = nth
        self.dist += abs(d_tr)
        # kayan odometri: olcek hatasi + jiroskop sapmasi + gurultu
        p = self.get_parameter
        n = float(p('odom_noise').value)
        o_tr = d_tr * (1.0 + float(p('odom_scale_err').value)) + self.rng.normal(0, n * abs(d_tr) + 1e-6)
        o_rot = d_rot + float(p('odom_gyro_bias').value) * dt + self.rng.normal(0, n * abs(d_rot) + 1e-6)
        self.ox += o_tr * math.cos(self.oth + o_rot / 2)
        self.oy += o_tr * math.sin(self.oth + o_rot / 2)
        self.oth = wrap(self.oth + o_rot)
        self._log_div += 1
        if self._log_div % 5 == 0:
            self.tlog.row(self.now_ns(), 'state', '', 0, round(self.v, 4),
                          f'{self.x:.4f};{self.y:.4f};{self.th:.4f};{self.w:.4f};{int(self.in_collision)}')

    # ------------------------------------------------------------------ sensorler
    def _scan(self) -> None:
        if self.knobs['scan_drop'] > 0.5:
            return
        grid = self._grid_now()
        rng, val = raycast(grid, self.world.res, self.x, self.y, self.th, self.angles, self.max_range)
        rng = rng + self.rng.normal(0, self.scan_noise, rng.shape)
        m = LaserScan()
        m.header.stamp = ns_to_stamp(self.now_ns() + int(self.knobs['scan_clock_offset_ms'] * 1e6))
        m.header.frame_id = 'base_link'
        m.angle_min = float(self.angles[0])
        m.angle_max = float(self.angles[-1])
        m.angle_increment = float(self.angles[1] - self.angles[0])
        m.range_min, m.range_max = 0.05, self.max_range
        m.ranges = array('f', rng.astype(np.float32).tobytes())
        m.intensities = array('f', np.where(val == 2, 1.0, 0.1).astype(np.float32).tobytes())
        self.pub_scan.publish(m)
        fin = rng[np.isfinite(rng)]
        clear = float(fin.min() - self.radius) if fin.size else self.max_range
        self.tlog.row(self.now_ns(), 'clearance', '', 0, round(clear, 4))
        for i, d in enumerate(self.dyn):
            c = d.center
            self.tlog.row(self.now_ns(), 'dyn', str(i), 0, 0, f'{c[0]:.3f};{c[1]:.3f};{d.size[0]};{d.size[1]}')

    def _odom(self) -> None:
        now = self.now_ns()
        for pub, (x, y, th), frame in ((self.pub_odom, (self.ox, self.oy, self.oth), 'odom'),
                                       (self.pub_gt, (self.x, self.y, self.th), 'map')):
            m = Odometry()
            m.header.stamp = ns_to_stamp(now)
            m.header.frame_id = frame
            m.child_frame_id = 'base_link'
            m.pose.pose.position.x, m.pose.pose.position.y = float(x), float(y)
            q = yaw_to_quat(th)
            m.pose.pose.orientation.z, m.pose.pose.orientation.w = q[2], q[3]
            m.twist.twist.linear.x, m.twist.twist.angular.z = float(self.v), float(self.w)
            pub.publish(m)
        if self.viz:
            t = TransformStamped()
            t.header.stamp = ns_to_stamp(now)
            t.header.frame_id, t.child_frame_id = 'map', 'base_link_true'
            t.transform.translation.x, t.transform.translation.y = float(self.x), float(self.y)
            q = yaw_to_quat(self.th)
            t.transform.rotation.z, t.transform.rotation.w = q[2], q[3]
            self.tf.sendTransform(t)

    # ------------------------------------------------------------------ gorsellestirme
    def _publish_world(self) -> None:
        k = 2
        g = self._grid_now()
        g = g[:g.shape[0] // k * k, :g.shape[1] // k * k].reshape(g.shape[0] // k, k, g.shape[1] // k, k).max(
            axis=(1, 3))
        m = OccupancyGrid()
        m.header.stamp = ns_to_stamp(self.now_ns())
        m.header.frame_id = 'map'
        m.info.resolution = self.world.res * k
        m.info.width, m.info.height = g.shape[1], g.shape[0]
        m.info.origin.orientation.w = 1.0
        m.data = array('b', np.where(g > 0, 100, 0).astype(np.int8).tobytes())
        self.pub_world.publish(m)

    def _publish_markers(self) -> None:
        arr = MarkerArray()
        stamp = ns_to_stamp(self.now_ns())

        def mk(i, typ, x, y, sx, sy, sz, rgba, yaw=0.0):
            m = Marker()
            m.header.stamp, m.header.frame_id = stamp, 'map'
            m.ns, m.id, m.type, m.action = 'sim', i, typ, Marker.ADD
            m.pose.position.x, m.pose.position.y, m.pose.position.z = float(x), float(y), sz / 2
            q = yaw_to_quat(yaw)
            m.pose.orientation.z, m.pose.orientation.w = q[2], q[3]
            m.scale.x, m.scale.y, m.scale.z = sx, sy, sz
            m.color.r, m.color.g, m.color.b, m.color.a = rgba
            return m

        arr.markers.append(mk(0, Marker.CYLINDER, self.x, self.y, 2 * self.radius, 2 * self.radius, 0.3,
                              (0.1, 0.5, 1.0, 0.9)))
        arr.markers.append(mk(1, Marker.ARROW, self.x, self.y, 0.45, 0.08, 0.08, (1.0, 1.0, 1.0, 1.0), self.th))
        for i, d in enumerate(self.dyn):
            c = d.center
            arr.markers.append(mk(10 + i, Marker.CUBE, c[0], c[1], d.size[0], d.size[1], 0.6, (1.0, 0.5, 0.0, 0.9)))
        for i, (lx, ly) in enumerate(self.world.landmarks):
            arr.markers.append(mk(100 + i, Marker.CYLINDER, lx, ly, 0.24, 0.24, 1.0, (1.0, 1.0, 0.0, 0.9)))
        self.pub_mark.publish(arr)


def main():
    run_node(SimNode)


if __name__ == '__main__':
    main()
