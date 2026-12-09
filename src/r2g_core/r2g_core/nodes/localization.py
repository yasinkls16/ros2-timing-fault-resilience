"""Konum kestirimi: odometri + reflektor gozlemleri (EKF). Gecikmis olcum ve yeniden baslama destekli.

Yeniden baslama dayanikliligi: tahmin periyodik olarak diske yazilir (checkpoint). Surec cokup
yeniden baslarsa son tahmin + o andan beri odometrinin kat ettigi yol ile kaldigi yerden devam eder.
"""
from __future__ import annotations

import numpy as np
from geometry_msgs.msg import PoseArray, PoseWithCovarianceStamped, TransformStamped
from nav_msgs.msg import Odometry
from tf2_ros import TransformBroadcaster

from r2g_core.algorithms.ekf import LandmarkEKF, compose, relative
from r2g_core.common import BaseNode, make_qos, ns_to_stamp, quat_to_yaw, run_node, sensor_qos, stamp_to_ns, \
    yaw_to_quat
from r2g_core.world import World


class LocalizationNode(BaseNode):
    def __init__(self):
        super().__init__('localization')
        dp = self.declare_parameter
        dp('world_file', '')
        dp('publish_every', 2)           # her N odometri mesajinda bir poz yayini (50 Hz -> 25 Hz)
        dp('publish_tf', True)
        dp('use_landmarks', True)
        dp('max_meas_age_ms', 3500.0)     # odometri tamponu (5 s) icinde kalmali
        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.world = World(g('world_file') or None)
        self.ekf = LandmarkEKF(self.world.landmarks, self.world.start)
        self._every = max(1, int(g('publish_every')))
        self._count = 0
        self._restored = None
        ck = self.load_checkpoint()
        if ck:
            self._restored = ck
            self.get_logger().warn('checkpoint bulundu: onceki tahminden devam ediliyor')
        self.pub = self.create_publisher(PoseWithCovarianceStamped, '/pose', make_qos(depth=2, reliable=False))
        self.tf = TransformBroadcaster(self) if bool(g('publish_tf')) else None
        self.create_subscription(Odometry, '/odom', self._on_odom, sensor_qos(20))
        if bool(g('use_landmarks')):
            self.create_subscription(PoseArray, '/landmarks', self._on_lm, make_qos(depth=5, reliable=False))
        self.create_timer(0.5, self._checkpoint)

    def _on_odom(self, msg: Odometry) -> None:
        t = stamp_to_ns(msg.header.stamp)
        p = msg.pose.pose
        o = (p.position.x, p.position.y, quat_to_yaw(p.orientation))
        if self._restored is not None:
            # cokme oncesi tahmin (+) o andan bu yana odometri hareketi
            ck, self._restored = self._restored, None
            d = relative(np.array(ck['odom']), np.array(o))
            self.ekf.x = compose(np.array(ck['x']), d)
            self.ekf.P = np.array(ck['P']) + np.diag([0.05, 0.05, 0.02])
            self.tlog.row(self.now_ns(), 'restored', '', t, float(np.hypot(d[0], d[1])))
        self.ekf.predict(t, o)
        self._count += 1
        if self._count % self._every:
            return
        self.simulate_load()
        x, y, th = self.ekf.x
        out = PoseWithCovarianceStamped()
        out.header.stamp = msg.header.stamp        # veri kokeni: odometri olcum ani
        out.header.frame_id = 'map'
        out.pose.pose.position.x, out.pose.pose.position.y = float(x), float(y)
        q = yaw_to_quat(th)
        out.pose.pose.orientation.z, out.pose.pose.orientation.w = q[2], q[3]
        cov = [0.0] * 36
        P = self.ekf.P
        cov[0], cov[1], cov[6], cov[7], cov[35] = float(P[0, 0]), float(P[0, 1]), float(P[1, 0]), float(P[1, 1]), \
            float(P[2, 2])
        out.pose.covariance = cov
        self.pub.publish(out)
        if self.tf is not None:
            tr = TransformStamped()
            tr.header.stamp = ns_to_stamp(self.now_ns())
            tr.header.frame_id, tr.child_frame_id = 'map', 'base_link'
            tr.transform.translation.x, tr.transform.translation.y = float(x), float(y)
            tr.transform.rotation.z, tr.transform.rotation.w = q[2], q[3]
            self.tf.sendTransform(tr)
        if self._count % (self._every * 5) == 0:
            self.tlog.row(self.now_ns(), 'est', '', t, round(self.ekf.sigma_xy, 4), f'{x:.4f};{y:.4f};{th:.4f}')

    def _on_lm(self, msg: PoseArray) -> None:
        age = self.age_ms(msg.header.stamp)
        if age > float(self.get_parameter('max_meas_age_ms').value):
            self.ekf.stats['rejected_time'] += len(msg.poses)
            self.tlog.row(self.now_ns(), 'lm_rejected_old', '', 0, round(age, 2))
            return
        obs = [(p.position.x, p.position.y) for p in msg.poses]
        n = self.ekf.update(stamp_to_ns(msg.header.stamp), obs)
        self.tlog.row(self.now_ns(), 'lm_update', '', 0, round(age, 2), f'{n};{len(obs)}')

    def _checkpoint(self) -> None:
        if self.ekf._last_odom is None:
            return
        self.save_checkpoint({'x': self.ekf.x.tolist(), 'P': self.ekf.P.tolist(),
                              'odom': np.asarray(self.ekf._last_odom).tolist()})


def main():
    run_node(LocalizationNode)


if __name__ == '__main__':
    main()
