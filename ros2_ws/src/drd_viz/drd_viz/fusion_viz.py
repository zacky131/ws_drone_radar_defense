"""Draw the localization in RViz2 and score it against truth.

MarkerArray /drd/fusion/markers:
  rays     every drone's latest bearing (role colour), from its origin to just past the target
  fused    the latest fix with its r50 and r95 spheres (true size) and an error line to the
           truth at the fix time; the EKF track as a dot; a label with r95, both errors,
           observers and the running coverage
  radar    a line from the radar to its latest measurement and the 95 % ellipsoid of that
           measurement (shows how coarse the radar alone is: ~54 m at 1 km)
  formation  the formation status text over the asset

/drd/metrics (std_msgs/String, JSON): fix and track errors, r95, and coverage = fraction of
bearing fixes whose true position lies inside their r95 sphere (should approach 95 % if the
error model is consistent).
"""

import json
import math
from collections import deque

import numpy as np
import rclpy
from drd_msgs.msg import Bearing, RadarTrack, TargetEstimate
from geometry_msgs.msg import Point
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray

from drd_sensors.bearing_sensor import target_callback
from drd_sensors.truth import History
from drd_world import site as site_mod

ROLE = {'master': (1.0, 0.75, 0.1), 'slave': (0.2, 0.6, 1.0)}
FUSED = (1.0, 0.55, 0.0)
RADAR = (1.0, 0.3, 0.3)
CHI2_95_3DOF = 7.815


def secs(stamp):
    return Time.from_msg(stamp).nanoseconds * 1e-9


class FusionViz(Node):
    def __init__(self):
        super().__init__('fusion_viz')
        n = self.declare_parameter('n', 3).value
        self.frame = self.declare_parameter('map_frame', 'map').value
        self.k = self.declare_parameter('marker_scale', 1.0).value
        site = site_mod.load(self.declare_parameter('site', '').value or None)
        r = site['radar']
        self.radar_pos = np.array([*map(float, r['position']), float(r['mast_height'])])
        self.bearings = {}
        self.estimate = None
        self.radar = None
        self.status = ''
        self.hits = deque(maxlen=2000)   # (inside r95?) per scored estimate
        for i in range(n):
            self.create_subscription(Bearing, f'/drd/drone{i}/bearing',
                                     lambda m: self.bearings.__setitem__(m.observer, m), 20)
        self.create_subscription(TargetEstimate, '/drd/fusion/estimate', self.on_estimate, 10)
        self.create_subscription(RadarTrack, '/drd/radar/track', lambda m: setattr(self, 'radar', m), 10)
        self.truth = History(maxlen=500)
        self.create_subscription(Odometry, '/drd/target/truth', target_callback(self.truth), 10)
        self.create_subscription(String, '/drd/formation/status', lambda m: setattr(self, 'status', m.data), 10)
        self.pub = self.create_publisher(MarkerArray, '/drd/fusion/markers', 10)
        self.metrics = self.create_publisher(String, '/drd/metrics', 10)
        self.create_timer(0.1, self.draw)
        self.err_fix = self.err_track = None

    def truth_at(self, t):
        return self.truth.at(t)[0]   # interpolated: a 20 ms offset is ~1 m at 45 m/s

    def on_estimate(self, m):
        self.estimate = m
        self.err_fix = self.err_track = None
        if not m.valid or self.truth.latest_time() is None:
            return
        self.err_track = float(np.linalg.norm(
            np.array([m.position.x, m.position.y, m.position.z]) - self.truth_at(secs(m.header.stamp))))
        if m.fix_valid:
            f = m.fix_position
            self.err_fix = float(np.linalg.norm(np.array([f.x, f.y, f.z]) - self.truth_at(secs(m.fix_stamp))))
            if m.source != 'radar':   # score the bearing fixes: the deck's metric
                self.hits.append(self.err_fix <= m.r95)
        cov = np.array(m.covariance).reshape(3, 3)
        self.metrics.publish(String(data=json.dumps({
            't': secs(m.header.stamp), 'source': m.source, 'n_observers': m.n_observers,
            'error_fix': self.err_fix, 'error_track': self.err_track, 'r50': m.r50, 'r95': m.r95,
            'r95_bearing': m.r95_bearing, 'r95_bearing_radar': m.r95_bearing_radar,
            'r95_radar': m.r95_radar, 'coverage_r95': self.coverage(), 'samples': len(self.hits),
            'track_sigma': math.sqrt(max(np.trace(cov), 0.0) / 3),
            'updates': m.updates, 'rejected': m.rejected, 'late': m.late}, allow_nan=True)))

    def coverage(self):
        return round(sum(self.hits) / len(self.hits), 3) if self.hits else None

    def draw(self):
        now = self.get_clock().now()
        t_now = now.nanoseconds * 1e-9
        k = self.k
        out = MarkerArray()

        def marker(ns, mid, mtype, color, alpha=1.0):
            m = Marker()
            m.header.stamp = now.to_msg()
            m.header.frame_id = self.frame
            m.ns, m.id, m.type, m.action = ns, mid, mtype, Marker.ADD
            m.pose.orientation.w = 1.0
            m.color.r, m.color.g, m.color.b, m.color.a = (float(c) for c in (*color, alpha))
            out.markers.append(m)
            return m

        def delete(ns, mid):
            m = marker(ns, mid, Marker.SPHERE, (0, 0, 0), 0.0)
            m.action = Marker.DELETE

        est = self.estimate if self.estimate is not None and self.estimate.valid else None
        p_est = np.array([est.position.x, est.position.y, est.position.z]) if est else None

        for i in range(8):
            b = self.bearings.get(i)
            if b is None or t_now - secs(b.header.stamp) > 0.5:
                delete('rays', i)
                continue
            o = np.array([b.origin.x, b.origin.y, b.origin.z])
            u = np.array([b.direction.x, b.direction.y, b.direction.z])
            length = 1.15 * max(float((p_est - o) @ u), 20.0) if p_est is not None else 300.0
            m = marker('rays', i, Marker.LINE_LIST, ROLE['master' if i == 0 else 'slave'], 0.9)
            m.scale.x = 0.08 * k
            e = o + length * u
            m.points = [Point(x=o[0], y=o[1], z=o[2]), Point(x=e[0], y=e[1], z=e[2])]

        if est is not None and est.fix_valid:
            fp = np.array([est.fix_position.x, est.fix_position.y, est.fix_position.z])
            for mid, r, a in ((0, est.r95, 0.25), (1, est.r50, 0.45)):
                m = marker('fused', mid, Marker.SPHERE, FUSED, a)
                m.pose.position.x, m.pose.position.y, m.pose.position.z = fp
                m.scale.x = m.scale.y = m.scale.z = 2 * r
            if self.truth.latest_time() is not None:
                t = self.truth_at(secs(est.fix_stamp))
                m = marker('fused', 3, Marker.LINE_LIST, (1.0, 1.0, 1.0), 0.9)
                m.scale.x = 0.05
                m.points = [Point(x=fp[0], y=fp[1], z=fp[2]), Point(x=t[0], y=t[1], z=t[2])]
            else:
                delete('fused', 3)
        else:
            for mid in (0, 1, 3):
                delete('fused', mid)
        if est is not None:
            m = marker('fused', 2, Marker.SPHERE, FUSED, 1.0)   # the track, visible from afar
            m.pose.position.x, m.pose.position.y, m.pose.position.z = p_est
            m.scale.x = m.scale.y = m.scale.z = 0.5 * k
            m = marker('fused', 4, Marker.TEXT_VIEW_FACING, FUSED)
            # below the target, whose own label is above it
            m.pose.position.x, m.pose.position.y = p_est[0], p_est[1]
            m.pose.position.z = p_est[2] - 6.0 * k
            m.scale.z = 2.2 * k
            fmt = lambda e: f'{e:.1f}m' if e is not None else '?'
            cov = self.coverage()
            # no spaces: RViz2 drops them in text markers
            m.text = (f'FIX={est.source or "none"}|n={est.n_observers}\n'
                      f'r95={est.r95:.1f}m|err={fmt(self.err_fix)}\n'
                      f'track_err={fmt(self.err_track)}'
                      + (f'|in_r95={100 * cov:.0f}%' if cov is not None else ''))
        else:
            for mid in (2, 4):
                delete('fused', mid)

        r = self.radar
        if r is not None and t_now - secs(r.header.stamp) < 6.0:
            p = np.array([r.position.x, r.position.y, r.position.z])
            m = marker('radar', 0, Marker.LINE_LIST, RADAR, 0.5)
            m.scale.x = 0.08 * k
            m.points = [Point(x=self.radar_pos[0], y=self.radar_pos[1], z=self.radar_pos[2]),
                        Point(x=p[0], y=p[1], z=p[2])]
            cov = np.array(r.covariance).reshape(3, 3)
            w, v = np.linalg.eigh(cov)
            if np.linalg.det(v) < 0:
                v[:, 0] = -v[:, 0]
            m = marker('radar', 1, Marker.SPHERE, RADAR, 0.2)
            m.pose.position.x, m.pose.position.y, m.pose.position.z = p
            qw, qx, qy, qz = rot_to_quat(v)
            m.pose.orientation.w, m.pose.orientation.x = qw, qx
            m.pose.orientation.y, m.pose.orientation.z = qy, qz
            m.scale.x, m.scale.y, m.scale.z = (2 * math.sqrt(CHI2_95_3DOF * max(x, 0.0)) for x in w)
            m = marker('radar', 2, Marker.TEXT_VIEW_FACING, RADAR)
            mid = (self.radar_pos + p) / 2   # halfway along the radar line, clear of the target
            m.pose.position.x, m.pose.position.y, m.pose.position.z = mid
            m.scale.z = 2.0 * k
            m.text = f'radar|r95={r.r95:.0f}m\nrange={r.range:.0f}m'
        else:
            for mid in range(3):
                delete('radar', mid)

        if self.status:   # high over the asset, above the asset / target / fix labels
            m = marker('formation', 0, Marker.TEXT_VIEW_FACING, (0.85, 0.85, 0.85))
            m.pose.position.z = 40.0 + 30.0 * k
            m.scale.z = 2.2 * k
            m.text = self.status.replace('|', '\n', 2)
        self.pub.publish(out)


def rot_to_quat(R):
    """Rotation matrix (columns = axes) -> quaternion (w, x, y, z)."""
    tr = R[0, 0] + R[1, 1] + R[2, 2]
    if tr > 0:
        s = 2 * math.sqrt(tr + 1)
        return s / 4, (R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s
    i = int(np.argmax([R[0, 0], R[1, 1], R[2, 2]]))
    j, k = (i + 1) % 3, (i + 2) % 3
    s = 2 * math.sqrt(1 + R[i, i] - R[j, j] - R[k, k])
    q = [0.0, 0.0, 0.0]
    q[i] = s / 4
    q[j] = (R[j, i] + R[i, j]) / s
    q[k] = (R[k, i] + R[i, k]) / s
    return (R[k, j] - R[j, k]) / s, *q


def main():
    rclpy.init()
    node = FusionViz()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
