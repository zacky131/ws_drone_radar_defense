"""Master fusion: bearings from all drones + the radar track -> one 3D target estimate.

Two estimators run side by side:

  EKF (constant velocity, ekf.py): position and velocity for tracking, pointing and display.
    Measurements are time-stamped at the sensor; ones that arrive out of sequence (slave link
    latency, radar latency of ~0.3 s) are inserted at their time and the filter is replayed from
    the stored state just before them (window `replay_window`). Older ones are dropped (`late`).

  Snapshot WLS (geometry.py): the latest bearing of every observer, aligned to a common time
    with the EKF velocity, triangulated with and without the radar measurement. Its covariance
    is the deck's per-fix budget (slides 10-15) and gives r50/r90/r95 of that fix. The EKF's own
    covariance treats the slowly varying biases (heading, boresight, GNSS) as if they averaged
    out over frames, and so is optimistic. Both are published (track and fix fields).

Track start: from a radar track, from a snapshot fix of >= 2 observers, or (radar-free, S2) from
a single bearing with the range taken from the target's apparent size (assumed `target_size`,
relative 1 sigma `size_prior_sigma`, plus the pixel noise). A track with no accepted
measurement for `lost_timeout` s is dropped; a bearing fix that disagrees with the EKF by far
more than its own r95 resets it (divergence guard).

Master loss (S5): one instance runs per drone (`host`). The master's is active; the slaves' are
on `standby` and only mirror its published track. When the active one is silent for
`takeover_timeout` * host s, the standby takes over, starts from the mirrored track and
publishes as the new master (TargetEstimate.host). A failed host (/drd/failed) goes silent.

Output: drd_msgs/TargetEstimate on /drd/fusion/estimate at `rate`, predicted to the current time.
"""

import bisect
import math

import numpy as np
import rclpy
from drd_msgs.msg import Bearing, RadarTrack, TargetEstimate
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from std_msgs.msg import String

from drd_fusion import ekf
from drd_fusion.geometry import Ray, triangulate
from drd_world.roles import FAILED_TOPIC, failed_set, latched
from drd_world.stats import containment

NAN = float('nan')


def stamp(msg):
    return Time.from_msg(msg.header.stamp).nanoseconds * 1e-9


class Radar:
    __slots__ = ('t', 'p', 'v', 'cov', 'r95')

    def __init__(self, msg, t):
        self.t = t
        self.p = np.array([msg.position.x, msg.position.y, msg.position.z])
        self.v = np.array([msg.velocity.x, msg.velocity.y, msg.velocity.z])
        self.cov = np.array(msg.covariance).reshape(3, 3)
        self.r95 = msg.r95


class MasterFusion(Node):
    def __init__(self):
        super().__init__('master_fusion')
        n = self.declare_parameter('n', 3).value
        self.host = self.declare_parameter('host', 0).value
        self.active = not self.declare_parameter('standby', False).value
        self.takeover_timeout = self.declare_parameter('takeover_timeout', 1.0).value
        self.target_size = self.declare_parameter('target_size', 0.35).value
        self.size_prior = self.declare_parameter('size_prior_sigma', 0.25).value
        self.size_px_sigma = self.declare_parameter('size_sigma_px', 1.0).value
        self.frame = self.declare_parameter('map_frame', 'map').value
        self.sigma_accel = self.declare_parameter('sigma_accel', 6.0).value
        self.window = self.declare_parameter('replay_window', 2.0).value
        self.lost_timeout = self.declare_parameter('lost_timeout', 4.0).value
        self.fresh = self.declare_parameter('bearing_fresh', 0.5).value
        self.radar_fresh = self.declare_parameter('radar_fresh', 5.0).value
        self.radar_vel_sigma = self.declare_parameter('radar_velocity_sigma', 5.0).value
        rate = self.declare_parameter('rate', 20.0).value

        for i in range(n):
            self.create_subscription(Bearing, f'/drd/drone{i}/bearing', self.on_bearing, 50)
        self.create_subscription(RadarTrack, '/drd/radar/track', self.on_radar, 10)
        self.pub = self.create_publisher(TargetEstimate, '/drd/fusion/estimate', 10)
        self.create_subscription(TargetEstimate, '/drd/fusion/estimate', self.on_estimate, 10)
        self.create_subscription(String, FAILED_TOPIC, self.on_failed, latched())
        self.failed = set()
        self.mirror = None     # (t, msg): latest valid track heard from the active master
        self.t_heard = None    # when the active master was last heard

        self.latest = {}       # observer -> latest Ray
        self.radar = None      # latest Radar
        self.reset()
        self.counts = {'updates': 0, 'rejected': 0, 'late': 0}
        self.fix = None        # cached snapshot fixes
        self.create_timer(1.0 / rate, self.publish)
        self.create_timer(0.2, self.snapshot)

    # -- track ---------------------------------------------------------------------------------

    def reset(self):
        self.base = None       # (t, x, P) before the first entry of hist
        self.hist = []         # [t, seq, kind, data, x, P, accepted]: posterior after each one
        self.keys = []         # (t, seq) of hist, for bisect
        self.seq = 0
        self.t_accept = None

    def start(self, t, p, v, Pp, Pv, why):
        P = np.zeros((6, 6))
        P[0:3, 0:3] = Pp
        P[3:6, 3:6] = Pv
        self.reset()
        self.base = (t, np.concatenate([p, v]), P)
        self.t_accept = t
        self.get_logger().info(f'track started from {why} at ({p[0]:.0f}, {p[1]:.0f}, {p[2]:.0f})')

    def state(self):
        if self.hist:
            e = self.hist[-1]
            return e[0], e[4], e[5]
        return self.base

    def add(self, t, kind, data):
        if self.base is None:
            return
        if t < self.base[0]:
            self.counts['late'] += 1
            return
        key = (t, self.seq)
        self.seq += 1
        i = bisect.bisect(self.keys, key)
        self.keys.insert(i, key)
        self.hist.insert(i, [t, key[1], kind, data, None, None, False])
        self.replay(i)

    def replay(self, i):
        t, x, P = self.base if i == 0 else (self.hist[i - 1][0], self.hist[i - 1][4], self.hist[i - 1][5])
        for e in self.hist[i:]:
            x, P = ekf.predict(x, P, e[0] - t, self.sigma_accel)
            if e[2] == 'bearing':
                x, P, ok = ekf.update_bearing(x, P, e[3])
            else:
                x, P, ok = ekf.update_position(x, P, e[3].p, e[3].cov)
            t = e[0]
            e[4], e[5], e[6] = x, P, ok
        new = self.hist[i]   # count the inserted measurement once, not on every replay
        self.counts['updates' if new[6] else 'rejected'] += 1
        if new[6]:
            self.t_accept = max(self.t_accept, new[0])

    def trim(self, now):
        while self.hist and self.hist[0][0] < now - self.window:
            e = self.hist.pop(0)
            self.keys.pop(0)
            self.base = (e[0], e[4], e[5])

    # -- inputs --------------------------------------------------------------------------------

    def on_bearing(self, msg):
        if not self.active:
            return
        ray = Ray(msg, stamp(msg))
        old = self.latest.get(ray.observer)
        if old is None or ray.t > old.t:
            self.latest[ray.observer] = ray
        if self.base is None:
            fix = self.triangulate_latest(ray.t, None)
            if fix is not None and containment(fix[1])[2] < 100.0:
                self.start(fix[2], fix[0], np.zeros(3), fix[1], 20.0 ** 2 * np.eye(3),
                           f'{len(fix[3])} bearings')
            elif fix is None and msg.size_px > 0 and msg.ifov > 0:
                p, P, r = self.single_ray(ray, msg)
                self.start(ray.t, p, np.zeros(3), P, 20.0 ** 2 * np.eye(3),
                           f'1 bearing of drone{ray.observer}, range {r:.0f} m from target size')
            return
        self.add(ray.t, 'bearing', ray)

    def single_ray(self, ray, msg):
        """Position and covariance from one bearing, the range from the apparent size."""
        r = self.target_size / (msg.size_px * msg.ifov)
        rel = math.hypot(self.size_prior, self.size_px_sigma / msg.size_px)
        u = ray.u
        along = np.outer(u, u)
        s_perp2 = (r * msg.sigma_angle) ** 2 + msg.sigma_origin_h ** 2
        return ray.o + r * u, (rel * r) ** 2 * along + s_perp2 * (np.eye(3) - along), r

    def on_radar(self, msg):
        r = Radar(msg, stamp(msg))
        self.radar = r
        if not self.active:
            return
        if self.base is None:
            self.start(r.t, r.p, r.v, r.cov, self.radar_vel_sigma ** 2 * np.eye(3), 'radar')
            return
        self.add(r.t, 'radar', r)

    # -- master role ---------------------------------------------------------------------------

    def on_failed(self, msg):
        self.failed = failed_set(msg)
        if self.host in self.failed and self.active:
            self.get_logger().warn(f'drone{self.host} failed: fusion silent')
            self.active = False
            self.reset()

    def on_estimate(self, m):
        if m.host == self.host or m.host in self.failed:
            return
        now = self.get_clock().now().nanoseconds * 1e-9
        self.t_heard = now
        if m.valid:
            self.mirror = (stamp(m), m)
        if self.active and m.host < self.host:   # two masters: the lower index keeps the role
            self.get_logger().info(f'drone{m.host} is master, back to standby')
            self.active = False
            self.reset()

    def watchdog(self, now):
        if self.active or self.host in self.failed or self.t_heard is None:
            return
        silent = now - self.t_heard
        if silent < self.takeover_timeout * max(self.host, 1):
            return
        self.active = True
        self.latest.clear()
        self.get_logger().warn(f'master silent for {silent:.1f} s: drone{self.host} takes over')
        if self.mirror is None:
            self.reset()
            return
        t, m = self.mirror
        age = now - t
        v = np.array([m.velocity.x, m.velocity.y, m.velocity.z])
        p = np.array([m.position.x, m.position.y, m.position.z]) + v * age
        Pp = np.array(m.covariance).reshape(3, 3) + (self.radar_vel_sigma * age) ** 2 * np.eye(3)
        self.start(now, p, v, Pp, self.radar_vel_sigma ** 2 * np.eye(3),
                   f'the mirrored track of drone{m.host} ({age:.1f} s old)')

    # -- snapshot fixes ------------------------------------------------------------------------

    def fresh_rays(self, now):
        return [r for r in self.latest.values() if now - r.t < self.fresh]

    def triangulate_latest(self, now, radar, x0=None, v=None, min_rays=2):
        """Snapshot WLS fix at the newest ray's time: (x, cov, t, rays) or None."""
        rays = self.fresh_rays(now)
        if len(rays) < min_rays:
            return None
        t = max(r.t for r in rays)
        if v is not None:
            rays = [r.shifted(v * (t - r.t)) for r in rays]
        prior = None
        if radar is not None:
            age = t - radar.t
            prior = (radar.p + radar.v * age,
                     radar.cov + (self.radar_vel_sigma * abs(age)) ** 2 * np.eye(3))
        fix = triangulate(rays, x0=x0, velocity=v, prior=prior)
        return None if fix is None else (fix[0], fix[1], t, rays)

    def snapshot(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        if now == 0:
            return
        self.watchdog(now)
        if not self.active:
            return
        st = self.state()
        x0 = v = None
        if st is not None:
            x, _ = ekf.predict(st[1], st[2], now - st[0], self.sigma_accel)
            x0, v = x[0:3], x[3:6]
        radar = self.radar if self.radar is not None and now - self.radar.t < self.radar_fresh else None
        fb = self.triangulate_latest(now, None, x0, v)
        fbr = self.triangulate_latest(now, radar, x0, v, min_rays=1) if radar else None
        self.fix = (fb, fbr, radar)
        # divergence guard: a confident bearing fix far from the EKF restarts the track there
        if fb is not None and st is not None:
            r95 = containment(fb[1])[2]
            if r95 < 30.0 and np.linalg.norm(fb[0] - x0) > max(6 * r95, 30.0):
                self.start(fb[2], fb[0], v, fb[1], 20.0 ** 2 * np.eye(3), 'bearing fix (EKF diverged)')

    # -- output --------------------------------------------------------------------------------

    def publish(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        if now == 0 or not self.active:
            return
        self.trim(now)
        m = TargetEstimate()
        m.header.stamp = Time(seconds=now).to_msg()
        m.header.frame_id = self.frame
        m.host = self.host
        m.r50 = m.r90 = m.r95 = m.r95_bearing = m.r95_bearing_radar = m.r95_radar = NAN
        m.updates, m.rejected, m.late = (self.counts[k] for k in ('updates', 'rejected', 'late'))
        st = self.state()
        if st is not None and self.t_accept is not None and now - self.t_accept > self.lost_timeout:
            self.get_logger().info('track lost (no accepted measurement for '
                                   f'{self.lost_timeout:.0f} s)')
            self.reset()
            st = None
        if st is None:
            self.pub.publish(m)
            return
        x, P = ekf.predict(st[1], st[2], now - st[0], self.sigma_accel)
        m.valid = True
        m.position.x, m.position.y, m.position.z = map(float, x[0:3])
        m.velocity.x, m.velocity.y, m.velocity.z = map(float, x[3:6])
        m.covariance = [float(c) for c in P[0:3, 0:3].ravel()]

        fb, fbr, radar = self.fix or (None, None, None)
        if radar is not None:
            m.r95_radar = radar.r95
        if fb is not None:
            m.r95_bearing = containment(fb[1])[2]
        if fbr is not None:
            m.r95_bearing_radar = containment(fbr[1])[2]
        best = fbr if fbr is not None and len(fbr[3]) >= 2 else fb if fb is not None else fbr
        if best is not None:
            p_fix, cov, t_fix = best[0], best[1], best[2]
            m.source = 'bearing+radar' if best is fbr else 'bearing'
        elif radar is not None:   # radar alone
            p_fix, cov, t_fix = radar.p, radar.cov, radar.t
            m.source = 'radar'
        else:
            p_fix = None
        m.n_observers = len(best[3]) if best is not None else 0
        if p_fix is not None:
            m.fix_valid = True
            m.fix_stamp = Time(seconds=t_fix).to_msg()
            m.fix_position.x, m.fix_position.y, m.fix_position.z = map(float, p_fix)
            m.fix_covariance = [float(c) for c in np.asarray(cov).ravel()]
            m.r50, m.r90, m.r95 = containment(cov)
        self.pub.publish(m)


def main():
    rclpy.init()
    node = MasterFusion()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
