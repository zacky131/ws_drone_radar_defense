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

The estimation itself is drd_fusion.core.FusionCore (no ROS), shared with the offline
sensor-replay Monte Carlo; this node adds the master/standby role logic and the ROS I/O.
"""

import numpy as np
import rclpy
from drd_msgs.msg import Bearing, RadarTrack, TargetEstimate
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from std_msgs.msg import String

from drd_fusion.core import DEFAULTS, FusionCore
from drd_world.roles import FAILED_TOPIC, failed_set, latched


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
        self.frame = self.declare_parameter('map_frame', 'map').value
        live = dict(DEFAULTS, track_bias='consider')   # live default: Schmidt bias-aware track (Paper 1, C8)
        params = {k: self.declare_parameter(k, v).value for k, v in live.items() if v is not None and k != 'n_drones'}
        if params['track_bias'] != 'none':   # the bias states follow the sensors' error budget (sensors.yaml)
            from drd_sensors.model import load_config
            cfg = load_config(self.declare_parameter('sensors_config', '').value or None)
            params['bias_errors'], params['bias_gnss'] = cfg['errors'], cfg['gnss']
            params['n_drones'] = n
        rate = self.declare_parameter('rate', 20.0).value
        self.core = FusionCore(params, log=self.get_logger().info)
        self.radar_vel_sigma = params['radar_velocity_sigma']

        for i in range(n):
            self.create_subscription(Bearing, f'/drd/drone{i}/bearing', self.on_bearing, 50)
        self.create_subscription(RadarTrack, '/drd/radar/track', self.on_radar, 10)
        self.pub = self.create_publisher(TargetEstimate, '/drd/fusion/estimate', 10)
        self.create_subscription(TargetEstimate, '/drd/fusion/estimate', self.on_estimate, 10)
        self.create_subscription(String, FAILED_TOPIC, self.on_failed, latched())
        self.failed = set()
        self.mirror = None     # (t, msg): latest valid track heard from the active master
        self.t_heard = None    # when the active master was last heard
        self.create_timer(1.0 / rate, self.publish)
        self.create_timer(0.2, self.snapshot)

    # -- inputs --------------------------------------------------------------------------------

    def on_bearing(self, msg):
        if self.active:
            self.core.on_bearing(msg, stamp(msg))

    def on_radar(self, msg):
        r = Radar(msg, stamp(msg))
        if self.active:
            self.core.on_radar(r)
        else:
            self.core.radar = r

    # -- master role ---------------------------------------------------------------------------

    def on_failed(self, msg):
        self.failed = failed_set(msg)
        if self.host in self.failed and self.active:
            self.get_logger().warn(f'drone{self.host} failed: fusion silent')
            self.active = False
            self.core.reset()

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
            self.core.reset()

    def watchdog(self, now):
        if self.active or self.host in self.failed or self.t_heard is None:
            return
        silent = now - self.t_heard
        if silent < self.takeover_timeout * max(self.host, 1):
            return
        self.active = True
        self.core.latest.clear()
        self.get_logger().warn(f'master silent for {silent:.1f} s: drone{self.host} takes over')
        if self.mirror is None:
            self.core.reset()
            return
        t, m = self.mirror
        age = now - t
        v = np.array([m.velocity.x, m.velocity.y, m.velocity.z])
        p = np.array([m.position.x, m.position.y, m.position.z]) + v * age
        Pp = np.array(m.covariance).reshape(3, 3) + (self.radar_vel_sigma * age) ** 2 * np.eye(3)
        self.core.start(now, p, v, Pp, self.radar_vel_sigma ** 2 * np.eye(3),
                        f'the mirrored track of drone{m.host} ({age:.1f} s old)')

    # -- timers --------------------------------------------------------------------------------

    def snapshot(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        if now == 0:
            return
        self.watchdog(now)
        if self.active:
            self.core.snapshot(now)

    def publish(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        if now == 0 or not self.active:
            return
        e = self.core.estimate(now)
        m = TargetEstimate()
        m.header.stamp = Time(seconds=now).to_msg()
        m.header.frame_id = self.frame
        m.host = self.host
        m.updates, m.rejected, m.late = e.updates, e.rejected, e.late
        m.r50, m.r90, m.r95 = e.r50, e.r90, e.r95
        m.r95_bearing, m.r95_bearing_radar, m.r95_radar = e.r95_bearing, e.r95_bearing_radar, e.r95_radar
        if e.valid:
            m.valid = True
            m.position.x, m.position.y, m.position.z = map(float, e.position)
            m.velocity.x, m.velocity.y, m.velocity.z = map(float, e.velocity)
            m.covariance = [float(c) for c in e.covariance.ravel()]
            m.source = e.source
            m.n_observers = e.n_observers
            if e.fix_valid:
                m.fix_valid = True
                m.fix_stamp = Time(seconds=e.fix_stamp).to_msg()
                m.fix_position.x, m.fix_position.y, m.fix_position.z = map(float, e.fix_position)
                m.fix_covariance = [float(c) for c in e.fix_covariance.ravel()]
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
