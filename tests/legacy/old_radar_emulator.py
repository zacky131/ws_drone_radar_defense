"""Ground radar emulator (slide 18): truth -> noisy range/azimuth/elevation every period,
delivered after a latency, as drd_msgs/RadarTrack on /drd/radar/track.

Position and antenna height come from site.yaml (radar.position, radar.mast_height); the error
model from sensors.yaml (radar). The covariance is the polar measurement noise mapped to ENU.
The velocity comes from a small alpha-beta tracker over the measurements.
"""

import heapq
import math

import numpy as np
import rclpy
from drd_msgs.msg import RadarTrack
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time

from old_bearing_sensor import load_config, target_callback
from drd_sensors.truth import History
from drd_world import site as site_mod
from drd_world.stats import containment

ALPHA, BETA = 0.5, 0.2   # alpha-beta tracker gains


def polar_cov(r, az, el, sr, saz, sel):
    """ENU covariance of a range/azimuth/elevation measurement."""
    ca, sa, ce, se = math.cos(az), math.sin(az), math.cos(el), math.sin(el)
    # columns: d/dr, d/daz, d/del of (r ce ca, r ce sa, r se)
    J = np.array([[ce * ca, -r * ce * sa, -r * se * ca],
                  [ce * sa, r * ce * ca, -r * se * sa],
                  [se, 0.0, r * ce]])
    return J @ np.diag([sr * sr, saz * saz, sel * sel]) @ J.T


class RadarEmulator(Node):
    def __init__(self):
        super().__init__('radar_emulator')
        cfg = load_config(self.declare_parameter('config', '').value)
        site = site_mod.load(self.declare_parameter('site', '').value or None)
        self.frame = self.declare_parameter('map_frame', 'map').value
        r = site['radar']
        self.pos = np.array([*map(float, r['position']), float(r['mast_height'])])
        c = self.c = cfg['radar']
        self.sr = c['sigma_range']
        self.saz = math.radians(c['sigma_azimuth_deg'])
        self.sel = math.radians(c['sigma_elevation_deg'])
        self.rng = np.random.default_rng(cfg['seed'] + 1000)
        self.target = History()
        self.create_subscription(Odometry, '/drd/target/truth', target_callback(self.target), 10)
        self.pub = self.create_publisher(RadarTrack, '/drd/radar/track', 10)
        self.queue = []
        self.track = None      # (t, position, velocity)
        self.track_id = 0
        self.misses = 0
        self.create_timer(c['period'], self.measure)
        self.create_timer(0.02, self.deliver)
        self.get_logger().info(f'radar at {self.pos.tolist()}, every {c["period"]} s, '
                               f'latency {c["latency"]} s, range {c["max_range"]} m')

    def measure(self):
        t = self.get_clock().now().nanoseconds * 1e-9
        p, _ = self.target.at(t)
        if p is None:
            return
        d = p - self.pos
        r = float(np.linalg.norm(d))
        if not (self.c['min_range'] <= r <= self.c['max_range']) or self.rng.random() > self.c['p_detect']:
            self.misses += 1
            if self.track is not None and self.misses > self.c['coast']:
                self.get_logger().info(f'track {self.track_id} dropped')
                self.track = None
            return
        self.misses = 0
        az = math.atan2(d[1], d[0]) + self.rng.normal(0.0, self.saz)
        el = math.atan2(d[2], math.hypot(d[0], d[1])) + self.rng.normal(0.0, self.sel)
        rm = r + self.rng.normal(0.0, self.sr)
        z = self.pos + rm * np.array([math.cos(el) * math.cos(az), math.cos(el) * math.sin(az), math.sin(el)])

        # the published position is the raw measurement; the tracker only supplies the velocity
        if self.track is None:
            self.track_id += 1
            x, v = z, np.zeros(3)
            self.get_logger().info(f'track {self.track_id} started at {r:.0f} m')
        else:
            t0, x0, v0 = self.track
            dt = t - t0
            xp = x0 + v0 * dt
            x, v = xp + ALPHA * (z - xp), v0 + BETA / dt * (z - xp)
        self.track = (t, x, v)

        cov = polar_cov(rm, az, el, self.sr, self.saz, self.sel)
        m = RadarTrack()
        m.header.stamp = Time(seconds=t).to_msg()
        m.header.frame_id = self.frame
        m.track_id = self.track_id
        m.position.x, m.position.y, m.position.z = map(float, z)
        m.velocity.x, m.velocity.y, m.velocity.z = map(float, v)
        m.covariance = [float(x) for x in cov.ravel()]
        m.range, m.azimuth, m.elevation = rm, az, el
        m.sigma_range, m.sigma_azimuth, m.sigma_elevation = self.sr, self.saz, self.sel
        m.r95 = containment(cov)[2]
        heapq.heappush(self.queue, (t + self.c['latency'], self.track_id, id(m), m))

    def deliver(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        while self.queue and self.queue[0][0] <= now:
            self.pub.publish(heapq.heappop(self.queue)[3])


def main():
    rclpy.init()
    node = RadarEmulator()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
