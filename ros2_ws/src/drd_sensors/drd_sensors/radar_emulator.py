"""Ground radar emulator (slide 18): truth -> noisy range/azimuth/elevation every period,
delivered after a latency, as drd_msgs/RadarTrack on /drd/radar/track.

Position and antenna height come from site.yaml (radar.position, radar.mast_height); the error
model from sensors.yaml (radar). The covariance is the polar measurement noise mapped to ENU.
The velocity comes from a small alpha-beta tracker over the measurements. The model itself is
drd_sensors.model.RadarModel (no ROS), shared with the offline sensor-replay Monte Carlo.
"""

import heapq

import numpy as np
import rclpy
from drd_msgs.msg import RadarTrack
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time

from drd_sensors.bearing_sensor import target_callback
from drd_sensors.model import RadarModel, load_config, polar_cov  # noqa: F401  (polar_cov re-exported)
from drd_sensors.truth import History
from drd_world import site as site_mod


class RadarEmulator(Node):
    def __init__(self):
        super().__init__('radar_emulator')
        cfg = load_config(self.declare_parameter('config', '').value)
        site = site_mod.load(self.declare_parameter('site', '').value or None)
        self.frame = self.declare_parameter('map_frame', 'map').value
        seed = self.declare_parameter('seed', -1).value
        r = site['radar']
        pos = np.array([*map(float, r['position']), float(r['mast_height'])])
        self.model = RadarModel(cfg, pos, None if seed < 0 else seed, log=self.get_logger().info)
        c = self.model.c
        self.target = History()
        self.create_subscription(Odometry, '/drd/target/truth', target_callback(self.target), 10)
        self.pub = self.create_publisher(RadarTrack, '/drd/radar/track', 10)
        self.queue = []
        self.create_timer(c['period'], self.measure)
        self.create_timer(0.02, self.deliver)
        self.get_logger().info(f'radar at {pos.tolist()}, every {c["period"]} s, '
                               f'latency {c["latency"]} s, range {c["max_range"]} m')

    def measure(self):
        t = self.get_clock().now().nanoseconds * 1e-9
        z = self.model.measure(t, self.target)
        if z is None:
            return
        m = RadarTrack()
        m.header.stamp = Time(seconds=t).to_msg()
        m.header.frame_id = self.frame
        m.track_id = z.track_id
        m.position.x, m.position.y, m.position.z = map(float, z.p)
        m.velocity.x, m.velocity.y, m.velocity.z = map(float, z.v)
        m.covariance = [float(x) for x in z.cov.ravel()]
        m.range, m.azimuth, m.elevation = z.range, z.azimuth, z.elevation
        m.sigma_range, m.sigma_azimuth, m.sigma_elevation = self.model.sr, self.model.saz, self.model.sel
        m.r95 = z.r95
        heapq.heappush(self.queue, (t + self.model.c['latency'], z.track_id, id(m), m))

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
