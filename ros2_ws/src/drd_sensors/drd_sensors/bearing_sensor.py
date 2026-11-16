"""Bearing sensor emulator: every drone's gimbal camera, from Gazebo truth plus the error budget.

For each drone and frame (sensors.yaml camera.rate, frames of different drones interleaved):

  1. the camera looks along its boresight, which follows the drone's aim point
     (/drd/droneI/aim from formation_ctrl, the point its gimbal is pointed at) with a lag;
     a camera without a fresh aim point (`untasked_after` s) is not tasked and reports nothing
     (drones on standby in their docks);
  2. the target is detected if it is inside the field of view of the current zoom mode, with a
     logistic probability in pixels on target (slide 10);
  3. the line of sight is computed from truth at the exposure time (stamp + sync error) and
     perturbed by heading, gimbal, boresight and centroid errors; the origin is where the drone
     believes it is (truth + GNSS error);
  4. slaves' messages reach the master through the link (latency, jitter, drops); the master's
     own detections do not. The master is whichever drone's fusion is publishing (S5 takeover);
     failed drones (/drd/failed) report nothing.

The apparent size in pixels is reported with noise (camera.size_sigma_px): with one observer,
the master takes the range from it (radar-free cue, S2).

Not modelled (yet): occlusion by trees/buildings, false alarms, association errors (review
notes 4-5). Output: drd_msgs/Bearing on /drd/droneI/bearing.

The sensing itself is in drd_sensors.model (no ROS), shared with the offline sensor-replay
Monte Carlo; this node feeds it Gazebo/ROS truth and the aim points and publishes the result.
"""

import heapq

import numpy as np
import rclpy
from drd_msgs.msg import Bearing, TargetEstimate
from geometry_msgs.msg import PointStamped
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from std_msgs.msg import String

from drd_sensors.model import CameraSuite, load_config  # noqa: F401  (load_config re-exported)
from drd_sensors.truth import GazeboPoses, History, quat_rotate
from drd_world.roles import FAILED_TOPIC, failed_set, latched


def target_callback(hist):
    def cb(msg):
        p = msg.pose.pose.position
        o = msg.pose.pose.orientation
        v = msg.twist.twist.linear
        vm = quat_rotate((o.w, o.x, o.y, o.z), np.array([v.x, v.y, v.z]))
        hist.add(Time.from_msg(msg.header.stamp).nanoseconds * 1e-9, (p.x, p.y, p.z), vm)
    return cb


def to_msg(obs, frame):
    m = Bearing()
    m.header.stamp = Time(seconds=obs.t).to_msg()
    m.header.frame_id = frame
    m.observer = obs.observer
    m.origin.x, m.origin.y, m.origin.z = map(float, obs.origin)
    m.direction.x, m.direction.y, m.direction.z = map(float, obs.direction)
    m.sigma_angle, m.sigma_angle_v, m.sigma_centroid = obs.sigma_angle, obs.sigma_angle_v, obs.sigma_centroid
    m.sigma_origin_h, m.sigma_origin_v = obs.sigma_origin_h, obs.sigma_origin_v
    m.sigma_time = obs.sigma_time
    m.size_px = obs.size_px
    m.ifov = obs.ifov
    m.u, m.v = obs.u, obs.v
    return m


class BearingSensor(Node):
    def __init__(self):
        super().__init__('bearing_sensor')
        self.n = self.declare_parameter('n', 3).value
        world = self.declare_parameter('world', 'drd_site').value
        model = self.declare_parameter('model', 'drd_x500_gimbal').value
        self.frame = self.declare_parameter('map_frame', 'map').value
        cfg = load_config(self.declare_parameter('config', '').value)
        gnss = self.declare_parameter('gnss', '').value
        if gnss:
            cfg['gnss']['mode'] = gnss
        seed = self.declare_parameter('seed', -1).value
        self.cfg = cfg
        self.suite = CameraSuite(cfg, self.n, None if seed < 0 else seed)
        self.aims = [None] * self.n   # (point, stamp) per drone
        self.names = [f'{model}_{i}' for i in range(self.n)]
        self.poses = GazeboPoses(world, self.names)
        self.target = History()
        self.create_subscription(Odometry, '/drd/target/truth', target_callback(self.target), 10)
        self.pubs = []
        for i in range(self.n):
            self.pubs.append(self.create_publisher(Bearing, f'/drd/drone{i}/bearing', 10))
            self.create_subscription(PointStamped, f'/drd/drone{i}/aim', lambda m, i=i: self.on_aim(i, m), 10)
        self.master = 0
        self.failed = set()
        self.create_subscription(TargetEstimate, '/drd/fusion/estimate',
                                 lambda m: setattr(self, 'master', m.host), 10)
        self.create_subscription(String, FAILED_TOPIC,
                                 lambda m: setattr(self, 'failed', failed_set(m)), latched())
        self.queue = []   # (delivery time, seq, drone, msg): the slaves' link
        self.seq = 0
        self.next = 0     # drone whose frame is next
        self.create_timer(1.0 / (self.suite.rate * self.n), self.frame_tick)
        self.create_timer(0.005, self.deliver)
        g = cfg['gnss']
        self.get_logger().info(f'{self.n} cameras at {self.suite.rate} Hz, GNSS {g["mode"]} '
                               f'(common fraction {g["common_fraction"]}), seed {self.suite.seed}')

    def on_aim(self, i, m):
        a = m.point
        self.aims[i] = (np.array([a.x, a.y, a.z]), Time.from_msg(m.header.stamp).nanoseconds * 1e-9)

    def frame_tick(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        if now == 0:
            return
        i = self.next
        self.next = (i + 1) % self.n
        if i in self.failed:
            return
        obs = self.suite.observe(i, now, self.poses.hist[self.names[i]], self.target, self.aims[i])
        if obs is None:
            return
        msg = to_msg(obs, self.frame)
        if i == self.master:
            self.pubs[i].publish(msg)
            return
        delay = self.suite.link_delay()
        if delay is None:
            return
        heapq.heappush(self.queue, (now + delay, self.seq, i, msg))
        self.seq += 1

    def deliver(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        while self.queue and self.queue[0][0] <= now:
            _, _, i, msg = heapq.heappop(self.queue)
            if i not in self.failed:
                self.pubs[i].publish(msg)


def main():
    rclpy.init()
    node = BearingSensor()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
