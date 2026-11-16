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
"""

import heapq
import math
import os

import numpy as np
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from drd_msgs.msg import Bearing, TargetEstimate
from geometry_msgs.msg import PointStamped
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from std_msgs.msg import String

from drd_sensors.errors import GaussMarkov, from_spec
from drd_sensors.truth import GazeboPoses, History, quat_rotate
from drd_world.roles import FAILED_TOPIC, failed_set, latched

UP = np.array([0.0, 0.0, 1.0])
DEG = math.pi / 180


def load_config(path):
    path = path or os.path.join(get_package_share_directory('drd_sensors'), 'config', 'sensors.yaml')
    with open(path) as f:
        return yaml.safe_load(f)


def target_callback(hist):
    def cb(msg):
        p = msg.pose.pose.position
        o = msg.pose.pose.orientation
        v = msg.twist.twist.linear   # child (body) frame -> map
        vm = quat_rotate((o.w, o.x, o.y, o.z), np.array([v.x, v.y, v.z]))
        hist.add(Time.from_msg(msg.header.stamp).nanoseconds * 1e-9, (p.x, p.y, p.z), vm)
    return cb


class Camera:
    def __init__(self, idx, cfg, rng, gnss_common):
        self.idx = idx
        e = cfg['errors']
        self.heading = from_spec(rng, e['heading'], 'sigma_deg', DEG)
        self.gimbal = from_spec(rng, e['gimbal'], 'sigma_deg', DEG, 2)
        self.boresight = from_spec(rng, e['boresight'], 'sigma_deg', DEG, 2)
        self.sync = from_spec(rng, e['sync'], 'sigma_ms', 1e-3)
        g = cfg['gnss']
        sg = g['modes'][g['mode']]
        self.gnss_sigma = np.array([sg['horizontal'], sg['horizontal'], sg['vertical']])
        self.gnss_own = GaussMarkov(rng, 1.0, g['tau'], 3)
        self.gnss_common = gnss_common
        self.common = g['common_fraction']
        self.sigma_angle_fixed = math.sqrt(sum((e[k]['sigma_deg'] * DEG) ** 2
                                               for k in ('heading', 'gimbal', 'boresight')))
        self.sigma_time = e['sync']['sigma_ms'] * 1e-3
        self.aim = None
        self.bore = None
        self.t_bore = None

    def gnss_error(self, t):
        c = self.common
        unit = math.sqrt(c) * self.gnss_common.sample(t) + math.sqrt(1 - c) * self.gnss_own.sample(t)
        return unit * self.gnss_sigma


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
        self.cfg = cfg
        c = cfg['camera']
        self.rate = c['rate']
        self.size = c['target_size']
        self.half_px = (c['pixels'][0] / 2, c['pixels'][1] / 2)
        self.modes = c['modes']
        self.zoom_range = c['zoom_range']
        self.px50, self.px_width = c['p_detect']['px50'], c['p_detect']['width']
        self.kappa = c['centroid_kappa']
        self.size_sigma = c['size_sigma_px']
        self.tau = c['pointing_tau']
        self.mount = np.array([0.0, 0.0, c['mount_height']])
        self.link = cfg['link']
        self.untasked_after = c['untasked_after']

        self.rng = np.random.default_rng(cfg['seed'])
        gnss_common = GaussMarkov(self.rng, 1.0, cfg['gnss']['tau'], 3)
        self.cams = [Camera(i, cfg, self.rng, gnss_common) for i in range(self.n)]
        self.names = [f'{model}_{i}' for i in range(self.n)]
        self.poses = GazeboPoses(world, self.names)
        self.target = History()
        self.create_subscription(Odometry, '/drd/target/truth', target_callback(self.target), 10)
        self.pubs = []
        for i in range(self.n):
            self.pubs.append(self.create_publisher(Bearing, f'/drd/drone{i}/bearing', 10))
            self.create_subscription(PointStamped, f'/drd/drone{i}/aim',
                                     lambda m, cam=self.cams[i]: setattr(cam, 'aim', m), 10)
        self.master = 0
        self.failed = set()
        self.create_subscription(TargetEstimate, '/drd/fusion/estimate',
                                 lambda m: setattr(self, 'master', m.host), 10)
        self.create_subscription(String, FAILED_TOPIC,
                                 lambda m: setattr(self, 'failed', failed_set(m)), latched())
        self.queue = []   # (delivery time, seq, drone, msg): the slaves' link
        self.seq = 0
        self.next = 0     # drone whose frame is next
        self.create_timer(1.0 / (self.rate * self.n), self.frame_tick)
        self.create_timer(0.005, self.deliver)
        g = cfg['gnss']
        self.get_logger().info(f'{self.n} cameras at {self.rate} Hz, GNSS {g["mode"]} '
                               f'(common fraction {g["common_fraction"]}), seed {cfg["seed"]}')

    def frame_tick(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        if now == 0:
            return
        i = self.next
        self.next = (i + 1) % self.n
        if i in self.failed:
            return
        msg = self.observe(self.cams[i], self.names[i], now)
        if msg is None:
            return
        if i == self.master:
            self.pubs[i].publish(msg)
            return
        if self.rng.random() < self.link['drop']:
            return
        delay = max(0.0, self.link['latency_ms'] + self.link['jitter_ms'] * self.rng.normal()) * 1e-3
        heapq.heappush(self.queue, (now + delay, self.seq, i, msg))
        self.seq += 1

    def deliver(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        while self.queue and self.queue[0][0] <= now:
            _, _, i, msg = heapq.heappop(self.queue)
            if i not in self.failed:
                self.pubs[i].publish(msg)

    def boresight(self, cam, pos, t):
        """Camera pointing: lags towards the aim point."""
        a = cam.aim.point
        d = np.array([a.x, a.y, a.z]) - pos
        want = d / (np.linalg.norm(d) or 1.0)
        if cam.bore is None or cam.t_bore is None:
            cam.bore = want
        else:
            k = 1.0 - math.exp(-max(0.0, t - cam.t_bore) / self.tau)
            b = cam.bore + k * (want - cam.bore)
            cam.bore = b / (np.linalg.norm(b) or 1.0)
        cam.t_bore = t
        return cam.bore

    def observe(self, cam, name, t):
        hist = self.poses.hist[name]
        if hist.latest_time() is None or self.target.latest_time() is None:
            return None
        if cam.aim is None or t - Time.from_msg(cam.aim.header.stamp).nanoseconds * 1e-9 > self.untasked_after:
            cam.bore = None   # not tasked; re-acquires from the aim point when tasked again
            return None
        pos_t, _ = hist.at(t)
        pos_t = pos_t + self.mount
        f = self.boresight(cam, pos_t, t)

        far = np.linalg.norm(
            np.array([cam.aim.point.x, cam.aim.point.y, cam.aim.point.z]) - pos_t) > self.zoom_range
        ifov = self.modes['mid' if far else 'wide']['ifov']

        dt = float(cam.sync.sample(t)[0])   # true exposure time = stamp + dt
        pos_e, _ = hist.at(t + dt)
        tgt, _ = self.target.at(t + dt)
        d = tgt - (pos_e + self.mount)
        r = float(np.linalg.norm(d))
        u = d / r

        right = np.cross(f, UP)
        right = right / (np.linalg.norm(right) or 1.0)
        up = np.cross(right, f)
        xf, xr, xu = u @ f, u @ right, u @ up
        if xf <= 0:
            return None
        ah, av = math.atan2(xr, xf), math.atan2(xu, xf)
        if abs(ah) > self.half_px[0] * ifov or abs(av) > self.half_px[1] * ifov:
            return None
        size_px = self.size / (r * ifov)
        p_det = 1.0 / (1.0 + math.exp(-(size_px - self.px50) / self.px_width))
        if self.rng.random() > p_det:
            return None

        # errors: heading about the vertical, the rest as small deflections in the image plane
        h = float(cam.heading.sample(t)[0])
        ch, sh = math.cos(h), math.sin(h)
        u = np.array([ch * u[0] - sh * u[1], sh * u[0] + ch * u[1], u[2]])
        sigma_c = self.kappa * self.size / r
        dev = cam.gimbal.sample(t) + cam.boresight.sample(t) + self.rng.normal(0.0, sigma_c, 2)
        u = u + dev[0] * right + dev[1] * up
        u = u / np.linalg.norm(u)
        origin = pos_t + cam.gnss_error(t)

        m = Bearing()
        m.header.stamp = Time(seconds=t).to_msg()
        m.header.frame_id = self.frame
        m.observer = cam.idx
        m.origin.x, m.origin.y, m.origin.z = map(float, origin)
        m.direction.x, m.direction.y, m.direction.z = map(float, u)
        m.sigma_angle = math.sqrt(cam.sigma_angle_fixed ** 2 + (self.kappa * size_px * ifov) ** 2)
        m.sigma_origin_h, m.sigma_origin_v = float(cam.gnss_sigma[0]), float(cam.gnss_sigma[2])
        m.sigma_time = cam.sigma_time
        m.size_px = max(1.0, size_px + self.rng.normal(0.0, self.size_sigma))
        m.ifov = ifov
        m.u, m.v = ah / ifov, av / ifov
        return m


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
