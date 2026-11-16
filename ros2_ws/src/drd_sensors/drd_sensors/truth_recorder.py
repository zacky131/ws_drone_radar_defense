"""Truth recorder: everything the sensor-replay Monte Carlo needs to re-run a flight offline.

Records (sim time) the drones' true poses (Gazebo, every `pose_period` s per drone), the target
truth, every drone's aim points, the master changes and failed drones, the mission JSON (events,
time budget), and the live outputs (delivered bearings, radar reports, estimates) for comparing
the replay with the live run. Written to `out`/record.npz + meta.json + mission.jsonl at shutdown
and every `checkpoint` s (10), so a killed run still leaves a usable recording.
"""

import json
import os
import threading

import numpy as np
import rclpy
from drd_msgs.msg import Bearing, RadarTrack, TargetEstimate
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node as GzNode
from geometry_msgs.msg import PointStamped
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from std_msgs.msg import String

from drd_sensors.model import load_config
from drd_sensors.truth import quat_rotate
from drd_world.roles import FAILED_TOPIC, MISSION_TOPIC, latched


def ts(stamp):
    return Time.from_msg(stamp).nanoseconds * 1e-9


class TruthRecorder(Node):
    def __init__(self):
        super().__init__('truth_recorder')
        self.n = self.declare_parameter('n', 3).value
        world = self.declare_parameter('world', 'drd_site').value
        model = self.declare_parameter('model', 'drd_x500_gimbal').value
        self.out = self.declare_parameter('out', '').value
        self.pose_period = self.declare_parameter('pose_period', 0.02).value
        cfg = load_config(self.declare_parameter('config', '').value)
        gnss = self.declare_parameter('gnss', '').value
        if gnss:
            cfg['gnss']['mode'] = gnss
        seed = self.declare_parameter('seed', -1).value
        if seed >= 0:
            cfg['seed'] = seed
        self.meta = {'n': self.n, 'world': world, 'model': model, 'sensors': cfg,
                     'site': self.declare_parameter('site', '').value,
                     'launch': json.loads(self.declare_parameter('meta', '{}').value or '{}')}
        os.makedirs(self.out, exist_ok=True)
        self.lock = threading.Lock()
        self.names = {f'{model}_{i}': i for i in range(self.n)}
        self.last_pose = {}
        self.rows = {k: [] for k in ('pose', 'target', 'aim', 'bearing', 'radar', 'estimate', 'failed')}
        self.mission = []
        self.gz = GzNode()
        self.gz.subscribe(Pose_V, f'/world/{world}/dynamic_pose/info', self.on_poses)
        self.create_subscription(Odometry, '/drd/target/truth', self.on_target, 50)
        for i in range(self.n):
            self.create_subscription(PointStamped, f'/drd/drone{i}/aim', lambda m, i=i: self.on_aim(i, m), 20)
            self.create_subscription(Bearing, f'/drd/drone{i}/bearing', self.on_bearing, 100)
        self.create_subscription(RadarTrack, '/drd/radar/track', self.on_radar, 10)
        self.create_subscription(TargetEstimate, '/drd/fusion/estimate', self.on_estimate, 50)
        self.create_subscription(String, FAILED_TOPIC, self.on_failed, latched())
        self.create_subscription(String, MISSION_TOPIC, self.on_mission, 10)
        self.create_timer(self.declare_parameter('checkpoint', 10.0).value, self.save)
        self.get_logger().info(f'recording {self.n} drones to {self.out}')

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    # columns are documented in save()
    def on_poses(self, msg):
        t = msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9
        with self.lock:
            for p in msg.pose:
                i = self.names.get(p.name)
                if i is None or t - self.last_pose.get(i, -1e9) < self.pose_period - 1e-9:
                    continue
                self.last_pose[i] = t
                o = p.orientation
                self.rows['pose'].append((t, i, p.position.x, p.position.y, p.position.z, o.w, o.x, o.y, o.z))

    def on_target(self, m):
        p, o, v = m.pose.pose.position, m.pose.pose.orientation, m.twist.twist.linear
        vm = quat_rotate((o.w, o.x, o.y, o.z), np.array([v.x, v.y, v.z]))
        with self.lock:
            self.rows['target'].append((ts(m.header.stamp), p.x, p.y, p.z, *vm))

    def on_aim(self, i, m):
        with self.lock:
            self.rows['aim'].append((self.now(), i, ts(m.header.stamp), m.point.x, m.point.y, m.point.z))

    def on_bearing(self, m):
        with self.lock:
            self.rows['bearing'].append((self.now(), ts(m.header.stamp), m.observer, m.origin.x, m.origin.y, m.origin.z,
                                         m.direction.x, m.direction.y, m.direction.z, m.sigma_angle, m.sigma_origin_h,
                                         m.sigma_origin_v, m.sigma_time, m.size_px, m.ifov, m.u, m.v,
                                         m.sigma_angle_v, m.sigma_centroid))

    def on_radar(self, m):
        with self.lock:
            self.rows['radar'].append((self.now(), ts(m.header.stamp), m.track_id, m.position.x, m.position.y,
                                       m.position.z, m.velocity.x, m.velocity.y, m.velocity.z, *m.covariance, m.r95))

    def on_estimate(self, m):
        fix = (m.fix_position.x, m.fix_position.y, m.fix_position.z) if m.fix_valid else (np.nan,) * 3
        fcov = tuple(m.fix_covariance) if m.fix_valid and len(m.fix_covariance) == 9 else (np.nan,) * 9
        with self.lock:
            self.rows['estimate'].append((ts(m.header.stamp), m.host, m.valid, m.position.x, m.position.y, m.position.z,
                                          m.velocity.x, m.velocity.y, m.velocity.z, *(tuple(m.covariance) or (np.nan,) * 9),
                                          m.fix_valid, ts(m.fix_stamp), *fix, *fcov, m.r50, m.r90, m.r95,
                                          m.r95_bearing, m.r95_bearing_radar, m.r95_radar, m.n_observers))

    def on_failed(self, m):
        with self.lock:
            self.rows['failed'].append((self.now(), m.data))

    def on_mission(self, m):
        with self.lock:
            self.mission.append((self.now(), m.data))

    def save(self):
        """record.npz columns:
        pose: t, drone, x, y, z, qw, qx, qy, qz            target: t, x, y, z, vx, vy, vz (world)
        aim: t_recv, drone, stamp, x, y, z                   failed: in meta.json (t, JSON list)
        bearing: t_recv, stamp, observer, ox, oy, oz, dx, dy, dz, sigma_angle, soh, sov, sigma_time, size_px, ifov, u, v,
                 sigma_angle_v, sigma_centroid (from 2026-11-16; older recordings stop at v)
        radar: t_recv, stamp, track_id, x, y, z, vx, vy, vz, cov(9), r95
        estimate: t, host, valid, x, y, z, vx, vy, vz, cov(9), fix_valid, fix_t, fx, fy, fz, fcov(9), r50, r90, r95,
                  r95_bearing, r95_bearing_radar, r95_radar, n_observers
        """
        with self.lock:
            arrays = {k: np.array(v, float) for k, v in self.rows.items() if k != 'failed'}
            meta = dict(self.meta, failed=list(self.rows['failed']), columns=self.save.__doc__)
            mission = list(self.mission)
        tmp = os.path.join(self.out, 'record.tmp.npz')
        np.savez_compressed(tmp, **arrays)
        os.replace(tmp, os.path.join(self.out, 'record.npz'))
        with open(os.path.join(self.out, 'meta.json'), 'w') as f:
            json.dump(meta, f, indent=1)
        with open(os.path.join(self.out, 'mission.jsonl'), 'w') as f:
            for t, d in mission:
                f.write(json.dumps({'t': t, 'mission': json.loads(d)}) + '\n')


def main():
    rclpy.init()
    node = TruthRecorder()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.save()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
