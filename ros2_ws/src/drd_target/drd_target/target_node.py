"""Hostile target: flies a scripted trajectory in Gazebo and publishes its ground truth.

Kinematic, not PX4: an x500 cannot fly a 0.35 m FPV's 45 m/s profile. Each step this node
evaluates the trajectory at the current (sim) time, teleports the Gazebo model there through
gz-transport (/world/<w>/set_pose), and publishes

    /drd/target/truth   nav_msgs/Odometry, frame map, child target/base_link (twist in child frame)
    TF                  map -> target/base_link
    /drd/target         MarkerArray: true-size body, halo, label, trail, velocity, planned path

Spawns the model itself, so it works in any world. Run with use_sim_time:=true; truth stamps are
Gazebo sim time, the same clock PX4 SITL runs on.
"""

import math
import os
from collections import deque

import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Point, TransformStamped
from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.empty_pb2 import Empty
from gz.msgs10.entity_factory_pb2 import EntityFactory
from gz.msgs10.pose_pb2 import Pose
from gz.msgs10.scene_pb2 import Scene
from gz.transport13 import Node as GzNode
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import SetParametersResult
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_srvs.srv import Trigger
from tf2_ros import TransformBroadcaster
from visualization_msgs.msg import Marker, MarkerArray

from drd_target import model, trajectory

COLOR = (1.0, 0.15, 0.15)
TRAIL_LEN = 3000
TRAIL_STEP = 1.0  # m between trail points


def rotate_inv(q, v):
    """v expressed in the frame rotated by q = (w, x, y, z): R(q)^T v."""
    w, x, y, z = q
    x, y, z = -x, -y, -z
    tx, ty, tz = 2 * (y * v[2] - z * v[1]), 2 * (z * v[0] - x * v[2]), 2 * (x * v[1] - y * v[0])
    return (v[0] + w * tx + y * tz - z * ty,
            v[1] + w * ty + z * tx - x * tz,
            v[2] + w * tz + x * ty - y * tx)


class Target(Node):
    def __init__(self):
        super().__init__('target')
        self.name = self.declare_parameter('trajectory', 'straight').value
        self.file = self.declare_parameter('trajectories', '').value or os.path.join(
            get_package_share_directory('drd_target'), 'config', 'trajectories.yaml')
        self.world = self.declare_parameter('world', 'drd_site').value
        self.model = self.declare_parameter('model_name', 'target').value
        self.frame = self.declare_parameter('map_frame', 'map').value
        self.delay = self.declare_parameter('start_delay', 0.0).value
        self.k = self.declare_parameter('marker_scale', 1.0).value
        rate = self.declare_parameter('rate', 50.0).value

        self.gz = GzNode()
        self.spawned = False
        self.load()
        self.t0 = None   # sim time of trajectory start, set once the clock runs
        self.state = None

        self.child = f'{self.model}/base_link'
        self.pub = self.create_publisher(Odometry, '/drd/target/truth', 10)
        self.mpub = self.create_publisher(MarkerArray, '/drd/target', 10)
        self.tf = TransformBroadcaster(self)
        self.create_service(Trigger, '/drd/target/restart', self.on_restart)
        self.add_on_set_parameters_callback(self.on_params)
        self.create_timer(1.0, self.spawn)
        self.create_timer(1.0 / rate, self.step)
        self.create_timer(0.1, self.publish_markers)

    # -- trajectory --------------------------------------------------------------------------

    def load(self):
        specs = trajectory.load(self.file)
        if self.name not in specs:
            raise ValueError(f'trajectory "{self.name}" not in {self.file} ({", ".join(specs)})')
        self.traj = trajectory.make(specs[self.name])
        self.yaw = getattr(self.traj, 'yaw', None)
        if self.yaw is None:
            _, v, _ = self.traj.state(0.0)
            self.yaw = math.atan2(v[1], v[0])
        self.preview = self.traj.preview()
        self.trail = deque(maxlen=TRAIL_LEN)
        self.t0 = None
        d = self.traj.duration
        self.get_logger().info(f'trajectory "{self.name}"'
                               + ('' if math.isinf(d) else f', {d:.0f} s')
                               + f': {specs[self.name].get("description", "")}')

    def restart(self):
        self.load()
        if self.spawned:
            self.set_pose(*self.pose(0.0)[:2])

    def on_restart(self, _req, res):
        try:
            self.restart()
            res.success, res.message = True, f'restarted "{self.name}"'
        except Exception as e:  # bad yaml: keep flying the old trajectory
            res.success, res.message = False, str(e)
        return res

    def on_params(self, params):
        for p in params:
            if p.name == 'trajectory' and p.value != self.name:
                old, self.name = self.name, p.value
                try:
                    self.restart()
                except Exception as e:
                    self.name = old
                    return SetParametersResult(successful=False, reason=str(e))
        return SetParametersResult(successful=True)

    def pose(self, t):
        p, v, a = self.traj.state(t)
        q, self.yaw = trajectory.attitude(v, a, self.yaw)
        return p, q, v

    # -- Gazebo ------------------------------------------------------------------------------

    def spawn(self):
        if self.spawned:
            return
        ok, scene = self.gz.request(f'/world/{self.world}/scene/info', Empty(), Empty, Scene, 1000)
        if not ok:
            return  # Gazebo not up yet
        if not any(m.name == self.model for m in scene.model):
            req = EntityFactory()
            req.sdf = model.sdf(self.model)
            req.name = self.model
            p, q, _ = self.pose(0.0)
            req.pose.position.x, req.pose.position.y, req.pose.position.z = p
            req.pose.orientation.w, req.pose.orientation.x = q[0], q[1]
            req.pose.orientation.y, req.pose.orientation.z = q[2], q[3]
            ok, rep = self.gz.request(f'/world/{self.world}/create', req, EntityFactory, Boolean, 2000)
            if not (ok and rep.data):
                self.get_logger().warn('spawn request failed, retrying')
                return
        self.spawned = True
        self.get_logger().info(f'"{self.model}" in Gazebo world "{self.world}"')

    def set_pose(self, p, q):
        msg = Pose()
        msg.name = self.model
        msg.position.x, msg.position.y, msg.position.z = p
        msg.orientation.w, msg.orientation.x, msg.orientation.y, msg.orientation.z = q
        self.gz.request(f'/world/{self.world}/set_pose', msg, Pose, Boolean, 100)

    # -- main loop ---------------------------------------------------------------------------

    def step(self):
        now = self.get_clock().now()
        if now.nanoseconds == 0:
            return  # no /clock yet
        if self.t0 is None:
            self.t0 = now.nanoseconds * 1e-9 + self.delay
        t = now.nanoseconds * 1e-9 - self.t0  # negative during start_delay (see Path.arc)
        p, q, v = self.pose(t)
        self.state = (t, p, q, v)
        if self.spawned:
            self.set_pose(p, q)
        if not self.trail or math.dist(p, self.trail[-1]) > TRAIL_STEP:
            self.trail.append(p)

        stamp = now.to_msg()
        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = self.frame
        odom.child_frame_id = self.child
        odom.pose.pose.position.x, odom.pose.pose.position.y, odom.pose.pose.position.z = p
        o = odom.pose.pose.orientation
        o.w, o.x, o.y, o.z = q
        lin = odom.twist.twist.linear
        lin.x, lin.y, lin.z = rotate_inv(q, v)
        self.pub.publish(odom)

        tf = TransformStamped()
        tf.header = odom.header
        tf.child_frame_id = self.child
        tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z = p
        tf.transform.rotation = odom.pose.pose.orientation
        self.tf.sendTransform(tf)

    def publish_markers(self):
        if self.state is None:
            return
        t, p, q, v = self.state
        k = self.k
        out = MarkerArray()

        def marker(mid, mtype, color, alpha, frame=self.frame):
            m = Marker()
            m.header.stamp = self.get_clock().now().to_msg()
            m.header.frame_id = frame
            m.ns, m.id, m.type, m.action = 'target', mid, mtype, Marker.ADD
            m.pose.orientation.w = 1.0
            m.color.r, m.color.g, m.color.b, m.color.a = (*color, alpha)
            out.markers.append(m)
            return m

        # true size, so a close-up shows how small it really is
        m = marker(0, Marker.CYLINDER, (0.1, 0.1, 0.1), 1.0, self.child)
        m.scale.x, m.scale.y, m.scale.z = model.SPAN, model.SPAN, 0.04

        # larger and bolder than the drones' markers: the target is what the audience must find
        m = marker(1, Marker.SPHERE, COLOR, 0.5)
        m.pose.position.x, m.pose.position.y, m.pose.position.z = p
        m.scale.x = m.scale.y = m.scale.z = 3.0 * k

        speed = math.sqrt(sum(c * c for c in v))
        m = marker(2, Marker.TEXT_VIEW_FACING, COLOR, 1.0)
        m.pose.position.x, m.pose.position.y, m.pose.position.z = p[0], p[1], p[2] + 6.0 * k
        m.scale.z = 2.5 * k
        # no spaces: RViz2 drops them in text markers
        m.text = f'HOSTILE={self.name}\nv={speed:.0f}m/s|t={t:.0f}s\nalt={p[2]:.0f}m'

        if len(self.trail) >= 2:
            m = marker(3, Marker.LINE_STRIP, COLOR, 0.9)
            m.scale.x = 0.2 * k
            m.points = [Point(x=c[0], y=c[1], z=c[2]) for c in self.trail]

        m = marker(4, Marker.LINE_LIST, (0.8, 0.8, 0.8), 0.6)
        m.scale.x = 0.03 * k
        m.points = [Point(x=p[0], y=p[1], z=p[2]), Point(x=p[0], y=p[1], z=0.0)]

        if speed > 0.5:  # where it will be in 1 s
            m = marker(5, Marker.ARROW, COLOR, 0.9)
            m.scale.x, m.scale.y, m.scale.z = 0.3 * k, 0.8 * k, 1.2 * k
            m.points = [Point(x=p[0], y=p[1], z=p[2]),
                        Point(x=p[0] + v[0], y=p[1] + v[1], z=p[2] + v[2])]
        else:
            marker(5, Marker.ARROW, COLOR, 0.0).action = Marker.DELETE

        if self.preview:
            m = marker(6, Marker.LINE_LIST, COLOR, 0.5)
            m.scale.x = 0.12 * k
            pts = self.preview[:len(self.preview) // 2 * 2]  # dashed: every other segment
            m.points = [Point(x=c[0], y=c[1], z=c[2]) for c in pts]
        else:
            marker(6, Marker.LINE_LIST, COLOR, 0.0).action = Marker.DELETE
        self.mpub.publish(out)


def main():
    rclpy.init()
    node = Target()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
