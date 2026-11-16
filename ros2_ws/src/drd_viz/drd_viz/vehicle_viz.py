"""Show every PX4 vehicle in RViz2: TF, airframe mesh, role halo, label, trail, ground stalk.

Poses come from each vehicle's own PX4 estimate (vehicle_local_position + vehicle_attitude),
placed in one shared ENU frame "map" anchored at a geodetic origin (see frames.py).

Roles follow the fusion: the master is the drone whose fusion publishes the estimate
(TargetEstimate.host), failed drones (/drd/failed) are grey.

Topics are looked up at runtime, because PX4 instances start after this node and versioned
messages carry a suffix (e.g. vehicle_status_v1). Instance 0 is /fmu/..., instance i is /px4_i/fmu/...
"""

import math
import re
from collections import deque

import rclpy
from drd_msgs.msg import TargetEstimate
from geometry_msgs.msg import Point, TransformStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rosidl_runtime_py.utilities import get_message
from std_msgs.msg import String
from tf2_ros import TransformBroadcaster
from visualization_msgs.msg import Marker, MarkerArray

from drd_world.frames import geodetic_to_enu, ned_to_enu, q_ned_frd_to_enu_flu
from drd_world.roles import FAILED_TOPIC, failed_set, latched

TOPICS = ('vehicle_local_position', 'vehicle_attitude', 'vehicle_status')
ROLE_COLORS = {
    'master': (1.0, 0.75, 0.1),
    'slave': (0.2, 0.6, 1.0),
    'failed': (0.5, 0.5, 0.5),
}
TRAIL_LEN = 1500
TRAIL_STEP = 0.3  # m between trail points


class Vehicle:
    def __init__(self, idx, role):
        self.idx = idx
        self.role = role
        self.prefix = '' if idx == 0 else f'/px4_{idx}'
        self.frame = f'drone{idx}/base_link'
        self.subs = {}
        self.lpos = None
        self.att = None
        self.status = None
        self.trail = deque(maxlen=TRAIL_LEN)

    def position_enu(self, origin):
        p = self.lpos
        if p is None or not (p.xy_valid and p.z_valid and p.xy_global and p.z_global):
            return None
        ox, oy, oz = geodetic_to_enu(p.ref_lat, p.ref_lon, p.ref_alt, *origin)
        e, n, u = ned_to_enu(p.x, p.y, p.z)
        return (ox + e, oy + n, oz + u)


class VehicleViz(Node):
    def __init__(self):
        super().__init__('vehicle_viz')
        n = self.declare_parameter('n', 3).value
        self.origin = (
            self.declare_parameter('origin_lat', 47.397971057728974).value,
            self.declare_parameter('origin_lon', 8.546163739800146).value,
            self.declare_parameter('origin_alt', 0.0).value,
        )
        self.map_frame = self.declare_parameter('map_frame', 'map').value
        self.mesh = self.declare_parameter('mesh', '').value
        # halo/label/trail size factor; the mesh stays true to scale
        self.k = self.declare_parameter('marker_scale', 1.0).value

        self.vehicles = [Vehicle(i, 'master' if i == 0 else 'slave') for i in range(n)]
        self.nav_names = {}
        self.master, self.failed = 0, set()
        self.create_subscription(TargetEstimate, '/drd/fusion/estimate', self.on_estimate, 10)
        self.create_subscription(String, FAILED_TOPIC, self.on_failed, latched())
        self.tf = TransformBroadcaster(self)
        self.pub = self.create_publisher(MarkerArray, '/drd/vehicles', 10)
        self.create_timer(1.0, self.discover)
        self.create_timer(1.0 / 30.0, self.publish_tf)
        self.create_timer(0.1, self.publish_markers)
        self.get_logger().info(f'visualizing {n} vehicles in frame "{self.map_frame}"')

    def discover(self):
        available = self.get_topic_names_and_types()
        for v in self.vehicles:
            for base in TOPICS:
                if base in v.subs:
                    continue
                pattern = re.compile(rf'^{re.escape(v.prefix)}/fmu/out/{base}(_v(\d+))?$')
                found = [(int(m.group(2) or 0), name, types[0])
                         for name, types in available if (m := pattern.match(name))]
                if not found:
                    continue
                _, name, type_name = max(found)
                msg_type = get_message(type_name)
                if base == 'vehicle_status' and not self.nav_names:
                    self.nav_names = {getattr(msg_type, a): a[len('NAVIGATION_STATE_'):]
                                      for a in dir(msg_type) if a.startswith('NAVIGATION_STATE_')}
                v.subs[base] = self.create_subscription(
                    msg_type, name, lambda msg, v=v, base=base: self.on_msg(v, base, msg),
                    qos_profile_sensor_data)
                self.get_logger().info(f'drone{v.idx}: subscribed {name}')

    def on_estimate(self, m):
        self.master = m.host
        self.update_roles()

    def on_failed(self, m):
        self.failed = failed_set(m)
        self.update_roles()

    def update_roles(self):
        for v in self.vehicles:
            v.role = 'failed' if v.idx in self.failed else 'master' if v.idx == self.master else 'slave'

    def on_msg(self, v, base, msg):
        if base == 'vehicle_local_position':
            v.lpos = msg
            p = v.position_enu(self.origin)
            if p is not None and (not v.trail or math.dist(p, v.trail[-1]) > TRAIL_STEP):
                v.trail.append(p)
        elif base == 'vehicle_attitude':
            v.att = msg
        else:
            v.status = msg

    def publish_tf(self):
        stamp = self.get_clock().now().to_msg()
        tfs = []
        for v in self.vehicles:
            p = v.position_enu(self.origin)
            if p is None or v.att is None:
                continue
            w, x, y, z = q_ned_frd_to_enu_flu(v.att.q)
            t = TransformStamped()
            t.header.stamp = stamp
            t.header.frame_id = self.map_frame
            t.child_frame_id = v.frame
            t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = p
            t.transform.rotation.w, t.transform.rotation.x = w, x
            t.transform.rotation.y, t.transform.rotation.z = y, z
            tfs.append(t)
        if tfs:
            self.tf.sendTransform(tfs)

    def publish_markers(self):
        stamp = self.get_clock().now().to_msg()
        out = MarkerArray()
        for v in self.vehicles:
            p = v.position_enu(self.origin)
            if p is None:
                continue
            color = ROLE_COLORS[v.role]
            ns = f'drone{v.idx}'

            def marker(mid, mtype, frame=self.map_frame):
                m = Marker()
                m.header.stamp = stamp
                m.header.frame_id = frame
                m.ns, m.id, m.type, m.action = ns, mid, mtype, Marker.ADD
                m.pose.orientation.w = 1.0
                return m

            if self.mesh and v.att is not None:
                m = marker(0, Marker.MESH_RESOURCE, v.frame)
                m.mesh_resource = self.mesh
                m.mesh_use_embedded_materials = True
                # base_link_visual in x500_base/model.sdf: z +0.025, yaw pi
                m.pose.position.z = 0.025
                m.pose.orientation.w, m.pose.orientation.z = 0.0, 1.0
                m.scale.x = m.scale.y = m.scale.z = 1.0
                out.markers.append(m)

            # translucent halo so drones stay visible when zoomed out
            m = marker(1, Marker.SPHERE)
            m.pose.position.x, m.pose.position.y, m.pose.position.z = p
            m.scale.x = m.scale.y = m.scale.z = 1.6 * self.k
            m.color.r, m.color.g, m.color.b, m.color.a = (*color, 0.35)
            out.markers.append(m)

            # no spaces: RViz2 drops them in text markers
            m = marker(2, Marker.TEXT_VIEW_FACING)
            m.pose.position.x, m.pose.position.y, m.pose.position.z = p[0], p[1], p[2] + 4.0 * self.k
            m.scale.z = 2.0 * self.k
            m.color.r, m.color.g, m.color.b, m.color.a = (*color, 1.0)
            m.text = f'{v.role}=drone{v.idx}\n{self.state_text(v)}\nalt={p[2]:.1f}m'
            out.markers.append(m)

            m = marker(3, Marker.LINE_STRIP)
            m.scale.x = 0.08 * self.k
            m.color.r, m.color.g, m.color.b, m.color.a = (*color, 0.9)
            m.points = [Point(x=q[0], y=q[1], z=q[2]) for q in v.trail]
            if len(m.points) >= 2:
                out.markers.append(m)

            m = marker(4, Marker.LINE_LIST)
            m.scale.x = 0.03 * self.k
            m.color.r, m.color.g, m.color.b, m.color.a = (0.8, 0.8, 0.8, 0.6)
            m.points = [Point(x=p[0], y=p[1], z=p[2]), Point(x=p[0], y=p[1], z=0.0)]
            out.markers.append(m)
        if out.markers:
            self.pub.publish(out)

    def state_text(self, v):
        s = v.status
        if s is None:
            return 'no status'
        armed = 'ARMED' if s.arming_state == s.ARMING_STATE_ARMED else 'disarmed'
        return f'{armed}|{self.nav_names.get(s.nav_state, s.nav_state)}'


def main():
    rclpy.init()
    node = VehicleViz()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
