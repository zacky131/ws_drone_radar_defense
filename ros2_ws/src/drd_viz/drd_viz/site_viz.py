"""Draw the static demo site in RViz2 from site.yaml: asset, radar and its range rings, docks,
the dock ring, roads, trees, a north arrow and (radar-free, `patrol`) the master's patrol arc.
Published latched on /drd/site.

RViz2 (Jazzy) drops spaces in text markers and renders a no-break space far too wide, so labels
use line breaks and '=' instead of spaces."""

import math

import rclpy
from geometry_msgs.msg import Point
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from visualization_msgs.msg import Marker, MarkerArray

from drd_world import site as site_mod

GREY = (0.75, 0.74, 0.70, 0.9)
STEEL = (0.55, 0.57, 0.60, 1.0)
FENCE = (1.0, 0.85, 0.2, 1.0)
RADAR = (1.0, 0.3, 0.3, 1.0)
DOCK = (0.3, 0.9, 0.4, 1.0)
WHITE = (1.0, 1.0, 1.0, 1.0)
ROAD = (0.15, 0.15, 0.16, 1.0)
TREE = (0.2, 0.45, 0.2, 0.8)


class SiteViz(Node):
    def __init__(self):
        super().__init__('site_viz')
        path = self.declare_parameter('site', '').value or None
        self.frame = self.declare_parameter('map_frame', 'map').value
        self.patrol = self.declare_parameter('patrol', False).value
        self.site = site_mod.load(path)
        self.scale = self.site.get('marker_scale', 1.0)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub = self.create_publisher(MarkerArray, '/drd/site', qos)
        self.markers = self.build()
        self.publish()
        self.create_timer(5.0, self.publish)  # RViz "Reset" clears markers; republish

    def publish(self):
        stamp = self.get_clock().now().to_msg()
        for m in self.markers.markers:
            m.header.stamp = stamp
        self.pub.publish(self.markers)

    def marker(self, ns, mtype, color, pose=(0.0, 0.0, 0.0), scale=(1.0, 1.0, 1.0), yaw=0.0):
        m = Marker()
        m.header.frame_id = self.frame
        m.ns, m.type, m.action = ns, mtype, Marker.ADD
        m.id = sum(1 for k in self.markers_out if k.ns == ns)
        m.pose.position.x, m.pose.position.y, m.pose.position.z = map(float, pose)
        m.pose.orientation.z, m.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        m.scale.x, m.scale.y, m.scale.z = map(float, scale)
        m.color.r, m.color.g, m.color.b, m.color.a = color
        self.markers_out.append(m)
        return m

    def text(self, ns, text, pose, size, color=WHITE):
        m = self.marker(ns, Marker.TEXT_VIEW_FACING, color, pose, (0, 0, size))
        m.text = text

    def circle(self, ns, center, radius, color, width, dashed=False, z=0.3):
        segs = max(64, int(radius / 10)) // 2 * 2
        pts = [Point(x=center[0] + radius * math.cos(2 * math.pi * k / segs),
                     y=center[1] + radius * math.sin(2 * math.pi * k / segs), z=z)
               for k in range(segs + 1)]
        # LINE_LIST draws every other segment of the polygon: a dashed ring
        m = self.marker(ns, Marker.LINE_LIST if dashed else Marker.LINE_STRIP, color,
                        scale=(width, 0, 0))
        m.points = pts[:segs] if dashed else pts

    def build(self):
        s, k = self.site, self.scale
        self.markers_out = []

        a = s['asset']
        self.marker('asset', Marker.CUBE, (0.5, 0.5, 0.5, 0.5), (0, 0, 0.05), (*a['pad'], 0.1))
        fx, fy, fh = a['fence']
        m = self.marker('asset', Marker.LINE_STRIP, FENCE, scale=(0.4, 0, 0))
        m.points = [Point(x=x * fx / 2, y=y * fy / 2, z=fh) for x, y in
                    ((1, 1), (-1, 1), (-1, -1), (1, -1), (1, 1))]
        for x, y, sx, sy, h in a['buildings']:
            self.marker('asset', Marker.CUBE, GREY, (x, y, h / 2), (sx, sy, h))
        for x, y, r, h in a['tanks']:
            self.marker('asset', Marker.CYLINDER, GREY, (x, y, h / 2), (2 * r, 2 * r, h))
        x, y, h = a['mast']
        self.marker('asset', Marker.CYLINDER, STEEL, (x, y, h / 2), (0.8, 0.8, h))
        self.text('labels', a['label'].replace(' ', '\n'), (0, 0, 22 + 8 * k), 4 * k, FENCE)
        self.circle('dock_ring', (0, 0), s['dock_ring'], (0.3, 0.9, 0.4, 0.6), 0.25 * k, dashed=True)
        self.text('labels', f'd={s["dock_ring"]}m', (0, s['dock_ring'] + 8 * k, 2), 2.5 * k,
                  (0.3, 0.9, 0.4, 0.9))

        r = s['radar']
        rx, ry = r['position']
        h = r['mast_height']
        self.marker('radar', Marker.CYLINDER, RADAR, (rx, ry, h / 2), (0.7, 0.7, h))
        self.marker('radar', Marker.CUBE, RADAR, (rx, ry, h + 0.8), (0.3, 4.0, 1.4))
        self.text('labels', r['label'], (rx, ry, h + 6 * k), 3 * k, RADAR)
        for ring in r['rings']:
            self.circle('radar_rings', (rx, ry), ring, (1.0, 0.3, 0.3, 0.7), 0.6 * k)
            self.text('labels', f'radar={ring / 1000:g}km', (rx, ry + ring + 12 * k, 2), 6 * k, RADAR)

        for i, d in enumerate(s['docks']):
            x, y, yaw = site_mod.dock_pose(s, i)
            self.marker('docks', Marker.CUBE, DOCK, (x, y, 0.05), (5, 5, 0.1), yaw)
            # on the ground just south of the pad, clear of the drone label above it
            self.text('labels', d['name'], (x, y - 3 * k, 0.5), 2.5 * k, DOCK)

        for x0, y0, x1, y1, w in s.get('roads', []):
            m = self.marker('roads', Marker.LINE_LIST, ROAD, scale=(w, 0, 0))
            m.points = [Point(x=float(x0), y=float(y0), z=0.02), Point(x=float(x1), y=float(y1), z=0.02)]

        m = self.marker('trees', Marker.SPHERE_LIST, TREE, scale=(5, 5, 5))
        m.points = [Point(x=x, y=y, z=t + c * 0.8) for x, y, t, c in site_mod.trees(s)]

        if self.patrol:
            pts = site_mod.patrol_arc(s)
            m = self.marker('patrol', Marker.LINE_STRIP, (1.0, 0.75, 0.1, 0.8), scale=(0.3 * k, 0, 0))
            m.points = [Point(x=x, y=y, z=z) for x, y, z in pts]
            x, y, z = pts[len(pts) // 2]
            self.text('labels', 'master=patrol', (x, y, z + 6 * k), 3 * k, (1.0, 0.75, 0.1, 1.0))

        n = self.marker('north', Marker.ARROW, WHITE, scale=(2 * k, 4 * k, 6 * k))
        n.points = [Point(x=0.0, y=s['dock_ring'] + 40.0 * k, z=1.0),
                    Point(x=0.0, y=s['dock_ring'] + 70.0 * k, z=1.0)]
        self.text('labels', 'N', (0, s['dock_ring'] + 80 * k, 1), 6 * k)

        out = MarkerArray()
        out.markers = self.markers_out
        return out


def main():
    rclpy.init()
    node = SiteViz()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
