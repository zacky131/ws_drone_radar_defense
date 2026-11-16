"""Ground truth for the sensor emulators: the target (ROS) and the drones (Gazebo)."""

import bisect
import threading
from collections import deque

import numpy as np
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node as GzNode


def quat_rotate(q, v):
    """Rotate vector v by quaternion q = (w, x, y, z)."""
    w, x, y, z = q
    u = np.array([x, y, z])
    t = 2.0 * np.cross(u, v)
    return v + w * t + np.cross(u, t)


class History:
    """Time-stamped positions; position at any time by linear inter/extrapolation."""

    def __init__(self, maxlen=200):
        self.t = deque(maxlen=maxlen)
        self.p = deque(maxlen=maxlen)
        self.v = deque(maxlen=maxlen)   # optional known velocity (else from differences)
        self.lock = threading.Lock()

    def add(self, t, p, v=None):
        with self.lock:
            if self.t and t <= self.t[-1]:
                return
            self.t.append(t)
            self.p.append(np.asarray(p, float))
            self.v.append(None if v is None else np.asarray(v, float))

    def latest_time(self):
        return self.t[-1] if self.t else None

    def at(self, t):
        with self.lock:
            n = len(self.t)
            if n == 0:
                return None, None
            ts = list(self.t)
            i = bisect.bisect_right(ts, t)
            if 0 < i < n:   # interpolate
                t0, t1 = ts[i - 1], ts[i]
                f = (t - t0) / (t1 - t0)
                v = (self.p[i] - self.p[i - 1]) / (t1 - t0)
                return self.p[i - 1] + f * (self.p[i] - self.p[i - 1]), v
            k = n - 1 if i == n else 0   # extrapolate from the nearest end
            v = self.v[k]
            if v is None:
                v = (self.p[-1] - self.p[-2]) / (ts[-1] - ts[-2]) if n >= 2 and k else np.zeros(3)
            return self.p[k] + (t - ts[k]) * v, v


class GazeboPoses:
    """Model positions (world = map ENU) from /world/<w>/dynamic_pose/info."""

    def __init__(self, world, names):
        self.hist = {name: History() for name in names}
        self.yaw = {name: 0.0 for name in names}
        self.gz = GzNode()
        self.gz.subscribe(Pose_V, f'/world/{world}/dynamic_pose/info', self._on_poses)

    def _on_poses(self, msg):
        t = msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9
        for p in msg.pose:
            h = self.hist.get(p.name)
            if h is not None:
                h.add(t, (p.position.x, p.position.y, p.position.z))
                o = p.orientation
                self.yaw[p.name] = np.arctan2(2 * (o.w * o.z + o.x * o.y), 1 - 2 * (o.y * o.y + o.z * o.z))
