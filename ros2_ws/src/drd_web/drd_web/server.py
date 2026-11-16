"""Web console for the drone radar defense demo: run the scenarios and watch them in 3D.

    scripts/web.sh                                   # http://localhost:8080, opens the browser
    ros2 run drd_web web --host 0.0.0.0 --port 8080  # also reachable from other machines

Standard library only (http.server + Server-Sent Events), so a field laptop needs nothing beyond
ROS 2. Three.js is vendored in static/vendor.

HTTP API
  GET  /                 the console (static/)
  GET  /api/config       site, scenarios, trajectories, launch options
  GET  /api/stream       Server-Sent Events: the live state as JSON, 10 Hz
  GET  /api/log?n=300    tail of the current launch log
  POST /api/launch       {"scenario": "s1", "args": {"n": 3, ...}} -> scripts/run_sim.sh scenario:=s1 ...
  POST /api/stop         SIGINT to the launch, then scripts/stop_sim.sh for leftovers
  POST /api/command      {"name": "engage" | "rtb" | "fail_master" | "target_restart"}
  POST /api/target       {"trajectory": "fpv"}

The live state comes from topics that exist on the real drones too: vehicle poses from TF
(vehicle_viz, from each PX4's own estimate), bearings, aim points, fusion estimate, radar track,
/drd/mission and /drd/metrics. Ground truth (/drd/target/truth) only exists in simulation and
is shown when present.
"""

import argparse
import json
import math
import os
import re
import signal
import subprocess
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

import numpy as np
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from drd_msgs.msg import Bearing, RadarTrack, TargetEstimate
from geometry_msgs.msg import PointStamped
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
from rclpy.executors import ExternalShutdownException
from rclpy.signals import SignalHandlerOptions
from rclpy.node import Node
from rclpy.time import Time
from rosgraph_msgs.msg import Clock
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_msgs.msg import TFMessage

from drd_bringup import scenarios
from drd_world import site as site_mod
from drd_world.frames import enu_to_geodetic, look_angles
from drd_world.roles import FAILED_TOPIC, MISSION_TOPIC, failed_set, latched

DRD_WS = os.environ.get('DRD_WS', os.path.expanduser('~/ws_drone_radar_defense'))
MAX_DRONES = 8
CHI2_95_3DOF = 7.815
# same anchored patterns as scripts/run_sim.sh and the CLAUDE.md pitfalls
SIM_RUNNING = r'^\S*px4_sitl_default/bin/px4 |^gz sim |^MicroXRCEAgent udp4 -p 8888'
LAUNCH = r'^/usr/bin/python3 /opt/ros/jazzy/bin/ros2 launch drd_bringup'
ANSI = re.compile(r'\x1b\[[0-9;]*m')
COMMANDS = {'engage': '/drd/engage', 'rtb': '/drd/rtb', 'fail_master': '/drd/fail_master',
            'target_restart': '/drd/target/restart'}


def secs(stamp):
    return Time.from_msg(stamp).nanoseconds * 1e-9


def vec(v):
    return [round(float(v.x), 3), round(float(v.y), 3), round(float(v.z), 3)]


def finite(x, nd=3):
    return round(float(x), nd) if x is not None and math.isfinite(x) else None


def clean(x):
    """NaN/inf -> None, recursively (JSON has no NaN; /drd/metrics carries some)."""
    if isinstance(x, float):
        return x if math.isfinite(x) else None
    if isinstance(x, dict):
        return {k: clean(v) for k, v in x.items()}
    if isinstance(x, (list, tuple)):
        return [clean(v) for v in x]
    return x


def target_coords(e, drones, origin, now):
    """Where the target is, as an operator needs it: the latest fix (else the EKF track) in map
    ENU and geodetic coordinates, its speed and course, and as seen from the asset and from each
    defense drone (range, bearing from north, elevation, each with 1 sigma from the fix
    covariance; drone positions are the drones' own PX4 estimates)."""
    track_cov = np.array(e.covariance).reshape(3, 3)
    if e.fix_valid:
        p = (e.fix_position.x, e.fix_position.y, e.fix_position.z)
        cov = np.array(e.fix_covariance).reshape(3, 3)
        if not cov.any():   # older publisher without fix_covariance
            cov = track_cov
        src, age = e.source or 'fix', now - secs(e.fix_stamp)
    else:
        p, cov, src, age = (e.position.x, e.position.y, e.position.z), track_cov, 'track', 0.0
    lat, lon, alt = enu_to_geodetic(*p, *origin)
    v = e.velocity

    def seen_from(o):
        r, brg, el, sig = look_angles(p, o, cov)
        return {'range': finite(r, 1), 'bearing': finite(brg, 2), 'elevation': finite(el, 2),
                'sigma': [finite(x, 2) for x in sig] if sig else None}

    return {
        'source': src, 'age': finite(age, 2), 'r95': finite(e.r95, 2) if e.fix_valid else None,
        'enu': [round(float(c), 2) for c in p],
        'sigma_enu': [finite(math.sqrt(max(cov[k, k], 0.0)), 2) for k in range(3)],
        'geodetic': [round(lat, 7), round(lon, 7), round(alt, 1)],
        'speed': finite(math.sqrt(v.x * v.x + v.y * v.y + v.z * v.z), 2),
        'course': finite(math.degrees(math.atan2(v.x, v.y)) % 360.0, 1), 'climb': finite(v.z, 2),
        'asset': seen_from((0.0, 0.0, 0.0)),
        'drones': [{'id': d['id'], **seen_from(d['pos'])} for d in sorted(drones, key=lambda d: d['id'])],
    }


def ellipsoid(cov, chi2=CHI2_95_3DOF):
    """95 % ellipsoid of a 3x3 covariance: radii and the axes (columns, right-handed)."""
    w, v = np.linalg.eigh(np.asarray(cov, float).reshape(3, 3))
    if np.linalg.det(v) < 0:
        v[:, 0] = -v[:, 0]
    return {'radii': [round(math.sqrt(chi2 * max(x, 0.0)), 3) for x in w],
            'axes': [[round(float(c), 5) for c in v[:, k]] for k in range(3)]}


class RosState(Node):
    """Latest value of everything the console shows."""

    def __init__(self):
        super().__init__('web_console')
        self.lock = threading.Lock()
        self.clock = None            # (sim time, wall time when received)
        self.poses = {}              # frame -> (t, pos, quat xyzw)
        self.truth = None
        self.rays = {}
        self.aims = {}
        self.estimate = None
        self.radar = None
        self.metrics = None
        self.mission = None
        self.status = None
        self.failed = set()
        self.create_subscription(Clock, '/clock', self.on_clock, 10)
        self.create_subscription(TFMessage, '/tf', self.on_tf, 100)
        self.create_subscription(Odometry, '/drd/target/truth', self.keep('truth'), 10)
        for i in range(MAX_DRONES):
            self.create_subscription(Bearing, f'/drd/drone{i}/bearing',
                                     lambda m: self.put(self.rays, m.observer, m), 20)
            self.create_subscription(PointStamped, f'/drd/drone{i}/aim',
                                     lambda m, i=i: self.put(self.aims, i, m), 10)
        self.create_subscription(TargetEstimate, '/drd/fusion/estimate', self.keep('estimate'), 10)
        self.create_subscription(RadarTrack, '/drd/radar/track', self.keep('radar'), 10)
        self.create_subscription(String, '/drd/metrics', self.keep('metrics', json.loads), 10)
        self.create_subscription(String, MISSION_TOPIC, self.keep('mission', json.loads), 10)
        self.create_subscription(String, '/drd/formation/status', self.keep('status', str), 10)
        self.create_subscription(String, FAILED_TOPIC, self.keep('failed', failed_set), latched())
        self.clients_ = {k: self.create_client(Trigger, v) for k, v in COMMANDS.items()}
        self.param_client = self.create_client(SetParameters, '/target/set_parameters')
        o = site_mod.load()['origin']
        self.origin = (float(o['lat']), float(o['lon']), float(o['alt']))

    def keep(self, attr, conv=None):
        def cb(m):
            if conv is str:
                m = m.data
            elif conv is not None:
                m = conv(m.data) if conv is json.loads else conv(m)
            with self.lock:
                setattr(self, attr, m)
        return cb

    def put(self, d, k, m):
        with self.lock:
            d[k] = m

    def on_clock(self, m):
        with self.lock:
            self.clock = (secs(m.clock), time.time())

    def on_tf(self, msg):
        with self.lock:
            for t in msg.transforms:
                f = t.child_frame_id
                if f.endswith('/base_link'):
                    r = t.transform.rotation
                    self.poses[f] = (secs(t.header.stamp), vec(t.transform.translation),
                                     [round(r.x, 4), round(r.y, 4), round(r.z, 4), round(r.w, 4)])

    def now(self):
        """Sim time while /clock is alive (simulation), else wall time (hardware)."""
        c = self.clock
        if c is not None and time.time() - c[1] < 2.0:
            return c[0] + (time.time() - c[1])
        return time.time()

    def reset(self):
        with self.lock:
            self.poses, self.rays, self.aims = {}, {}, {}
            self.truth = self.estimate = self.radar = self.metrics = self.mission = self.status = None
            self.clock = None

    def snapshot(self):
        with self.lock:
            now = self.now()
            sim_alive = self.clock is not None and time.time() - self.clock[1] < 2.0
            out = {'t': round(now, 3), 'sim_clock': sim_alive, 'drones': [], 'rays': [], 'aims': {}}
            for f, (t, p, q) in self.poses.items():
                m = re.match(r'drone(\d+)/base_link', f)
                if m and now - t < 3.0:
                    out['drones'].append({'id': int(m.group(1)), 'pos': p, 'q': q})
            tr = self.truth
            if tr is not None and now - secs(tr.header.stamp) < 3.0:
                o = tr.pose.pose.orientation
                out['target'] = {'pos': vec(tr.pose.pose.position), 'q': [o.x, o.y, o.z, o.w],
                                 'v_body': vec(tr.twist.twist.linear)}
            for i, b in self.rays.items():
                age = now - secs(b.header.stamp)
                if age < 0.6:
                    out['rays'].append({'id': i, 'o': vec(b.origin), 'u': vec(b.direction),
                                        'size_px': finite(b.size_px, 1), 'mode': 'mid' if b.ifov < 2e-4 else 'wide'})
            for i, a in self.aims.items():
                if now - secs(a.header.stamp) < 1.0:
                    out['aims'][i] = vec(a.point)
            e = self.estimate
            if e is not None and now - secs(e.header.stamp) < 2.0:
                est = {'valid': e.valid, 'host': e.host, 'source': e.source,
                       'n_observers': e.n_observers, 'updates': e.updates,
                       'rejected': e.rejected, 'late': e.late}
                if e.valid:
                    est.update(position=vec(e.position), velocity=vec(e.velocity),
                               track_ellipsoid=ellipsoid(e.covariance))
                if e.fix_valid:
                    est.update(fix_position=vec(e.fix_position), fix_age=finite(now - secs(e.fix_stamp)),
                               **{k: finite(getattr(e, k), 2) for k in
                                  ('r50', 'r90', 'r95', 'r95_bearing', 'r95_bearing_radar', 'r95_radar')})
                out['estimate'] = est
                if e.valid:
                    out['coords'] = target_coords(e, out['drones'], self.origin, now)
            r = self.radar
            if r is not None and now - secs(r.header.stamp) < 6.0:
                out['radar'] = {'pos': vec(r.position), 'range': finite(r.range, 1), 'r95': finite(r.r95, 1),
                                'ellipsoid': ellipsoid(r.covariance), 'age': finite(now - secs(r.header.stamp))}
            if self.metrics is not None and now - (self.metrics.get('t') or 0) < 3.0:
                out['metrics'] = self.metrics
            if self.mission is not None and now - (self.mission.get('t') or 0) < 3.0:
                out['mission'] = self.mission
            out['status'] = self.status
            out['failed'] = sorted(self.failed)
            return out

    # -- commands (called from HTTP threads; the executor thread completes the futures) --------

    def call(self, future_fn, timeout=3.0):
        done = threading.Event()
        fut = future_fn()
        fut.add_done_callback(lambda _: done.set())
        if not done.wait(timeout):
            return False, 'no answer (is the simulation running?)'
        return True, fut.result()

    def trigger(self, name):
        c = self.clients_[name]
        if not c.wait_for_service(timeout_sec=1.0):
            return False, f'{COMMANDS[name]} not available (is the simulation running?)'
        ok, res = self.call(lambda: c.call_async(Trigger.Request()))
        return (res.success, res.message) if ok else (False, res)

    def set_trajectory(self, name):
        c = self.param_client
        if not c.wait_for_service(timeout_sec=1.0):
            return False, 'target node not running'
        req = SetParameters.Request()
        req.parameters = [Parameter(name='trajectory', value=ParameterValue(
            type=ParameterType.PARAMETER_STRING, string_value=name))]
        ok, res = self.call(lambda: c.call_async(req))
        if not ok:
            return False, res
        r = res.results[0]
        return r.successful, r.reason or f'target -> {name}'


class Sim:
    """The simulation launch, started and stopped from the console."""

    def __init__(self, ros):
        self.ros = ros
        self.proc = None
        self.info = {}
        self.log_path = None
        self.stopping = False
        self.lock = threading.Lock()

    def running(self):
        return subprocess.run(['pgrep', '-f', SIM_RUNNING], capture_output=True).returncode == 0

    def state(self):
        mine = self.proc is not None and self.proc.poll() is None
        sim = self.running()
        if self.stopping:
            s = 'stopping'
        elif mine and not sim:
            s = 'starting'
        elif sim:
            s = 'running'
        else:
            s = 'stopped'
        return {'state': s, 'owner': 'console' if mine else 'external' if sim else None,
                **(self.info if mine else {}), 'log': self.log_path}

    def launch(self, scenario, args):
        with self.lock:
            if self.running() or (self.proc is not None and self.proc.poll() is None):
                return False, 'a simulation is already running: stop it first'
            sc = scenarios.load()
            if scenario and scenario not in sc:
                return False, f'unknown scenario {scenario}'
            argv = [f'{DRD_WS}/scripts/run_sim.sh']
            if scenario:
                argv.append(f'scenario:={scenario}')
            for k, v in (args or {}).items():
                if not re.fullmatch(r'[a-z_]+', k) or not re.fullmatch(r'[\w.\-]+', str(v)):
                    return False, f'bad argument {k}:={v}'
                argv.append(f'{k}:={scenarios.launch_value(v)}')
            os.makedirs(f'{DRD_WS}/logs/web', exist_ok=True)
            self.log_path = f'{DRD_WS}/logs/web/launch_{time.strftime("%Y%m%d_%H%M%S")}.log'
            log = open(self.log_path, 'w')
            log.write('$ ' + ' '.join(argv) + '\n')
            log.flush()
            self.ros.reset()
            self.proc = subprocess.Popen(argv, stdin=subprocess.DEVNULL, stdout=log,
                                         stderr=subprocess.STDOUT, start_new_session=True)
            self.info = {'scenario': scenario, 'args': args, 'started': time.time(), 'pid': self.proc.pid}
            return True, ' '.join(argv[1:])

    def stop(self):
        with self.lock:
            self.stopping = True
        try:
            pids = []
            if self.proc is not None and self.proc.poll() is None:
                pids = [self.proc.pid]
            else:   # started from a terminal
                r = subprocess.run(['pgrep', '-f', LAUNCH], capture_output=True, text=True)
                pids = [int(p) for p in r.stdout.split()]
            for pid in pids:
                try:
                    os.killpg(os.getpgid(pid), signal.SIGINT)
                except ProcessLookupError:
                    pass
            t0 = time.time()
            while time.time() - t0 < 20 and any(_alive(p) for p in pids):
                time.sleep(0.5)
            out = subprocess.run([f'{DRD_WS}/scripts/stop_sim.sh'], capture_output=True, text=True)
            if self.proc is not None:
                try:
                    self.proc.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    os.killpg(os.getpgid(self.proc.pid), signal.SIGKILL)
            self.ros.reset()
            return True, out.stdout.strip().splitlines()[-1] if out.stdout.strip() else 'stopped'
        finally:
            self.stopping = False

    def log_tail(self, n):
        if not self.log_path or not os.path.exists(self.log_path):
            return ''
        with open(self.log_path, 'rb') as f:
            f.seek(0, 2)
            f.seek(max(0, f.tell() - 200_000))
            lines = f.read().decode(errors='replace').splitlines()
        return ANSI.sub('', '\n'.join(lines[-n:]))


def _alive(pid):
    try:
        os.kill(pid, 0)
        return True
    except ProcessLookupError:
        return False


def static_config():
    site = site_mod.load()
    trajectories = yaml.safe_load(open(os.path.join(
        get_package_share_directory('drd_target'), 'config', 'trajectories.yaml')))
    return {
        'site': {**site, 'trees_list': [[round(x, 1), round(y, 1), round(t, 1), round(c, 1)]
                                        for x, y, t, c in site_mod.trees(site)],
                 'patrol_arc': site_mod.patrol_arc(site)},
        'camera': yaml.safe_load(open(os.path.join(
            get_package_share_directory('drd_sensors'), 'config', 'sensors.yaml')))['camera'],
        'scenarios': scenarios.load(),
        'trajectories': {k: v.get('description', '') for k, v in trajectories.items()},
        'gnss': ['rtk', 'l1l5', 'l1'],
    }


def make_handler(ros, sim, config, static_dir):
    class Handler(BaseHTTPRequestHandler):
        protocol_version = 'HTTP/1.1'

        def log_message(self, fmt, *args):   # quiet
            pass

        def send_json(self, obj, code=200):
            body = json.dumps(obj, allow_nan=False, default=str).encode()
            self.send_response(code)
            self.send_header('Content-Type', 'application/json')
            self.send_header('Content-Length', str(len(body)))
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            self.wfile.write(body)

        def body(self):
            n = int(self.headers.get('Content-Length') or 0)
            return json.loads(self.rfile.read(n) or b'{}')

        def do_GET(self):
            url = urlparse(self.path)
            if url.path == '/api/config':
                return self.send_json(clean(config))
            if url.path == '/api/log':
                n = int(parse_qs(url.query).get('n', ['300'])[0])
                return self.send_json({'log': sim.log_tail(min(n, 2000)), 'path': sim.log_path})
            if url.path == '/api/stream':
                return self.stream()
            return self.static(url.path)

        def do_POST(self):
            url = urlparse(self.path)
            try:
                req = self.body()
            except json.JSONDecodeError:
                return self.send_json({'ok': False, 'message': 'bad JSON'}, 400)
            if url.path == '/api/launch':
                ok, msg = sim.launch(req.get('scenario') or '', req.get('args') or {})
            elif url.path == '/api/stop':
                ok, msg = sim.stop()
            elif url.path == '/api/command':
                name = req.get('name')
                if name not in COMMANDS:
                    return self.send_json({'ok': False, 'message': f'unknown command {name}'}, 400)
                ok, msg = ros.trigger(name)
            elif url.path == '/api/target':
                name = req.get('trajectory')
                if name not in config['trajectories']:
                    return self.send_json({'ok': False, 'message': f'unknown trajectory {name}'}, 400)
                ok, msg = ros.set_trajectory(name)
            else:
                return self.send_json({'ok': False, 'message': 'not found'}, 404)
            self.send_json({'ok': ok, 'message': msg})

        def stream(self):
            self.send_response(200)
            self.send_header('Content-Type', 'text/event-stream')
            self.send_header('Cache-Control', 'no-store')
            self.send_header('Connection', 'keep-alive')
            self.end_headers()
            k = 0
            try:
                while True:
                    state = ros.snapshot()
                    if k % 5 == 0:   # process checks are slower: 2 Hz
                        sim_state = sim.state()
                    state['sim'] = sim_state
                    data = json.dumps(clean(state), allow_nan=False, default=str)
                    self.wfile.write(f'data: {data}\n\n'.encode())
                    self.wfile.flush()
                    k += 1
                    time.sleep(0.1)
            except (BrokenPipeError, ConnectionResetError):
                pass

        def static(self, path):
            if path in ('', '/'):
                path = '/index.html'
            # normpath, not realpath: with --symlink-install the files are symlinks into src/
            full = os.path.normpath(os.path.join(static_dir, path.lstrip('/')))
            if not full.startswith(static_dir + os.sep) or not os.path.isfile(full):
                self.send_error(404)
                return
            ctype = {'.html': 'text/html; charset=utf-8', '.js': 'text/javascript', '.css': 'text/css',
                     '.svg': 'image/svg+xml', '.png': 'image/png'}.get(os.path.splitext(full)[1],
                                                                       'application/octet-stream')
            with open(full, 'rb') as f:
                body = f.read()
            self.send_response(200)
            self.send_header('Content-Type', ctype)
            self.send_header('Content-Length', str(len(body)))
            self.send_header('Cache-Control', 'no-cache')
            self.end_headers()
            self.wfile.write(body)

    return Handler


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--host', default='127.0.0.1', help='0.0.0.0 to allow other machines')
    ap.add_argument('--port', type=int, default=8080)
    args, ros_args = ap.parse_known_args()
    # our own handlers: rclpy's would only shut ROS down and leave the HTTP server running
    rclpy.init(args=ros_args, signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGTERM, _interrupt)
    signal.signal(signal.SIGINT, _interrupt)
    ros = RosState()
    spinner = threading.Thread(target=_spin, args=(ros,), daemon=True)
    spinner.start()
    sim = Sim(ros)
    static_dir = os.path.join(get_package_share_directory('drd_web'), 'static')
    server = ThreadingHTTPServer((args.host, args.port), make_handler(ros, sim, static_config(), static_dir))
    server.daemon_threads = True
    print(f'drd web console on http://{"localhost" if args.host == "127.0.0.1" else args.host}:{args.port}',
          flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()
        rclpy.try_shutdown()   # ends the spin thread first, then the node can go
        spinner.join(timeout=3)
        ros.destroy_node()


def _interrupt(*_):
    raise KeyboardInterrupt


def _spin(node):
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
