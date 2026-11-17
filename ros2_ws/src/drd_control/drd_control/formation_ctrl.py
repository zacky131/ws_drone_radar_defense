"""Formation control: fly every drone to an observation station around the target and point its
gimbal at it, through PX4 offboard mode (uXRCE-DDS, px4_msgs).

Cue: the master's fused estimate (/drd/fusion/estimate) while it is valid, else the radar track.
Stations: `standoff` m from the target's position predicted to when the drones can get there,
spread `spread_deg` apart in azimuth (slide 12: 60-90 deg; a few degrees = co-located, S3),
centred on the target -> asset direction (between the threat and what it threatens), slightly
above the target, with `sep_alt` m of altitude separation between drones. Slots are assigned by
minimum total travel, over the drones that have not failed.

Per drone: idle (on the dock) -> arming (offboard setpoint stream, then OFFBOARD + arm) -> climb
(vertical, over the dock) -> track (station keeping, yaw and gimbal on the target) ->
rtb (back over the dock) -> land (PX4 AUTO_LAND, auto-disarm) -> idle.

Radar-free (S2, `patrol`): the master takes off at start and flies the site's patrol arc
(site.yaml patrol) with its camera sweeping outward; its first detection starts a track, which
is the cue to engage (with auto_engage).

Master loss (S5): /drd/fail_master (or `fail_master_after` s after the formation is on station)
marks the master failed on /drd/failed and lands it where it is. A slave's standby fusion takes
over (master_fusion); this node follows TargetEstimate.host as the master and re-plans the
stations for the drones left.

Time budget (slide 7): at the first cue, R_det = the target's distance from the asset and v_e its
closing speed give t_m = (R_det - d + v_f*T_d)/(v_e + v_f) and T_rem = (R_det - v_e*t_m)/v_e, with the
deck's d, v_f, T_d (`budget_*` parameters). Measured alongside, from the same cue: first useful
fix (>= 2 drones, r95 < `useful_r95`), all on station, and the target's arrival at the asset
(from the estimate, not truth).

Services: /drd/engage, /drd/rtb, /drd/fail_master (std_srvs/Trigger). With auto_engage, the
first cue engages. Publishes /drd/droneI/aim (where the gimbal is told to look; the bearing
sensor emulator uses it as the camera's pointing), /drd/formation/status (std_msgs/String, for
RViz) and /drd/mission (std_msgs/String, JSON: mode, roles, per-drone state, budget).

Gimbal: we take primary control (DO_GIMBAL_MANAGER_CONFIGURE) and send DO_GIMBAL_MANAGER_PITCHYAW
with the pitch in the earth frame and the yaw relative to the vehicle. Not DO_SET_ROI_LOCATION:
PX4 then sends an earth-frame yaw, and PX4's Gazebo gimbal (GZGimbal.cpp, "TODO handle device
flags") applies it as a joint angle relative to the airframe, so the camera looks sideways.
"""

import itertools
import json
import math
import re

import numpy as np
import rclpy
from drd_msgs.msg import Bearing, RadarTrack, TargetEstimate
from geometry_msgs.msg import PointStamped
from px4_msgs.msg import OffboardControlMode, TrajectorySetpoint, VehicleCommand
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from rosidl_runtime_py.utilities import get_message
from std_msgs.msg import String
from std_srvs.srv import Trigger

from drd_world import site as site_mod
from drd_world.frames import enu_to_ned, geodetic_to_enu, ned_to_enu
from drd_world.roles import FAILED_TOPIC, MISSION_TOPIC, latched

NAN = float('nan')
STREAMING = ('arming', 'climb', 'patrol', 'track', 'rtb')
# pitch held in the earth frame, yaw relative to the vehicle (GIMBAL_MANAGER_FLAGS)
GIMBAL_FLAGS = 4 | 8
ON_STATION = 15.0   # m from the station setpoint
ARRIVED = 30.0      # m (horizontal) from the asset centre: the target has arrived


def closing_speed(p, v):
    """Horizontal speed towards the asset (map origin), m/s."""
    r = math.hypot(p[0], p[1])
    return -float(v[0] * p[0] + v[1] * p[1]) / max(r, 1e-6)


def time_budget(r_det, v_e, d, v_f, t_d):
    """Slide 7: meeting time t_m and the time left after it, T_rem (s)."""
    t_m = (r_det - d + v_f * t_d) / (v_e + v_f)
    return t_m, (r_det - v_e * t_m) / v_e


class Drone:
    def __init__(self, idx, dock):
        self.idx = idx
        self.prefix = '' if idx == 0 else f'/px4_{idx}'
        self.sysid = idx + 1          # PX4 SITL: MAV_SYS_ID = instance + 1
        self.dock = dock
        self.lpos = None
        self.status = None
        self.subs = {}
        self.phase = 'idle'
        self.ticks = 0
        self.slot = idx
        self.hold = None              # map setpoint while climbing / holding
        self.sp = None                # last map setpoint
        self.station = None           # current station (track phase)
        self.t_gimbal = -1e9
        self.t_gimbal_cfg = -1e9
        self.det = None               # own latest detection: (stamp, origin, unit line of sight)
        self.lock_range = None        # range used for the image-lock aim point

    def ref_offset(self, origin):
        p = self.lpos
        return np.array(geodetic_to_enu(p.ref_lat, p.ref_lon, p.ref_alt, *origin))

    def position(self, origin):
        p = self.lpos
        if p is None or not (p.xy_valid and p.z_valid and p.xy_global and p.z_global):
            return None
        return self.ref_offset(origin) + np.array(ned_to_enu(p.x, p.y, p.z))


class FormationCtrl(Node):
    def __init__(self):
        super().__init__('formation_ctrl')
        self.n = self.declare_parameter('n', 3).value
        self.origin = (self.declare_parameter('origin_lat', 0.0).value,
                       self.declare_parameter('origin_lon', 0.0).value,
                       self.declare_parameter('origin_alt', 0.0).value)
        site_path = self.declare_parameter('site', '').value
        spawn = self.declare_parameter('spawn', 'docks').value
        self.frame = self.declare_parameter('map_frame', 'map').value
        self.standoff = self.declare_parameter('standoff', 150.0).value
        self.spread = math.radians(self.declare_parameter('spread_deg', 75.0).value)
        self.alt_offset = self.declare_parameter('alt_offset', 10.0).value
        self.min_alt = self.declare_parameter('min_alt', 30.0).value
        self.max_alt = self.declare_parameter('max_alt', 120.0).value
        self.sep_alt = self.declare_parameter('sep_alt', 4.0).value
        self.v_cruise = self.declare_parameter('v_cruise', 10.0).value
        self.max_lead = self.declare_parameter('max_lead', 20.0).value
        self.auto_engage = self.declare_parameter('auto_engage', False).value
        self.radar_fresh = self.declare_parameter('radar_fresh', 6.0).value
        patrol = self.declare_parameter('patrol', False).value
        self.fail_after = self.declare_parameter('fail_master_after', 0.0).value
        self.useful_r95 = self.declare_parameter('useful_r95', 10.0).value
        # image lock (2026-11-16): a drone with its own detection younger than lock_hold s points along
        # that line of sight (a real EO gimbal tracks the image), not at the fused estimate, which can
        # drift along range while one camera sees a head-on target; false = the old estimate pointing
        self.image_lock = self.declare_parameter('image_lock', True).value
        self.lock_hold = self.declare_parameter('lock_hold', 2.0).value
        # radar-free: no cue for reacquire_after s while engaged -> back to patrol (master sweeps,
        # slaves hold), re-engage on the next detection; 0 = stay engaged on nothing (old behaviour)
        self.reacquire_after = self.declare_parameter('reacquire_after', 3.0).value
        self.budget_cfg = {k: self.declare_parameter(f'budget_{k}', v).value
                           for k, v in (('v_f', 20.0), ('T_d', 25.0))}

        site = site_mod.load(site_path or None)
        self.budget_cfg['d'] = float(site['dock_ring'])
        self.patrol = site['patrol'] if patrol else None
        self.drones = []
        for i in range(self.n):
            x, y, _ = site_mod.spawn_pose(site, i, spawn)
            d = Drone(i, np.array([x, y]))
            qos = qos_profile_sensor_data
            d.pub_ocm = self.create_publisher(OffboardControlMode, f'{d.prefix}/fmu/in/offboard_control_mode', qos)
            d.pub_sp = self.create_publisher(TrajectorySetpoint, f'{d.prefix}/fmu/in/trajectory_setpoint', qos)
            d.pub_cmd = self.create_publisher(VehicleCommand, f'{d.prefix}/fmu/in/vehicle_command', qos)
            d.pub_aim = self.create_publisher(PointStamped, f'/drd/drone{i}/aim', 10)
            self.create_subscription(Bearing, f'/drd/drone{i}/bearing', lambda m, d=d: self.on_bearing(d, m), 10)
            self.drones.append(d)

        self.mode = 'patrol' if self.patrol else 'standby'
        self.master = 0
        self.failed = set()
        self.estimate = None
        self.radar = None
        self.axis = 0.0               # last target -> asset azimuth
        self.t_patrol = None
        self.t_nocue = None           # since when an engaged formation has had no cue
        self.events = {}              # budget timeline (sim time)
        self.budget = None
        self.nav_names = {}
        self.create_subscription(TargetEstimate, '/drd/fusion/estimate', self.on_estimate, 10)
        self.create_subscription(RadarTrack, '/drd/radar/track', lambda m: setattr(self, 'radar', m), 10)
        self.status_pub = self.create_publisher(String, '/drd/formation/status', 10)
        self.mission_pub = self.create_publisher(String, MISSION_TOPIC, 10)
        self.failed_pub = self.create_publisher(String, FAILED_TOPIC, latched())
        self.failed_pub.publish(String(data='[]'))
        self.create_service(Trigger, '/drd/engage', self.on_engage)
        self.create_service(Trigger, '/drd/rtb', self.on_rtb)
        self.create_service(Trigger, '/drd/fail_master', self.on_fail_master)
        self.create_timer(1.0, self.discover)
        self.create_timer(0.1, self.tick)
        self.create_timer(0.2, self.publish_mission)

    # -- PX4 topics ----------------------------------------------------------------------------

    def discover(self):
        available = self.get_topic_names_and_types()
        for d in self.drones:
            for base in ('vehicle_local_position', 'vehicle_status'):
                if base in d.subs:
                    continue
                pat = re.compile(rf'^{re.escape(d.prefix)}/fmu/out/{base}(_v(\d+))?$')
                found = [(int(m.group(2) or 0), name, types[0])
                         for name, types in available if (m := pat.match(name))]
                if found:
                    _, name, type_name = max(found)
                    attr = 'lpos' if base == 'vehicle_local_position' else 'status'
                    msg_type = get_message(type_name)
                    if attr == 'status' and not self.nav_names:
                        self.nav_names = {getattr(msg_type, a): a[len('NAVIGATION_STATE_'):]
                                          for a in dir(msg_type) if a.startswith('NAVIGATION_STATE_')}
                    d.subs[base] = self.create_subscription(
                        msg_type, name, lambda msg, d=d, a=attr: setattr(d, a, msg),
                        qos_profile_sensor_data)

    def us(self):
        return int(self.get_clock().now().nanoseconds / 1000)

    def command(self, d, cmd, **params):
        m = VehicleCommand()
        m.timestamp = self.us()
        m.command = cmd
        for k, v in params.items():
            setattr(m, k, v)
        m.target_system, m.target_component = d.sysid, 1
        m.source_system, m.source_component = 1, 1
        m.from_external = True
        d.pub_cmd.publish(m)

    def send_setpoint(self, d, p_map, yaw_ned):
        o = OffboardControlMode()
        o.timestamp = self.us()
        o.position = True
        d.pub_ocm.publish(o)
        local = p_map - d.ref_offset(self.origin)
        sp = TrajectorySetpoint()
        sp.timestamp = o.timestamp
        sp.position = [float(c) for c in enu_to_ned(*local)]
        sp.velocity = sp.acceleration = sp.jerk = [NAN] * 3
        sp.yaw, sp.yawspeed = float(yaw_ned), NAN
        d.pub_sp.publish(sp)
        d.sp = p_map

    # -- roles ---------------------------------------------------------------------------------

    def alive(self):
        return [d for d in self.drones if d.idx not in self.failed]

    def on_estimate(self, m):
        self.estimate = m
        if m.host != self.master and m.host not in self.failed:
            self.get_logger().warn(f'drone{m.host} is now the master')
            self.master = m.host
            self.assign(self.cue(self.get_clock().now().nanoseconds * 1e-9))

    def on_bearing(self, d, m):
        d.det = (Time.from_msg(m.header.stamp).nanoseconds * 1e-9,
                 np.array([m.origin.x, m.origin.y, m.origin.z]),
                 np.array([m.direction.x, m.direction.y, m.direction.z]))

    def on_fail_master(self, _req, res):
        if self.master in self.failed:
            res.success, res.message = False, f'drone{self.master} already failed, no master yet'
        else:
            self.fail(self.drones[self.master])
            res.success, res.message = True, f'drone{self.master} failed'
        return res

    def fail(self, d):
        self.failed.add(d.idx)
        self.failed_pub.publish(String(data=json.dumps(sorted(self.failed))))
        self.get_logger().warn(f'drone{d.idx} FAILED (comms lost): landing where it is')
        if d.phase in STREAMING:
            self.command(d, VehicleCommand.VEHICLE_CMD_NAV_LAND)
        d.phase, d.station = 'failed', None
        self.events['fail'] = self.get_clock().now().nanoseconds * 1e-9
        self.assign(self.cue(self.events['fail']))

    # -- cue and stations ----------------------------------------------------------------------

    def cue(self, now):
        """(position, velocity, source) of the target predicted to now, or None."""
        e = self.estimate
        if e is not None and e.valid and now - Time.from_msg(e.header.stamp).nanoseconds * 1e-9 < 1.0:
            return (np.array([e.position.x, e.position.y, e.position.z]),
                    np.array([e.velocity.x, e.velocity.y, e.velocity.z]), 'fusion')
        r = self.radar
        if r is not None:
            age = now - Time.from_msg(r.header.stamp).nanoseconds * 1e-9
            if age < self.radar_fresh:
                v = np.array([r.velocity.x, r.velocity.y, r.velocity.z])
                return np.array([r.position.x, r.position.y, r.position.z]) + v * age, v, 'radar'
        return None

    def stations(self, p, v, lead):
        q = p + v * lead
        if math.hypot(q[0], q[1]) > 20.0:   # over the asset, keep the last axis
            self.axis = math.atan2(-q[1], -q[0])
        z = min(max(q[2] + self.alt_offset, self.min_alt), self.max_alt)
        m = len(self.alive())
        out = []
        for k in range(m):
            az = self.axis + (k - (m - 1) / 2) * self.spread
            out.append(np.array([q[0] + self.standoff * math.cos(az),
                                 q[1] + self.standoff * math.sin(az), z + k * self.sep_alt]))
        return out

    def assign(self, cue):
        drones = self.alive()
        pos = [d.position(self.origin) for d in drones]
        if cue is None or not drones or any(p is None for p in pos):
            for k, d in enumerate(drones):   # keep the slots consecutive
                d.slot = k
            return
        st = self.stations(cue[0], cue[1], 0.0)
        best = min(itertools.permutations(range(len(drones))),
                   key=lambda perm: sum(np.linalg.norm(st[s][:2] - pos[i][:2]) for i, s in enumerate(perm)))
        for d, s in zip(drones, best):
            d.slot = s

    # -- modes ---------------------------------------------------------------------------------

    def on_engage(self, _req, res):
        self.engage()
        res.success, res.message = True, 'engaging'
        return res

    def engage(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        self.mode = 'engage'
        cue = self.cue(now)
        self.assign(cue)
        for d in self.alive():
            if d.phase in ('idle', 'land'):
                d.phase, d.ticks, d.hold = 'arming', 0, None
            elif d.phase in ('rtb', 'patrol'):
                d.phase = 'track'
        if cue is not None and 'cue' not in self.events:
            self.start_budget(cue, now)
        self.get_logger().info('engage: slots ' + ', '.join(f'drone{d.idx}->{d.slot}' for d in self.alive()))

    def on_rtb(self, _req, res):
        self.mode = 'rtb'
        for d in self.alive():
            if d.phase in ('arming',):
                d.phase = 'idle'
            elif d.phase in ('climb', 'patrol', 'track'):
                d.phase, d.station = 'rtb', None
                self.command(d, VehicleCommand.VEHICLE_CMD_DO_GIMBAL_MANAGER_PITCHYAW,
                             param1=0.0, param2=0.0, param3=NAN, param4=NAN, param5=float(GIMBAL_FLAGS))
        res.success, res.message = True, 'returning to docks'
        return res

    # -- time budget ---------------------------------------------------------------------------

    def start_budget(self, cue, now):
        self.events = {'cue': now}
        r_det = float(math.hypot(cue[0][0], cue[0][1]))
        source = cue[2]
        if source == 'fusion':   # what started the fused track: the radar if it has one, else a camera
            r = self.radar
            fresh = r is not None and now - Time.from_msg(r.header.stamp).nanoseconds * 1e-9 < self.radar_fresh
            source = 'radar' if fresh else 'camera'
        self.budget = {'source': source, 'R_det': r_det, **self.budget_cfg}
        self.update_budget(cue)

    def update_budget(self, cue):
        """v_e from the current estimate, refined until the first useful fix (a single-bearing
        start has no velocity yet)."""
        b = self.budget
        v_e = closing_speed(cue[0], cue[1])
        if v_e < 3.0:   # not inbound (hovering, orbiting): slide 7 does not apply
            b.pop('v_e', None), b.pop('t_m', None), b.pop('T_rem', None)
            return
        if 'v_e' in b and abs(v_e - b['v_e']) < 0.5:
            return
        b['v_e'] = v_e
        b['t_m'], b['T_rem'] = time_budget(b['R_det'], v_e, b['d'], b['v_f'], b['T_d'])

    def track_events(self, cue, now):
        if 'cue' not in self.events:
            return
        ev = self.events
        e = self.estimate
        if cue is not None and 'first_fix' not in ev and now - ev['cue'] < 60.0:
            self.update_budget(cue)
        if 'first_fix' not in ev and e is not None and e.fix_valid and 'bearing' in e.source \
                and e.n_observers >= 2 and e.r95 < self.useful_r95:
            ev['first_fix'] = now
        drones = self.alive()
        if 'on_station' not in ev and drones and all(
                d.phase == 'track' and d.station is not None and (p := d.position(self.origin)) is not None
                and np.linalg.norm(p - d.station) < ON_STATION for d in drones):
            ev['on_station'] = now
        if 'arrival' not in ev and cue is not None and math.hypot(cue[0][0], cue[0][1]) < ARRIVED:
            ev['arrival'] = now
        if self.fail_after > 0 and 'on_station' in ev and 'fail' not in ev \
                and now - ev['on_station'] > self.fail_after:
            self.fail(self.drones[self.master])

    # -- main loop -----------------------------------------------------------------------------

    def tick(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        if now == 0:
            return
        cue = self.cue(now)
        if self.auto_engage and self.mode in ('standby', 'patrol') and cue is not None:
            self.get_logger().info(f'auto engage on {cue[2]} cue')
            self.engage()
        self.t_nocue = None if cue is not None or self.mode != 'engage' else (self.t_nocue or now)
        if self.patrol is not None and self.reacquire_after > 0 and self.t_nocue is not None \
                and now - self.t_nocue > self.reacquire_after:
            self.get_logger().warn(f'no cue for {self.reacquire_after:.0f} s: back to patrol, re-engage on the next detection')
            self.mode, self.t_nocue = 'patrol', None
            m = self.drones[self.master]
            if m.phase == 'track':
                m.phase, m.station = 'patrol', None
            for d in self.alive():   # slaves hold where they are
                if d.phase == 'track':
                    d.station = None
        if self.mode == 'patrol':
            d = self.drones[self.master]
            if d.phase == 'idle' and d.position(self.origin) is not None and d.status is not None:
                d.phase, d.ticks, d.hold = 'arming', 0, None
        self.track_events(cue, now)
        for d in self.drones:
            self.step(d, cue, now)
        status = f'{self.mode}|cue={cue[2] if cue else "none"}|master=drone{self.master}|' + '|'.join(
            f'd{d.idx}={d.phase}' for d in self.drones)
        if self.budget and 'T_rem' in self.budget:
            status += f'|T_rem={self.budget["T_rem"]:.0f}s'
        self.status_pub.publish(String(data=status))

    def step(self, d, cue, now):
        pos = d.position(self.origin)
        if pos is None or d.status is None or d.phase == 'failed':
            return
        s = d.status
        armed = s.arming_state == s.ARMING_STATE_ARMED
        offboard = s.nav_state == s.NAVIGATION_STATE_OFFBOARD
        if d.phase == 'land':
            if not armed:
                d.phase = 'idle'
            return
        if d.phase not in STREAMING:
            return
        if d.hold is None:
            d.hold = pos.copy()
        yaw = self.yaw_to(pos, cue[0]) if cue is not None else (d.lpos.heading if d.lpos else 0.0)

        if d.phase == 'arming':
            self.send_setpoint(d, d.hold, yaw)
            d.ticks += 1
            if armed and offboard:
                d.phase = 'climb'
            elif d.ticks >= 10 and d.ticks % 10 == 0:   # 1 s of setpoints first, then retry each 1 s
                self.command(d, VehicleCommand.VEHICLE_CMD_DO_SET_MODE, param1=1.0, param2=6.0)
                self.command(d, VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, param1=1.0)
            return
        if not (armed and offboard):   # someone took over (QGC, failsafe): let go
            self.get_logger().warn(f'drone{d.idx} left offboard ({s.nav_state}), releasing')
            d.phase = 'idle'
            return

        if d.phase == 'climb':
            patrol = self.mode == 'patrol' and d.idx == self.master
            z = self.patrol['altitude'] if patrol else self.cruise_alt(d, cue)
            self.send_setpoint(d, np.array([d.hold[0], d.hold[1], z]), yaw)
            if pos[2] > z - 2.0:
                d.phase = 'track' if self.mode == 'engage' else 'patrol' if patrol else 'rtb'
        elif d.phase == 'patrol':
            sp, aim, yaw = self.patrol_point(now)
            self.send_setpoint(d, sp, yaw)
            self.aim(d, pos, aim, now)
            return
        elif d.phase == 'track':
            if cue is None:
                self.send_setpoint(d, d.sp if d.sp is not None else pos, yaw)
            else:
                st = self.stations(cue[0], cue[1], 0.0)[d.slot]
                lead = min(np.linalg.norm(st - pos) / self.v_cruise, self.max_lead)
                d.station = self.stations(cue[0], cue[1], lead)[d.slot]
                self.send_setpoint(d, d.station, yaw)
        elif d.phase == 'rtb':
            z = max(pos[2], self.min_alt) if d.sp is None else d.sp[2]
            self.send_setpoint(d, np.array([d.dock[0], d.dock[1], z]), d.lpos.heading)
            # stopped over the pad first: AUTO_LAND brakes from cruise speed and overshoots ~10 m
            if math.hypot(*(pos[:2] - d.dock)) < 1.0 and math.hypot(d.lpos.vx, d.lpos.vy) < 0.5:
                self.command(d, VehicleCommand.VEHICLE_CMD_NAV_LAND)
                d.phase = 'land'
            return

        if cue is not None:
            self.aim(d, pos, self.lock_point(d, pos, cue[0], now), now)

    def lock_point(self, d, pos, cue_pos, now):
        """Aim point: along the drone's own fresh detection (image lock) at the fused range, else the cue."""
        det = d.det
        if not self.image_lock or det is None or now - det[0] > self.lock_hold:
            d.lock_range = None
            return cue_pos
        r = float(np.linalg.norm(cue_pos - det[1]))
        d.lock_range = r if d.lock_range is None else d.lock_range + 0.2 * (r - d.lock_range)
        # never closer than where the drone is now + 50 m along the ray: a cue that drifted onto the
        # drone would otherwise put the aim point behind it (E4d: the master looked 172 deg away)
        reach = max(d.lock_range, float(np.linalg.norm(pos - det[1])) + 50.0)
        return det[1] + det[2] * reach

    def aim(self, d, pos, target, now):
        """Point the gimbal and tell the camera model where."""
        aim = PointStamped()
        aim.header.stamp = Time(seconds=now).to_msg()
        aim.header.frame_id = self.frame
        aim.point.x, aim.point.y, aim.point.z = map(float, target)
        d.pub_aim.publish(aim)
        self.point_gimbal(d, pos, target, now)

    def patrol_point(self, now):
        """Setpoint on the patrol arc (back and forth), the camera's sweep aim point, NED yaw."""
        p = self.patrol
        if self.t_patrol is None:
            self.t_patrol = now
        t = now - self.t_patrol
        arc = math.radians(p['arc_deg'])
        leg = p['radius'] * arc / p['speed']             # s per pass
        f = (t % (2 * leg)) / leg
        f = f if f <= 1.0 else 2.0 - f                   # triangle wave 0..1..0
        theta = math.radians(p['bearing_deg']) - arc / 2 + arc * f
        sp = np.array([p['radius'] * math.cos(theta), p['radius'] * math.sin(theta), p['altitude']])
        psi = theta + math.radians(p['sweep_deg']) * math.sin(2 * math.pi * t / p['sweep_period'])
        aim = np.array([sp[0] + p['aim_range'] * math.cos(psi),
                        sp[1] + p['aim_range'] * math.sin(psi), p['aim_alt']])
        return sp, aim, math.pi / 2 - theta   # face outward (NED yaw from ENU azimuth)

    def point_gimbal(self, d, pos, target, now):
        if now - d.t_gimbal_cfg > 2.0:   # claim primary control (repeated: cheap, survives reboots)
            self.command(d, VehicleCommand.VEHICLE_CMD_DO_GIMBAL_MANAGER_CONFIGURE,
                         param1=1.0, param2=1.0, param3=-1.0, param4=-1.0)
            d.t_gimbal_cfg = now
        if now - d.t_gimbal < 0.2:
            return
        v = target - pos
        pitch = math.degrees(math.atan2(v[2], math.hypot(v[0], v[1])))
        yaw = math.degrees(math.remainder(self.yaw_to(pos, target) - d.lpos.heading, 2 * math.pi))
        self.command(d, VehicleCommand.VEHICLE_CMD_DO_GIMBAL_MANAGER_PITCHYAW,
                     param1=pitch, param2=yaw, param3=NAN, param4=NAN, param5=float(GIMBAL_FLAGS))
        d.t_gimbal = now

    def cruise_alt(self, d, cue):
        z = cue[0][2] + self.alt_offset if cue is not None else self.min_alt
        return min(max(z, self.min_alt), self.max_alt) + d.slot * self.sep_alt

    @staticmethod
    def yaw_to(pos, target):
        d = target - pos
        return math.atan2(d[0], d[1])   # NED yaw: from north, clockwise

    # -- mission state (web app, logs) ---------------------------------------------------------

    def publish_mission(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        if now == 0:
            return
        drones = []
        for d in self.drones:
            p = d.position(self.origin) if d.lpos is not None else None
            s = d.status
            drones.append({
                'id': d.idx,
                'role': 'failed' if d.idx in self.failed else 'master' if d.idx == self.master else 'slave',
                'phase': d.phase,
                'armed': bool(s is not None and s.arming_state == s.ARMING_STATE_ARMED),
                'nav': self.nav_names.get(s.nav_state, str(s.nav_state)) if s is not None else None,
                'pos': [round(float(c), 2) for c in p] if p is not None else None,
                'station': [round(float(c), 2) for c in d.station] if d.station is not None else None,
                'dock': [float(c) for c in d.dock],
            })
        ev = self.events
        t0 = ev.get('cue')
        budget = dict(self.budget or {})
        if t0 is not None:
            budget['elapsed'] = now - t0
            for k in ('first_fix', 'on_station', 'arrival', 'fail'):
                if k in ev:
                    budget[k] = ev[k] - t0
        e = self.estimate
        if e is not None and e.valid:   # time to arrival from the estimate
            r = math.hypot(e.position.x, e.position.y)
            closing = closing_speed((e.position.x, e.position.y), (e.velocity.x, e.velocity.y))
            budget['range'] = r
            budget['tta'] = max(r - ARRIVED, 0.0) / closing if closing > 3.0 else None
        self.mission_pub.publish(String(data=json.dumps({
            't': now, 'mode': self.mode, 'master': self.master, 'failed': sorted(self.failed),
            'patrol': self.patrol is not None, 'spread_deg': math.degrees(self.spread),
            'drones': drones, 'budget': budget})))


def main():
    rclpy.init()
    node = FormationCtrl()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
