"""Gazebo + N PX4 SITL x500_gimbal + hostile target + uXRCE-DDS agent + ros_gz bridge + RViz2 + QGC.

    ros2 launch drd_bringup sim.launch.py n:=3                  # demo site, all windows open
    ros2 launch drd_bringup sim.launch.py n:=4 headless:=true   # batch: no windows, no QGC
    ros2 launch drd_bringup sim.launch.py world:=default        # a PX4 world (drones in a row)
    ros2 launch drd_bringup sim.launch.py target:=fpv           # target trajectory (or none)
    ros2 launch drd_bringup sim.launch.py auto_engage:=true     # drones scramble on the first cue
    ros2 launch drd_bringup sim.launch.py scenario:=s2          # demo scenario (config/scenarios.yaml)

world:=site (default) generates the world from drd_world/config/site.yaml and spawns drone i on
dock i. Instance 0 is the master, instances 1..n-1 are slaves. Without QGC there is no GCS to
clear the arming check, so NAV_DLL_ACT=0 is set after each PX4 boots (never in PX4 source).
The hostile target is kinematic (drd_target, trajectories.yaml). On the site world the
localization stack runs too: radar_emulator, bearing_sensor (drd_sensors), master_fusion
(drd_fusion), formation_ctrl (drd_control) and fusion_viz. All ROS nodes run on Gazebo sim time
(/clock), the clock PX4 SITL also runs on. One fusion instance runs per drone: the master's is
active, the slaves' are standby (master loss, S5).
A scenario (scenario:=s1..s5) replaces the defaults of the arguments it lists; arguments given
explicitly still win (unless their value equals the default).
Process output goes to $DRD_WS/logs/sim/<time>/ (logs/sim/latest points at the last run).
"""

import json
import os
import re
import time

from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, ExecuteProcess, LogInfo,
                            OpaqueFunction, RegisterEventHandler, TimerAction)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from drd_bringup import rviz_config, scenarios
from drd_fusion.core import LIVE as FUSION_LIVE
from drd_world import make_world, models
from drd_world import site as site_mod

HOME = os.path.expanduser('~')
PX4_DIR = os.environ.get('PX4_DIR', f'{HOME}/PX4-Autopilot')
DRD_WS = os.environ.get('DRD_WS', f'{HOME}/ws_drone_radar_defense')
GZ_ENV = f'{PX4_DIR}/build/px4_sitl_default/rootfs/gz_env.sh'
GZ_GUI_CONFIG = f'{HOME}/.gz/sim/8/gui.config'
PX4_BIN = f'{PX4_DIR}/build/px4_sitl_default/bin/px4'
PX4_MODELS = f'{PX4_DIR}/Tools/simulation/gz/models'
AIRFRAME = '4019'
SPAWN_Z = 0.2

ARGS = [
    ('scenario', '', 'demo scenario from drd_bringup/config/scenarios.yaml (s1..s5), or empty'),
    ('n', '3', 'number of PX4 vehicles (instance 0 = master)'),
    ('world', 'site', '"site" (generated from site.yaml), a PX4 world name, or a .sdf path'),
    ('site', '', 'site.yaml path (default: the one installed with drd_world)'),
    ('spawn', '', '"docks", "cluster" (all at dock 0) or "row" (default: docks for the site world, '
                  'row otherwise)'),
    ('spacing', '3.0', 'row spawn spacing along +y (ENU), m'),
    ('headless', 'false', 'no windows at all (overrides gui/rviz/qgc)'),
    ('gui', 'true', 'open the Gazebo GUI'),
    ('rviz', 'true', 'open RViz2'),
    ('qgc', 'true', 'open QGroundControl (false sets NAV_DLL_ACT=0)'),
    ('qgc_path', f'{HOME}/QGroundControl/QGroundControl-x86_64.AppImage', 'QGC AppImage'),
    ('px4_stagger', '4.0', 'seconds between PX4 instance starts'),
    ('target', 'straight', 'hostile target trajectory from drd_target/config/trajectories.yaml, '
                           'or "none"'),
    ('target_delay', '0.0', 's of sim time before the target trajectory starts'),
    ('stack', 'true', 'run the localization stack (site world only)'),
    ('radar', 'true', 'run the ground radar emulator (false = radar-free configuration)'),
    ('gnss', 'rtk', 'drone GNSS error model: rtk, l1l5 or l1 (drd_sensors/config/sensors.yaml)'),
    ('auto_engage', 'false', 'scramble the drones on the first cue (else: ros2 service call '
                             '/drd/engage std_srvs/srv/Trigger)'),
    ('spread_deg', '75', 'azimuth between adjacent stations, deg (a few = co-located)'),
    ('patrol', 'false', 'the master patrols the site patrol arc from the start (radar-free, S2)'),
    ('fail_master_after', '0', 's after the formation is on station when the master fails (S5), '
                               '0 = only via /drd/fail_master'),
    ('image_lock', 'true', 'gimbal follows the drone\'s own fresh detection (image lock), else the fused '
                           'estimate (false = pointing before 2026-11-16)'),
    ('reacquire_after', '3.0', 's without a cue before an engaged radar-free formation goes back to patrol '
                               '(0 = stay engaged)'),
    ('seed', '-1', 'random seed of the sensor emulators (-1 = drd_sensors/config/sensors.yaml)'),
    ('record', 'false', 'record truth, aims, events and the live sensor/fusion outputs to '
                        'logs/sim/<time>/record (input of the sensor-replay Monte Carlo)'),
]


def sh(cmd, log, source=None):
    """Run a command with stdin closed and output to a log file (see CLAUDE.md pitfalls)."""
    pre = f'source {source} && ' if source else ''
    return ['bash', '-c', f'{pre}exec {cmd} < /dev/null > {log} 2>&1']


def world_info(world_arg):
    path = world_arg if world_arg.endswith('.sdf') else \
        f'{PX4_DIR}/Tools/simulation/gz/worlds/{world_arg}.sdf'
    sdf = open(path).read()
    name = re.search(r'<world\s+name=["\']([^"\']+)', sdf).group(1)

    def tag(t, default):
        m = re.search(rf'<{t}>\s*([-\d.eE+]+)\s*</{t}>', sdf)
        return float(m.group(1)) if m else default

    origin = (tag('latitude_deg', 0.0), tag('longitude_deg', 0.0), tag('elevation', 0.0))
    return path, name, origin


def gui_config(log, camera_pose):
    """Copy the user's Gazebo GUI config with our start view; None if there is none to copy."""
    if not os.path.exists(GZ_GUI_CONFIG):
        return None
    cfg = open(GZ_GUI_CONFIG).read()
    pose = ' '.join(f'{v:g}' for v in camera_pose)
    cfg = re.sub(r'<camera_pose>[^<]*</camera_pose>', f'<camera_pose>{pose}</camera_pose>', cfg)
    cfg = cfg.replace('name="quick_start" show_again="true"', 'name="quick_start" show_again="false"')
    path = f'{log}/gz_gui.config'
    with open(path, 'w') as f:
        f.write(cfg)
    return path


def setup(context):
    arg = {k: LaunchConfiguration(k).perform(context) for k, _, _ in ARGS}
    if arg['scenario']:
        defaults = {k: v for k, v, _ in ARGS}
        for k, v in scenarios.load()[arg['scenario']]['args'].items():
            if arg[k] == defaults[k]:
                arg[k] = scenarios.launch_value(v)
    n = int(arg['n'])
    spacing = float(arg['spacing'])
    headless = arg['headless'] == 'true'
    gui = arg['gui'] == 'true' and not headless
    rviz = arg['rviz'] == 'true' and not headless
    qgc = arg['qgc'] == 'true' and not headless

    log = f'{DRD_WS}/logs/sim/{time.strftime("%Y%m%d_%H%M%S")}'
    os.makedirs(log, exist_ok=True)
    latest = f'{DRD_WS}/logs/sim/latest'
    if os.path.islink(latest):
        os.remove(latest)
    os.symlink(log, latest)

    # our x500_gimbal variant (no Gazebo magnetometer, see drd_world/models.py); Gazebo and
    # PX4 (which spawns from $PX4_GZ_MODELS) both find it through this env script
    model = models.write(f'{log}/models', PX4_MODELS)
    gz_env = f'{log}/gz_env.sh'
    with open(gz_env, 'w') as f:
        f.write(f'source {GZ_ENV}\n'
                f'export GZ_SIM_RESOURCE_PATH={log}/models:$GZ_SIM_RESOURCE_PATH\n'
                f'export PX4_GZ_MODELS={log}/models\n')

    site = None
    if arg['world'] == 'site':
        site_path = arg['site'] or site_mod.default_path()
        site = site_mod.load(site_path)
        world, origin = site['name'], site_mod.origin(site)
        world_path = f'{log}/{world}.sdf'
        with open(world_path, 'w') as f:
            f.write(make_world.build(site))
    else:
        world_path, world, origin = world_info(arg['world'])
    spawn = arg['spawn'] or ('docks' if site else 'row')
    if spawn != 'row' and not site:
        raise RuntimeError(f'spawn:={spawn} needs world:=site')

    actions = [LogInfo(msg=f'[drd] scenario "{arg["scenario"] or "-"}", world "{world}" ({world_path}), '
                           f'{n} vehicles on {spawn}, logs in {log}; args: '
                           + ' '.join(f'{k}:={v}' for k, v in arg.items() if v and k != 'qgc_path'))]

    actions.append(ExecuteProcess(
        name='uxrce_agent', cmd=sh('MicroXRCEAgent udp4 -p 8888', f'{log}/agent.log')))

    gz_server = ExecuteProcess(
        name='gz_server',
        cmd=sh(f'gz sim --verbose=1 -r -s {world_path}', f'{log}/gz_server.log', gz_env))
    actions.append(gz_server)
    # the whole demo is pointless without the simulator: stop everything if it dies
    actions.append(RegisterEventHandler(OnProcessExit(
        target_action=gz_server,
        on_exit=[LogInfo(msg='[drd] gz server exited, shutting down'),
                 EmitEvent(event=Shutdown(reason='gz server exited'))])))
    if gui:
        cfg = gui_config(log, site['gui_camera']) if site else None
        gui_cmd = f'gz sim -g --gui-config {cfg}' if cfg else 'gz sim -g'
        actions.append(TimerAction(period=2.0, actions=[ExecuteProcess(
            name='gz_gui', cmd=sh(gui_cmd, f'{log}/gz_gui.log', gz_env))]))

    for i in range(n):
        x, y, yaw = site_mod.spawn_pose(site, i, spawn, spacing if spawn == 'row' else None)
        env = {
            'PX4_SYS_AUTOSTART': AIRFRAME,
            'PX4_SIM_MODEL': f'gz_{model}',
            'PX4_GZ_STANDALONE': '1',  # we started Gazebo ourselves
            'PX4_GZ_WORLD': world,
            'PX4_GZ_MODEL_POSE': f'{x:.3f},{y:.3f},{SPAWN_Z},0,0,{yaw:.4f}',
            'PX4_PARAM_SENS_EN_MAGSIM': '1',  # PX4 simulates the magnetometer (WMM + truth)
        }
        px4 = [ExecuteProcess(
            name=f'px4_{i}', cwd=PX4_DIR, additional_env=env,
            # gz_env.sh exports PX4_GZ_MODELS, which PX4 needs to spawn the model
            cmd=sh(f'{PX4_BIN} -d -i {i}', f'{log}/px4_{i}.log', gz_env))]
        if not qgc:
            # PX4_PARAM_NAV_DLL_ACT=0 does not stick: 0 is the compiled default, so PX4 does not
            # store it, and airframe 4001 then raises the default to 2. Set it once startup is done.
            px4_log = f'{log}/px4_{i}.log'
            px4.append(ExecuteProcess(name=f'px4_{i}_no_gcs', cmd=['bash', '-c',
                f'for k in $(seq 120); do grep -q "Startup script returned" {px4_log} && '
                f'exec {PX4_BIN}-param --instance {i} set NAV_DLL_ACT 0; sleep 0.5; done; '
                f'echo "px4_{i} did not finish startup" >&2; exit 1']))
        actions.append(TimerAction(period=3.0 + i * float(arg['px4_stagger']), actions=px4))

    # sim clock + gimbal camera images, Gazebo -> ROS 2 (cameras lazy: only while subscribed)
    bridge_cfg = f'{log}/bridge.yaml'
    cameras = []
    with open(bridge_cfg, 'w') as f:
        f.write('- ros_topic_name: "/clock"\n'
                '  gz_topic_name: "/clock"\n'
                '  ros_type_name: "rosgraph_msgs/msg/Clock"\n'
                '  gz_type_name: "gz.msgs.Clock"\n'
                '  direction: GZ_TO_ROS\n')
        for i in range(n):
            role = 'master' if i == 0 else 'slave'
            ros_topic = f'/drd/drone{i}/camera/image'
            cameras.append((f'drone{i} camera ({role})', ros_topic))
            f.write(
                f'- ros_topic_name: "{ros_topic}"\n'
                f'  gz_topic_name: "/world/{world}/model/{model}_{i}/link/camera_link/sensor/camera/image"\n'
                f'  ros_type_name: "sensor_msgs/msg/Image"\n'
                f'  gz_type_name: "gz.msgs.Image"\n'
                f'  direction: GZ_TO_ROS\n'
                f'  lazy: true\n')
    actions.append(Node(
        package='ros_gz_bridge', executable='parameter_bridge', name='camera_bridge',
        parameters=[{'config_file': bridge_cfg}], output='log'))

    scale = float(site['marker_scale']) if site else 1.0
    actions.append(Node(
        package='drd_viz', executable='vehicle_viz', name='vehicle_viz', output='screen',
        parameters=[{
            'use_sim_time': True, 'n': n, 'origin_lat': origin[0], 'origin_lon': origin[1], 'origin_alt': origin[2],
            'mesh': f'file://{PX4_MODELS}/x500_base/meshes/NXP-HGD-CF.dae',
            'marker_scale': scale,
        }]))
    if site:
        actions.append(Node(package='drd_viz', executable='site_viz', name='site_viz',
                            output='screen', parameters=[{'use_sim_time': True, 'site': site_path,
                                                          'patrol': arg['patrol'] == 'true'}]))
    target = arg['target'] != 'none'
    if target:
        actions.append(Node(
            package='drd_target', executable='target', name='target', output='screen',
            parameters=[{'use_sim_time': True, 'trajectory': arg['target'], 'world': world,
                         'start_delay': float(arg['target_delay']), 'marker_scale': scale}]))

    stack = site is not None and arg['stack'] == 'true'
    if stack:
        common = {'use_sim_time': True, 'n': n}
        if arg['radar'] == 'true':
            actions.append(Node(package='drd_sensors', executable='radar_emulator', name='radar_emulator',
                                output='screen', parameters=[{'use_sim_time': True, 'site': site_path,
                                                              'seed': int(arg['seed'])}]))
        actions.append(Node(package='drd_sensors', executable='bearing_sensor', name='bearing_sensor',
                            output='screen', parameters=[{**common, 'world': world, 'model': model,
                                                          'gnss': arg['gnss'], 'seed': int(arg['seed'])}]))
        if arg['record'] == 'true':
            meta = {k: arg[k] for k in ('scenario', 'n', 'target', 'target_delay', 'radar', 'gnss', 'spread_deg',
                                        'patrol', 'fail_master_after', 'spawn', 'seed', 'image_lock',
                                        'reacquire_after') if k in arg}
            meta['fusion'] = {k: v for k, v in FUSION_LIVE.items() if v is not None}
            actions.append(Node(package='drd_sensors', executable='truth_recorder', name='truth_recorder',
                                output='screen', parameters=[{**common, 'world': world, 'model': model,
                                                              'out': f'{log}/record', 'site': site_path,
                                                              'gnss': arg['gnss'], 'seed': int(arg['seed']),
                                                              'meta': json.dumps(meta)}]))
        for i in range(n):   # master's fusion + a standby on every slave (S5)
            actions.append(Node(package='drd_fusion', executable='master_fusion',
                                name='master_fusion' if i == 0 else f'fusion_standby_{i}',
                                output='screen', parameters=[{**common, 'host': i, 'standby': i > 0}]))
        actions.append(Node(package='drd_control', executable='formation_ctrl', name='formation_ctrl',
                            output='screen', parameters=[{
                                **common, 'site': site_path, 'origin_lat': origin[0],
                                'origin_lon': origin[1], 'origin_alt': origin[2], 'spawn': spawn,
                                'auto_engage': arg['auto_engage'] == 'true',
                                'spread_deg': float(arg['spread_deg']),
                                'patrol': arg['patrol'] == 'true',
                                'fail_master_after': float(arg['fail_master_after']),
                                'image_lock': arg['image_lock'] == 'true',
                                'reacquire_after': float(arg['reacquire_after'])}]))
        actions.append(Node(package='drd_viz', executable='fusion_viz', name='fusion_viz',
                            output='screen', parameters=[{**common, 'site': site_path,
                                                          'marker_scale': scale}]))

    if rviz:
        rviz_file = f'{log}/drd.rviz'
        with open(rviz_file, 'w') as f:
            if site:
                f.write(rviz_config.build(cameras, view=site['rviz_view'], site=True, target=target,
                                          localization=stack))
            else:
                f.write(rviz_config.build(cameras, focal_point=(0.0, (n - 1) * spacing / 2, 0.0),
                                          target=target))
        actions.append(Node(package='rviz2', executable='rviz2', name='rviz2',
                            arguments=['-d', rviz_file], parameters=[{'use_sim_time': True}],
                            output='log'))

    if qgc:
        # QGC ignores SIGINT/SIGTERM; do not wait 15 s for it on shutdown
        actions.append(ExecuteProcess(name='qgc', cmd=sh(arg['qgc_path'], f'{log}/qgc.log'),
                                      sigterm_timeout='1', sigkill_timeout='1'))

    return actions


def generate_launch_description():
    return LaunchDescription(
        [DeclareLaunchArgument(k, default_value=v, description=d) for k, v, d in ARGS]
        + [OpaqueFunction(function=setup)])
