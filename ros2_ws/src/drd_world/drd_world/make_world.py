"""Generate the Gazebo world SDF from site.yaml.

    ros2 run drd_world make_world [site.yaml] > drd_site.sdf

The world defines no world plugins, so Gazebo loads PX4's server.config systems
(physics, sensors, navsat, magnetometer, ...), exactly as for PX4's own worlds.
"""

import math
import sys

from drd_world import site as site_mod

GRASS = '0.36 0.48 0.26 1'
CONCRETE = '0.62 0.62 0.60 1'
ASPHALT = '0.22 0.22 0.23 1'
WALL = '0.78 0.76 0.70 1'
TANK = '0.85 0.86 0.88 1'
STEEL = '0.45 0.47 0.50 1'
TRUNK = '0.35 0.25 0.15 1'
CROWN = '0.16 0.34 0.14 1'
RADAR = '0.90 0.90 0.92 1'


def material(color):
    return f'<material><ambient>{color}</ambient><diffuse>{color}</diffuse></material>'


def shape(name, geometry, color, pose, collide=True):
    """A visual (and collision) element pair inside a link."""
    p = ' '.join(f'{v:g}' for v in pose)
    xml = (f'<visual name="{name}_v"><pose>{p}</pose><geometry>{geometry}</geometry>'
           f'{material(color)}</visual>')
    if collide:
        xml += f'<collision name="{name}_c"><pose>{p}</pose><geometry>{geometry}</geometry></collision>'
    return xml


def box(sx, sy, sz):
    return f'<box><size>{sx:g} {sy:g} {sz:g}</size></box>'


def cylinder(r, h):
    return f'<cylinder><radius>{r:g}</radius><length>{h:g}</length></cylinder>'


def sphere(r):
    return f'<sphere><radius>{r:g}</radius></sphere>'


def static_model(name, body, pose=(0, 0, 0, 0, 0, 0)):
    p = ' '.join(f'{v:g}' for v in pose)
    return (f'<model name="{name}"><static>true</static><pose>{p}</pose>'
            f'<link name="link">{body}</link></model>')


def inertial(mass, ixx, iyy, izz):
    return (f'<inertial><mass>{mass:g}</mass><inertia><ixx>{ixx:g}</ixx><iyy>{iyy:g}</iyy>'
            f'<izz>{izz:g}</izz><ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia></inertial>')


def asset(a):
    body = shape('apron', box(*a['pad'], 0.1), CONCRETE, (0, 0, 0.05, 0, 0, 0), collide=False)
    fx, fy, fh = a['fence']
    for k, (x, y, sx, sy) in enumerate([(0, fy / 2, fx, 0.2), (0, -fy / 2, fx, 0.2),
                                        (fx / 2, 0, 0.2, fy), (-fx / 2, 0, 0.2, fy)]):
        body += shape(f'fence{k}', box(sx, sy, fh), STEEL, (x, y, fh / 2, 0, 0, 0))
    for k, (x, y, sx, sy, h) in enumerate(a['buildings']):
        body += shape(f'building{k}', box(sx, sy, h), WALL, (x, y, h / 2, 0, 0, 0))
    for k, (x, y, r, h) in enumerate(a['tanks']):
        body += shape(f'tank{k}', cylinder(r, h), TANK, (x, y, h / 2, 0, 0, 0))
    x, y, h = a['mast']
    body += shape('mast', cylinder(0.4, h), STEEL, (x, y, h / 2, 0, 0, 0))
    body += shape('mast_top', box(1.5, 1.5, 1.0), STEEL, (x, y, h, 0, 0, 0))
    return static_model('protected_asset', body)


def radar(r):
    """Radar shelter + mast, with an antenna spun by a joint (visual cue only)."""
    x, y = r['position']
    h = r['mast_height']
    omega = 2 * math.pi / r['rotation_period']
    base = (shape('shelter', box(4, 3, 2.5), WALL, (3, 0, 1.25, 0, 0, 0))
            + shape('mast', cylinder(0.35, h), STEEL, (0, 0, h / 2, 0, 0, 0)))
    antenna = shape('antenna', box(0.3, 4.0, 1.4), RADAR, (0.25, 0, 0, 0, -0.25, 0), collide=False)
    return f'''<model name="radar">
  <pose>{x:g} {y:g} 0 0 0 0</pose>
  <link name="base">{inertial(500, 100, 100, 100)}{base}</link>
  <link name="antenna"><pose>0 0 {h + 0.8:g} 0 0 0</pose>{inertial(5, 1, 1, 1)}<gravity>false</gravity>{antenna}</link>
  <joint name="ground" type="fixed"><parent>world</parent><child>base</child></joint>
  <joint name="spin" type="revolute"><parent>base</parent><child>antenna</child>
    <axis><xyz>0 0 1</xyz><limit><lower>-1e16</lower><upper>1e16</upper></limit></axis></joint>
  <plugin filename="gz-sim-joint-controller-system" name="gz::sim::systems::JointController">
    <joint_name>spin</joint_name><initial_velocity>{omega:g}</initial_velocity></plugin>
</model>'''


def dock(d, yaw):
    x, y = d['position']
    station = shape('station', box(1.2, 0.8, 1.0), STEEL, (-3.5, 0, 0.5, 0, 0, 0))
    pad = f'''<include><name>dock_{d["name"]}_pad</name><uri>model://helipad</uri>
  <pose>{x:g} {y:g} 0.02 0 0 {yaw:g}</pose></include>'''
    return pad + static_model(f'dock_{d["name"]}', station, (x, y, 0, 0, 0, yaw))


def roads(rs):
    body = ''
    for k, (x0, y0, x1, y1, w) in enumerate(rs):
        length = math.hypot(x1 - x0, y1 - y0)
        yaw = math.atan2(y1 - y0, x1 - x0)
        body += shape(f'road{k}', box(length, w, 0.04), ASPHALT,
                      ((x0 + x1) / 2, (y0 + y1) / 2, 0.02, 0, 0, yaw), collide=False)
    return static_model('roads', body)


def tree_models(site):
    body = ''
    for k, (x, y, trunk, crown) in enumerate(site_mod.trees(site)):
        body += shape(f't{k}', cylinder(0.3, trunk), TRUNK, (x, y, trunk / 2, 0, 0, 0))
        body += shape(f'c{k}', sphere(crown), CROWN, (x, y, trunk + crown * 0.8, 0, 0, 0))
    return static_model('trees', body)


def build(site):
    o = site['origin']
    g = site['ground_size']
    docks = ''.join(dock(d, site_mod.dock_pose(site, i)[2]) for i, d in enumerate(site['docks']))
    return f'''<?xml version="1.0" encoding="UTF-8"?>
<!-- generated by drd_world/make_world.py from site.yaml: edit site.yaml, not this file -->
<sdf version="1.9">
<world name="{site['name']}">
  <physics type="ode">
    <max_step_size>0.004</max_step_size>
    <real_time_factor>1.0</real_time_factor>
    <real_time_update_rate>250</real_time_update_rate>
  </physics>
  <gravity>0 0 -9.8</gravity>
  <atmosphere type="adiabatic"/>
  <scene>
    <grid>false</grid>
    <ambient>0.5 0.5 0.5 1</ambient>
    <background>0.62 0.75 0.88 1</background>
    <sky></sky>
    <shadows>true</shadows>
  </scene>
  <spherical_coordinates>
    <surface_model>EARTH_WGS84</surface_model>
    <world_frame_orientation>ENU</world_frame_orientation>
    <latitude_deg>{o['lat']}</latitude_deg>
    <longitude_deg>{o['lon']}</longitude_deg>
    <elevation>{o['alt']}</elevation>
  </spherical_coordinates>
  <light name="sun" type="directional">
    <pose>0 0 500 0 0 0</pose>
    <cast_shadows>true</cast_shadows>
    <intensity>1</intensity>
    <direction>-0.4 0.5 -0.77</direction>
    <diffuse>0.95 0.93 0.88 1</diffuse>
    <specular>0.3 0.3 0.3 1</specular>
  </light>
  <model name="ground_plane"><static>true</static><link name="link">
    <collision name="collision"><geometry><plane><normal>0 0 1</normal><size>1 1</size></plane></geometry></collision>
    <visual name="visual"><geometry><plane><normal>0 0 1</normal><size>{g} {g}</size></plane></geometry>
      {material(GRASS)}</visual>
  </link></model>
  {asset(site['asset'])}
  {radar(site['radar'])}
  {docks}
  {roads(site.get('roads', []))}
  {tree_models(site)}
</world>
</sdf>
'''


def main():
    sys.stdout.write(build(site_mod.load(sys.argv[1] if len(sys.argv) > 1 else None)))


if __name__ == '__main__':
    main()
