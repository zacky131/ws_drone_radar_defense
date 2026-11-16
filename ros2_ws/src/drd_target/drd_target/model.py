"""SDF of the hostile target: a small quadrotor, 0.35 m tip to tip (slide 10), dark grey.

The model is moved kinematically (set_pose every step): no collisions, no gravity. A translucent
red halo marks it in the Gazebo GUI; its visibility flag is masked out of the drones' gimbal
cameras (drd_world/models.py), so the cameras see only the 0.35 m airframe.
"""

import math

from drd_world.models import GUI_ONLY

SPAN = 0.35       # m, prop tip to prop tip across the diagonal
PROP_R = 0.05     # m
ARM = SPAN / 2 - PROP_R   # m, centre to motor


def sdf(name, halo_radius=2.5):
    body = '<ambient>0.08 0.08 0.09 1</ambient><diffuse>0.12 0.12 0.13 1</diffuse>'
    visuals = [
        f'<visual name="body"><geometry><box><size>0.10 0.06 0.04</size></box></geometry>'
        f'<material>{body}</material></visual>']
    for k, (sx, sy) in enumerate(((1, 1), (-1, 1), (-1, -1), (1, -1))):
        x, y = sx * ARM / 2 ** 0.5, sy * ARM / 2 ** 0.5
        yaw = math.atan2(y, x)
        visuals.append(
            f'<visual name="arm{k}"><pose>{x / 2:.4f} {y / 2:.4f} 0 0 0 {yaw:.4f}</pose>'
            f'<geometry><box><size>{ARM:.4f} 0.015 0.01</size></box></geometry>'
            f'<material>{body}</material></visual>')
        visuals.append(
            f'<visual name="motor{k}"><pose>{x:.4f} {y:.4f} 0.012 0 0 0</pose>'
            f'<geometry><cylinder><radius>0.012</radius><length>0.025</length></cylinder></geometry>'
            f'<material>{body}</material></visual>')
        visuals.append(
            f'<visual name="prop{k}"><pose>{x:.4f} {y:.4f} 0.027 0 0 0</pose>'
            f'<geometry><cylinder><radius>{PROP_R}</radius><length>0.003</length></cylinder></geometry>'
            f'<material><ambient>0.2 0.2 0.2 0.6</ambient><diffuse>0.25 0.25 0.25 0.6</diffuse>'
            f'</material><transparency>0.4</transparency></visual>')
    visuals.append(
        f'<visual name="halo"><visibility_flags>{GUI_ONLY}</visibility_flags>'
        f'<cast_shadows>false</cast_shadows><transparency>0.55</transparency>'
        f'<geometry><sphere><radius>{halo_radius}</radius></sphere></geometry>'
        f'<material><ambient>1 0.1 0.1 1</ambient><diffuse>1 0.1 0.1 1</diffuse>'
        f'<emissive>0.8 0.05 0.05 1</emissive></material></visual>')
    return (f"<?xml version='1.0'?><sdf version='1.9'><model name='{name}'>"
            f"<link name='base_link'><gravity>false</gravity>"
            f"<inertial><mass>0.6</mass><inertia><ixx>0.004</ixx><iyy>0.004</iyy><izz>0.007</izz>"
            f"</inertia></inertial>{''.join(visuals)}</link></model></sdf>")
