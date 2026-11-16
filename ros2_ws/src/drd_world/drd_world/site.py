"""Load the demo site description (config/site.yaml)."""

import math
import os
import random

import yaml


def default_path():
    from ament_index_python.packages import get_package_share_directory
    return os.path.join(get_package_share_directory('drd_world'), 'config', 'site.yaml')


def load(path=None):
    with open(path or default_path()) as f:
        return yaml.safe_load(f)


def origin(site):
    o = site['origin']
    return (o['lat'], o['lon'], o['alt'])


def dock_pose(site, i):
    """ENU spawn pose (x, y, yaw) of dock i; the drone faces away from the asset."""
    docks = site['docks']
    if i >= len(docks):
        raise ValueError(f'site has {len(docks)} docks, cannot place drone {i}')
    x, y = docks[i]['position']
    return x, y, math.atan2(y, x)


def spawn_pose(site, i, mode='docks', spacing=None):
    """ENU spawn pose (x, y, yaw) of drone i, which is also its landing pad.

    docks: dock i. cluster: all next to dock 0, `spacing` (6 m) apart, perpendicular to the
    asset direction (co-located launch, S3). row: along +y from the origin, `spacing` (3 m)
    apart (non-site worlds)."""
    if mode == 'docks':
        return dock_pose(site, i)
    if mode == 'cluster':
        x, y, yaw = dock_pose(site, 0)
        s = 6.0 if spacing is None else spacing
        return x - math.sin(yaw) * i * s, y + math.cos(yaw) * i * s, yaw
    if mode == 'row':
        return 0.0, i * (3.0 if spacing is None else spacing), 0.0
    raise ValueError(f'unknown spawn mode "{mode}" (docks, cluster or row)')


def patrol_arc(site, segs=48):
    """Points (x, y, z) of the master's patrol arc (radar-free configuration)."""
    p = site['patrol']
    c, half = math.radians(p['bearing_deg']), math.radians(p['arc_deg']) / 2
    return [(p['radius'] * math.cos(a), p['radius'] * math.sin(a), float(p['altitude']))
            for a in (c - half + 2 * half * k / segs for k in range(segs + 1))]


def trees(site):
    """Reproducible tree list: (x, y, trunk height, crown radius)."""
    out = []
    for k, (cx, cy, radius, count) in enumerate(site.get('trees', [])):
        rng = random.Random(k)
        for _ in range(count):
            r = radius * math.sqrt(rng.random())
            a = rng.uniform(0, 2 * math.pi)
            out.append((cx + r * math.cos(a), cy + r * math.sin(a),
                        rng.uniform(3.0, 6.0), rng.uniform(2.0, 4.0)))
    return out
