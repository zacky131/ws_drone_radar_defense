"""Build the RViz2 config at launch time, so it has one camera panel per drone."""

import yaml


def _topic(name, reliability='Reliable', durability='Volatile'):
    return {'Value': name, 'Depth': 5, 'Durability Policy': durability,
            'History Policy': 'Keep Last', 'Reliability Policy': reliability}


def _grid(name, cell, count, alpha):
    return {
        'Class': 'rviz_default_plugins/Grid', 'Name': name, 'Enabled': True, 'Value': True,
        'Cell Size': cell, 'Plane Cell Count': count, 'Normal Cell Count': 0,
        'Color': '160; 160; 164', 'Alpha': alpha, 'Plane': 'XY',
        'Line Style': {'Value': 'Lines', 'Line Width': 0.03},
        'Offset': {'X': 0, 'Y': 0, 'Z': 0}, 'Reference Frame': '<Fixed Frame>',
    }


def build(cameras, focal_point=(0.0, 0.0, 0.0), view=None, site=False, target=False,
          localization=False, map_frame='map'):
    """cameras: list of (display name, image topic); view: orbit distance/pitch/yaw;
    site: also show the static site markers (/drd/site, latched); target: the hostile target;
    localization: bearing rays, fused estimate, radar (/drd/fusion/markers)."""
    view = view or {'distance': 22, 'pitch': 0.55, 'yaw': 3.6}
    grids = [_grid('Grid 10 m', 10, 60, 0.3), _grid('Grid 100 m', 100, 60, 0.5)] if site else \
        [_grid('Grid 1 m', 1, 60, 0.25), _grid('Grid 10 m', 10, 100, 0.5)]
    displays = grids + [
        {
            'Class': 'rviz_default_plugins/TF', 'Name': 'TF', 'Enabled': True, 'Value': True,
            'Show Names': True, 'Show Axes': True, 'Show Arrows': False,
            'Marker Scale': 1, 'Frame Timeout': 15,
        },
        {
            'Class': 'rviz_default_plugins/MarkerArray', 'Name': 'Vehicles', 'Enabled': True,
            'Value': True, 'Topic': _topic('/drd/vehicles'),
        },
    ]
    if site:
        displays.insert(len(grids), {
            'Class': 'rviz_default_plugins/MarkerArray', 'Name': 'Site', 'Enabled': True,
            'Value': True, 'Topic': _topic('/drd/site', durability='Transient Local'),
        })
    if target:
        displays.append({
            'Class': 'rviz_default_plugins/MarkerArray', 'Name': 'Target', 'Enabled': True,
            'Value': True, 'Topic': _topic('/drd/target'),
        })
    if localization:
        displays.append({
            'Class': 'rviz_default_plugins/MarkerArray', 'Name': 'Localization', 'Enabled': True,
            'Value': True, 'Topic': _topic('/drd/fusion/markers'),
        })
    for name, topic in cameras:
        displays.append({
            'Class': 'rviz_default_plugins/Image', 'Name': name, 'Enabled': True, 'Value': True,
            'Topic': _topic(topic, 'Best Effort'), 'Normalize Range': True,
        })

    config = {
        'Panels': [
            {'Class': 'rviz_common/Displays', 'Name': 'Displays', 'Help Height': 0},
            {'Class': 'rviz_common/Views', 'Name': 'Views'},
        ],
        'Visualization Manager': {
            'Class': '', 'Name': 'root', 'Enabled': True, 'Value': True,
            'Displays': displays,
            'Global Options': {
                'Background Color': '40; 44; 52', 'Fixed Frame': map_frame, 'Frame Rate': 30,
            },
            'Tools': [{'Class': f'rviz_default_plugins/{t}'}
                      for t in ('Interact', 'MoveCamera', 'Select', 'FocusCamera', 'Measure')],
            'Views': {
                'Current': {
                    'Class': 'rviz_default_plugins/Orbit', 'Name': 'Current View',
                    'Value': 'Orbit (rviz)', 'Target Frame': '<Fixed Frame>',
                    'Distance': view['distance'], 'Pitch': view['pitch'], 'Yaw': view['yaw'],
                    'Focal Point': dict(zip('XYZ', focal_point)),
                    'Near Clip Distance': 0.1, 'Invert Z Axis': False,
                    'Focal Shape Fixed Size': True, 'Focal Shape Size': 0.05,
                },
                'Saved': None,
            },
        },
        'Window Geometry': {
            'Width': 1600, 'Height': 1000,
            'Displays': {'collapsed': False}, 'Views': {'collapsed': True},
            'Hide Left Dock': False, 'Hide Right Dock': True,
        },
    }
    return yaml.safe_dump(config, sort_keys=False)
