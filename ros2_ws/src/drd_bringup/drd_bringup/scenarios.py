"""Demo scenarios (config/scenarios.yaml): named sets of sim.launch.py arguments."""

import os

import yaml


def default_path():
    from ament_index_python.packages import get_package_share_directory
    return os.path.join(get_package_share_directory('drd_bringup'), 'config', 'scenarios.yaml')


def load(path=None):
    with open(path or default_path()) as f:
        return yaml.safe_load(f)


def launch_value(v):
    """YAML value -> launch argument string (booleans as true/false)."""
    return str(v).lower() if isinstance(v, bool) else str(v)
