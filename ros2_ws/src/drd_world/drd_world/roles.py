"""Shared role state.

The master is the drone whose fusion is publishing /drd/fusion/estimate (TargetEstimate.host):
when it goes silent, a slave's standby fusion takes over (S5). Failed drones are listed on
/drd/failed (std_msgs/String, JSON list of drone indices, latched)."""

import json

from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

FAILED_TOPIC = '/drd/failed'
MISSION_TOPIC = '/drd/mission'


def latched():
    return QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                      reliability=ReliabilityPolicy.RELIABLE)


def failed_set(msg):
    return set(json.loads(msg.data or '[]'))
