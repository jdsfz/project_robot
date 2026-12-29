"""Reject ambiguous/default domains before any P2 Gazebo action."""
from p1_telemetry import isolated as local_gazebo


def isolated(env):
    domain = env.get('ROS_DOMAIN_ID', '')
    return (local_gazebo(env) and domain.isascii() and domain.isdecimal()
            and 1 <= len(domain) <= 3 and 1 <= int(domain) <= 232)
