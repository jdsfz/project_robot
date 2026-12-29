"""P2 classroom localization sensitivity. Subscribe only, replay errors in memory.

The P0 launch starts sim_truth_localizer with 500 ms transform_tolerance.
Match corrections by source timestamp, never by callback order. This measures
the effect of correction, not independent ground truth or Nav2 fault recovery.
"""
import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import sys
import time

from p2_guard import isolated
from robot_mission.onboard_control import AT_BASE_RADIUS_M, at_base

BASE = (-1.6, 2.9)
LEAD_NS = 500_000_000
DELAY_NS = 750_000_000
OFFSET_M = 0.30


def rotate(x, y, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return c*x - s*y, s*x + c*y


def transform(tf, point):
    x, y = rotate(*point, tf[2])
    return tf[0] + x, tf[1] + y


def grid(point, origin, resolution):
    x, y = rotate(point[0] - origin[0], point[1] - origin[1], -origin[2])
    return x / resolution, y / resolution


def replay(sample, origin, resolution):
    """Inject each error separately, keeping the other measurements fixed."""
    xy, tf = sample['odom_xy'], sample['map_odom']
    nominal = transform(tf, xy)
    biased = transform(tf, (xy[0] + OFFSET_M, xy[1]))
    shifted = (origin[0] + OFFSET_M, origin[1], origin[2])
    fixed = transform((*BASE, 0.0), xy)
    before = grid(nominal, origin, resolution)
    after = grid(nominal, shifted, resolution)
    margin_ns = sample['tf_ns'] - sample['odom_ns']
    return dict(
        corrected_xy=nominal, fixed_xy=fixed, fixed_difference_m=math.dist(nominal, fixed),
        at_base=at_base(nominal, BASE), biased_at_base=at_base(biased, BASE),
        biased_xy=biased, odom_effect_m=math.dist(nominal, biased),
        nominal_grid=before, shifted_grid=after, origin_effect_cells=math.dist(before, after),
        tf_margin_ms=margin_ns / 1e6, delayed_margin_ms=(margin_ns - DELAY_NS) / 1e6,
        delayed_tf_covers_query=margin_ns >= DELAY_NS)


def summarize(odometry, transforms, map_info, publishers):
    stamps = sorted(t for t in odometry if t + LEAD_NS in transforms)
    active = 'sim_truth_localizer' in publishers
    report = dict(
        scope='P0 classroom, passive ROS inputs and offline single-error replay only',
        truth_localizer_enabled=active, tf_publishers=sorted(publishers),
        truth_freshness='unverified', odometry_samples=len(odometry),
        transforms=len(transforms), matched=len(stamps), map=map_info, passed=False,
        settings=dict(base_xy=BASE, base_radius_m=AT_BASE_RADIUS_M, odom_x_bias_m=OFFSET_M,
                      origin_x_bias_m=OFFSET_M, tf_lead_ms=LEAD_NS / 1e6,
                      simulated_tf_delay_ms=DELAY_NS / 1e6))
    if not active or len(stamps) < 2 or not map_info:
        report['error'] = 'Need sim_truth_localizer, map and two matching odometry/TF samples'
        return report
    origin, resolution = map_info['origin'], map_info['resolution']
    if resolution <= 0 or not all(map(math.isfinite, (*origin, resolution))):
        raise ValueError('Invalid map metadata')
    peak = None
    flips = 0
    for stamp in stamps:
        sample = dict(odom_ns=stamp, tf_ns=stamp + LEAD_NS, odom_xy=odometry[stamp],
                      map_odom=transforms[stamp + LEAD_NS])
        result = replay(sample, origin, resolution)
        flips += int(result['at_base'] != result['biased_at_base'])
        if peak is None or result['fixed_difference_m'] > peak['result']['fixed_difference_m']:
            peak = dict(sample=sample, result=result)
    report.update(peak=peak, at_base_disagreements=flips,
                  simulated_duration_s=(stamps[-1] - stamps[0]) / 1e9)
    r = peak['result']
    report['passed'] = (math.isclose(r['odom_effect_m'], OFFSET_M)
                        and math.isclose(r['origin_effect_cells'] * resolution, OFFSET_M)
                        and not r['delayed_tf_covers_query'])
    return report


def planar(p, q):
    yaw = math.atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2 * (q.y*q.y + q.z*q.z))
    return p.x, p.y, yaw


def stamp_ns(header):
    return header.stamp.sec * 10**9 + header.stamp.nanosec


def collect(node, seconds):
    import rclpy
    from nav_msgs.msg import OccupancyGrid, Odometry
    from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
    from tf2_msgs.msg import TFMessage

    odometry, transforms, info = {}, {}, {}

    def on_map(msg):
        meta = msg.info
        if (msg.header.frame_id == 'map' and len(msg.data) == meta.width * meta.height
                and len(msg.data) > 0):
            info.update(origin=planar(meta.origin.position, meta.origin.orientation),
                        resolution=meta.resolution, width=meta.width, height=meta.height,
                        data_sha256=hashlib.sha256(bytes(msg.data)).hexdigest())

    def on_odom(msg):
        if msg.header.frame_id == 'odom':
            pos = msg.pose.pose.position
            odometry[stamp_ns(msg.header)] = (pos.x, pos.y)

    def on_tf(msg):
        for t in msg.transforms:
            if t.header.frame_id == 'map' and t.child_frame_id == 'odom':
                transforms[stamp_ns(t.header)] = planar(t.transform.translation, t.transform.rotation)

    node.create_subscription(OccupancyGrid, '/map', on_map,
                             QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    node.create_subscription(Odometry, '/odom', on_odom, qos_profile_sensor_data)
    node.create_subscription(TFMessage, '/tf', on_tf, qos_profile_sensor_data)
    deadline = time.monotonic() + 12
    started = False
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
        if not started and odometry and transforms and info:
            started = True
            deadline = time.monotonic() + seconds
    publishers = {p.node_name for p in node.get_publishers_info_by_topic('/tf')}
    return summarize(odometry, transforms, info, publishers)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('out', type=Path)
    parser.add_argument('--seconds', type=float, default=6)
    args = parser.parse_args()
    if not isolated(os.environ) or not 0 < args.seconds <= 600:
        parser.error('Use localhost Gazebo and 0 < seconds <= 600')
    import rclpy
    rclpy.init(args=[])
    node = rclpy.create_node('p2_geometry', enable_rosout=False, start_parameter_services=False)
    try:
        report = collect(node, args.seconds)
        data = json.dumps(report, indent=2, allow_nan=False)
        with (args.out / 'geometry.json').open('x') as output:
            print(data, file=output)
        print(data)
        return 0 if report['passed'] else 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    sys.exit(main())
