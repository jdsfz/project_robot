"""Passive, single-robot Gazebo timing recorder. Run with a fresh existing OUT directory.

Wait for OUT/ready, run the trial, then touch OUT/stop. All timing in seconds
unless labelled ms. CPU is summed over matching process identities, 100% per core.
Age is relative to the local simulated clock and can be negative. This is not a
measurement of detector execution time. No ROS message bodies or credentials saved.
"""
from collections import Counter, defaultdict
import json
import math
import os
from pathlib import Path
import sys
import time


def stats(series):
    data = sorted(series)
    if not data:
        return dict(n=0, p95=None, max=None)
    return dict(n=len(data), p95=round(data[math.ceil(.95 * len(data)) - 1], 4),
                max=round(data[-1], 4))


def summarize(rows):
    counts, previous, gaps, ages = Counter(), {}, defaultdict(list), defaultdict(list)
    rejected_stamps = Counter()
    sim_gaps, previous_sim = defaultdict(list), {}
    statuses, sessions, matched = Counter(), set(), []
    active, cancel = set(), {}
    rtfs, cpu, rss = [], [], []
    last = None
    for row in rows:
        kind, now, sim = row['kind'], row['mono'], row['sim']
        counts[kind] += 1
        if kind in previous:
            gaps[kind].append((now - previous[kind]) * 1000)
        previous[kind] = now
        if kind in previous_sim and sim >= previous_sim[kind] > 0:
            sim_gaps[kind].append((sim - previous_sim[kind]) * 1000)
        previous_sim[kind] = sim
        if sim > 0 and row.get('stamp', 0) > 0:
            # A short Gazebo session and epoch timestamps use different time bases.
            if (sim >= 1e9) != (row['stamp'] >= 1e9):
                rejected_stamps[kind] += 1
            else:
                ages[kind].append((sim - row['stamp']) * 1000)
        if kind == 'observations':
            statuses[row['status']] += 1
            sessions.add(row['session'])
        elif kind == 'resources':
            if row['cpu'] is not None:
                cpu.append(row['cpu'])
            if row['processes']:
                rss.append(row['rss'])
            if last and last[1] > 0 and sim >= last[1] and now > last[0]:
                rtfs.append((sim - last[1]) / (now - last[0]))
            last = now, sim
        elif kind == 'nav':
            goal, code = row['goal'], row['code']
            if code in (1, 2):
                active.add(goal)
            elif code == 3 and goal in active and goal not in cancel:
                cancel[goal] = now
            elif code in (4, 5, 6):
                active.discard(goal)
                if code != 5:
                    cancel.pop(goal, None)
        elif kind == 'odom':
            if row['speed'] < .01 and abs(row['turn']) < .02:
                for goal, start in list(cancel.items()):
                    if now - start <= 10:
                        matched.append(dict(goal=goal, wall_ms=round((now - start) * 1000, 2)))
                    del cancel[goal]
    return dict(counts=counts, wall_gap_ms={k: stats(gaps[k]) for k in counts},
                sim_gap_ms={k: stats(sim_gaps[k]) for k in counts},
                tail_silence_ms={k: round((now - t) * 1000, 2) for k, t in previous.items()},
                rejected_clock_stamps=rejected_stamps,
                sim_age_ms={k: stats(v) for k, v in ages.items()},
                observation_status=statuses, sessions=sorted(sessions),
                rtf={**stats(rtfs), 'min': min(rtfs, default=None),
                     'mean': sum(rtfs) / len(rtfs) if rtfs else None},
                cpu_pct_cores=stats(cpu), rss_mib_sum=stats(rss),
                canceling_to_first_quiet_odom=matched)


def resources(previous, now):
    """Read only processes launched with this ROS domain AND Gazebo partition."""
    import psutil
    domain, partition = os.environ['ROS_DOMAIN_ID'], os.environ['GZ_PARTITION']
    current, rss, cpu, by_name = {}, 0, [], Counter()
    for proc in psutil.process_iter():
        try:
            if proc.pid == os.getpid():
                continue
            environ = proc.environ()
            if environ.get('ROS_DOMAIN_ID') != domain or environ.get('GZ_PARTITION') != partition:
                continue
            key = proc.pid, proc.create_time()
            times = proc.cpu_times()
            total = times.user + times.system
            memory = proc.memory_info().rss
            # Short name only: never the command line, PID or path. Test doubles may lack it.
            name = os.path.basename(proc.name()) if hasattr(proc, 'name') else None
            rss += memory
            if name:
                by_name[name] += memory
            current[key] = now, total
            if key in previous:
                timestamp, used = previous[key]
                cpu.append(100 * (total - used) / (now - timestamp))
        except (psutil.Error, OSError):
            continue
    fields = dict(processes=len(current), cpu=round(sum(cpu), 3) if cpu else None,
                  rss=round(rss / 2**20, 3))
    if by_name:
        fields['rss_by_name'] = {k: round(v / 2**20, 3) for k, v in sorted(by_name.items())}
    return current, fields


def main(out):
    from p2_guard import isolated
    if not isolated(os.environ) or not out.is_dir() or any(
            (out / name).exists() for name in ('ready', 'stop', 'metrics.json', 'metrics.jsonl')):
        raise SystemExit('Use fresh output and localhost Gazebo only')
    from action_msgs.msg import GoalStatusArray
    from nav_msgs.msg import Odometry
    from project_robot_interfaces.msg import RobotStatus, TargetObservationArray
    import rclpy
    from rclpy.parameter import Parameter
    from rclpy.qos import qos_profile_sensor_data as qos
    from sensor_msgs.msg import Image
    from std_msgs.msg import String
    from tf2_msgs.msg import TFMessage
    rclpy.init(args=[])
    node = rclpy.create_node('p2_metrics', parameter_overrides=[Parameter('use_sim_time', value=True)])
    raw = out / 'metrics.jsonl'
    try:
        with raw.open('x') as log:
            def record(kind, msg=None, **fields):
                if msg is not None:
                    stamp = msg.header.stamp
                    fields['stamp'] = stamp.sec + stamp.nanosec * 1e-9
                row = dict(kind=kind, mono=time.monotonic(),
                           sim=node.get_clock().now().nanoseconds * 1e-9, **fields)
                log.write(json.dumps(row, allow_nan=False) + '\n')

            def transforms(msg):
                for tf in msg.transforms:
                    record('tf:' + tf.header.frame_id + '->' + tf.child_frame_id, tf)

            def status(msg):
                for item in msg.status_list:
                    record('nav', goal=bytes(item.goal_info.goal_id.uuid).hex(), code=item.status)

            def odometry(msg):
                v = msg.twist.twist
                record('odom', msg, speed=math.hypot(v.linear.x, v.linear.y), turn=v.angular.z)

            def observe(msg, kind):
                record(kind, msg, status=msg.source_status, session=msg.session_id)

            sub = node.create_subscription
            sub(Image, '/cctv/image_raw', lambda m: record('raw', m), 3)  # reliable bridge
            sub(TargetObservationArray, '/perception/cctv/observations',
                lambda m: observe(m, 'observations'), qos)
            sub(TargetObservationArray, '/p1/fixed', lambda m: observe(m, 'forwarded'), qos)
            sub(String, '/mission/heartbeat', lambda m: record('heartbeat'), qos)
            sub(RobotStatus, '/robot/status', lambda m: record('robot', m, nav=m.nav_state), qos)
            sub(TFMessage, '/tf', transforms, qos)
            sub(Odometry, '/odom', odometry, qos)
            sub(GoalStatusArray, '/navigate_to_pose/_action/status', status, qos)
            previous, due = {}, 0
            (out / 'ready').touch()
            while rclpy.ok() and not (out / 'stop').exists():
                rclpy.spin_once(node, timeout_sec=.1)
                now = time.monotonic()
                if now >= due:
                    previous, fields = resources(previous, now)
                    record('resources', **fields)
                    log.flush()
                    due = now + 1
            record('end')
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    with raw.open() as log:
        summary = summarize(json.loads(line) for line in log)
    (out / 'metrics.json').write_text(json.dumps(summary, indent=2, allow_nan=False) + '\n')
    return 0 if all(summary['counts'][k] for k in ('raw', 'observations', 'odom')) else 1


if __name__ == '__main__':
    sys.exit(main(Path(sys.argv[1])))
