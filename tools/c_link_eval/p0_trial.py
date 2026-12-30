"""Observe a single live Haiku mission on the local P0 classroom graph."""
import json
import math
import os
from pathlib import Path
import sys
import time

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from project_robot_interfaces.msg import RobotStatus
from PyQt5.QtGui import QImage, QPixmap
from PyQt5.QtWidgets import QApplication, QWidget, QLabel, QGridLayout
import rclpy
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from robot_mission.onboard_control import ros_local_only
from sensor_msgs.msg import Image
from std_msgs.msg import String, Bool
from std_srvs.srv import Trigger


def dispatch_ready(info):
    """The observer can see RobotStatus before the mission node receives its first heartbeat."""
    state = info.get('mission', {})
    return (state.get('phase') == 'idle' and state.get('a_ready') is True
            and bool(info.get('session')) and state.get('a_session') == info['session']
            and state.get('estop') == 'released' and info.get('decision', {}).get('at_base') is True)


class HeartbeatWindow:
    """Keep a new trial from approving while the previous C session is expiring."""

    def __init__(self):
        self.session = None
        self.last = self.first = self.seq = 0

    def observe(self, text, now):
        parts = text.split()
        if len(parts) != 2 or not parts[1].isdecimal() or len(parts[1]) > 20:
            self.session = None
            return
        session, seq = parts[0], int(parts[1])
        if session != self.session or seq <= self.seq or now - self.last > 0.5:
            self.first = now
        self.session, self.seq, self.last = session, seq, now

    def ready(self, now):
        return bool(self.session and self.last - self.first >= 1.2 and now - self.last <= 0.5)


def main():
    if (not ros_local_only(os.environ) or os.getenv('GZ_IP') != '127.0.0.1'
            or not os.getenv('GZ_PARTITION') or os.getenv('ROS_DOMAIN_ID', '0') == '0'):
        sys.exit('Local simulation only')
    out = Path(sys.argv[1])
    mode = sys.argv[2] if len(sys.argv) > 2 else 'normal'
    from p0_faults import MODES, Probe
    if mode == 'wall' and os.getenv('P2_GAZEBO') == '1' and sys.argv[3:4] == ['return']:
        MODES = set(MODES) | {'wall'}
    return_fault = (mode in ('reject', 'missing') and os.getenv('P2_GAZEBO') == '1'
                    and sys.argv[3:4] == ['return'])
    if return_fault:
        MODES = set(MODES) | {mode}
    recovery = (mode == 'p1_delivery' and os.getenv('P2_GAZEBO') == '1'
                and out.parent.parent.name == 'recovery')
    p1 = mode in ('p1_delivery', 'p1_low', 'p1_critical')
    if not p1 and mode not in MODES and mode not in ('normal', 'internet', 'link_up', 'camera_up', 'both'):
        sys.exit('unknown scenario')
    os.environ['QT_QPA_PLATFORM'] = 'offscreen'
    app = QApplication([])
    window = QWidget()
    layout = QGridLayout(window)
    window.setStyleSheet('QWidget{background:#102132;color:#e9f5ff;font:18px monospace;}')
    title, footer = QLabel(), QLabel()
    layout.addWidget(title, 0, 0, 1, 2)
    layout.addWidget(footer, 3, 0, 1, 2)
    images, sampled = {}, {}
    rclpy.init(args=[])
    node = rclpy.create_node('p0_trial', parameter_overrides=[Parameter('use_sim_time', value=True)])
    info = {}
    beats = HeartbeatWindow()
    node.create_subscription(String, '/mission/heartbeat',
                             lambda msg: beats.observe(msg.data, time.monotonic()), 10)

    if os.getenv('P2_FIXED_ODOM') == '1':
        from gz.msgs10.pose_v_pb2 import Pose_V
        from gz.transport13 import Node as GzNode
        gz = GzNode()

        def truth(msg):
            for pose in msg.pose:
                if pose.name == 'raspbot':
                    info['truth'] = [pose.position.x, pose.position.y, time.monotonic()]
                    break

        if not gz.subscribe(Pose_V, '/world/classroom/pose/info', truth):
            raise RuntimeError('missing independent Gazebo pose')

    def image(msg, idx):
        if msg.encoding == 'rgb8' and time.monotonic() - sampled.get(idx, 0) > .2:
            sampled[idx] = time.monotonic()
            images[idx] = QImage(bytes(msg.data), msg.width, msg.height, msg.step,
                                 QImage.Format_RGB888).copy()

    for index, topic in enumerate(('/cctv/image_raw', '/camera/image_raw')):
        layout.addWidget(QLabel(topic), 1, index)
        node.create_subscription(Image, topic, lambda m, i=index: image(m, i),
                                 qos_profile_sensor_data)
    for key, topic in [('decision', '/p0/decision'), ('mission', '/mission_demo/mission_state')]:
        node.create_subscription(String, topic, lambda m, k=key: info.update({k: json.loads(m.data)}), 10)

    def status(msg):
        pos = msg.pose.position
        info.update(x=round(pos.x, 3), y=round(pos.y, 3), valid=msg.pose_valid,
                    session=msg.session, nav=msg.nav_state, goal=msg.goal_id, status_time=time.monotonic())

    node.create_subscription(RobotStatus, '/robot/status', status, qos_profile_sensor_data)
    node.create_subscription(Odometry, '/odom',
                             lambda m: info.update(speed=round(math.hypot(m.twist.twist.linear.x,
                                                                         m.twist.twist.linear.y), 5),
                                                   turn=round(m.twist.twist.angular.z, 5),
                                                   odom_time=time.monotonic()),
                             qos_profile_sensor_data)
    node.create_subscription(Twist, '/cmd_vel_safe',
                             lambda m: info.update(v=round(m.linear.x, 4), w=round(m.angular.z, 4),
                                                   velocity_time=time.monotonic()),
                             qos_profile_sensor_data)
    clients = {k: node.create_client(Trigger, '/mission_demo/' + k)
               for k in ('approve', 'cancel', 'receive')}
    faults = {k: node.create_publisher(Bool, '/p0/' + k, 10)
              for k in ('internet', 'link_up', 'camera_up', 'api_up', 'rearm',
                         'cmd_up', 'sensor_up', 'heartbeat_up', 'nav_ready')}

    def decision():
        return info.get('decision', {})

    def model_ready():
        d = decision()
        if os.getenv("P2_SIM_DECISION") == "1":
            return d.get("model") == "simulated" and d.get("api") == "proceed"
        if os.getenv('P0_LOCAL_LLM') == '1':
            if d.get('local_backend') != 'llama.cpp' or d.get('local') != 'proceed':
                return False
            if os.getenv('P0_HAIKU') != '1':
                return (d.get('model') == 'local-only' and d.get('api') == 'unavailable'
                        and d.get('reason', '').startswith('local '))
        return d.get('model') == 'claude-haiku-5-5' and d.get('api') == 'proceed'

    def phase():
        return info.get('mission', {}).get('phase')

    def record(label):
        d = decision()
        row = {k: v for k, v in info.items() if k not in ('decision', 'mission')}
        row.update(dispatch_ready=dispatch_ready(info), event=label, mono=round(time.monotonic(), 3),
                   sim=round(node.get_clock().now().nanoseconds / 1e9, 3),
                   phase=phase(), mid=info.get('mission', {}).get('mission_id'), decision=d)
        if mode in MODES:
            state = info.get('mission', {})
            row.update({k: state.get(k) for k in ('estop', 'a_ready', 'recovering', 'auto_on', 'point')})
        print(json.dumps(row, ensure_ascii=False), flush=True)
        return row

    def capture(label):
        row = record(label)
        if len(images) != 2:
            return
        title.setText(f"GAZEBO   /   AMR 01      {mode}   •   {label}      t = {row['sim']} s")
        for i in range(2):
            panel = QLabel()
            panel.setPixmap(QPixmap.fromImage(images[i]))
            layout.addWidget(panel, 2, i)
        d = decision()
        footer.setText(f"{d.get('model')}    API = {d.get('api')}    {d.get('local_backend')} = {d.get('local')}    policy = {d.get('action')}"
                       f"    camera = {d.get('camera')}    link = {d.get('link_ok')}\n"
                       f"phase = {phase()}    map = ({info.get('x')}, {info.get('y')}) m"
                       f"    v = {info.get('v')} m/s    w = {info.get('w')} rad/s\n{row['mid']}")
        if p1:
            battery = info.get('battery', {})
            footer.setText(footer.text() + f"\nbattery = {battery.get('mode')}    "
                           f"alerts = {len(battery.get('waiting', []))}    {info.get('refusal', '')}")
        window.show()
        app.processEvents()
        if not window.grab().save(str(out / f'{mode}_{label}.png')):
            raise RuntimeError('screenshot failed')

    def wait(test, seconds):
        end = time.monotonic() + seconds
        report = 0
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.1)
            if time.monotonic() >= report:
                record('sample')
                report = time.monotonic() + 1
            if test():
                return
        record('timeout')
        raise TimeoutError(test.__code__.co_firstlineno)

    def invoke(key):
        future = clients[key].call_async(Trigger.Request())
        wait(future.done, 5)
        res = future.result()
        record(key + ' ' + str(res.success) + ' ' + res.message)
        if not res.success:
            raise RuntimeError(res.message)

    def stationary():
        # A Nav2 shutdown also removes map localization. Measure the independent
        # odometry and safety output, never infer a successful return from them.
        return (time.monotonic() - min(info.get('status_time', 0),
                info.get('velocity_time', 0), info.get('odom_time', 0)) < 1
                and info['speed'] < .02 and abs(info['turn']) < .05 and abs(info['v']) < .02 and abs(info['w']) < .05)

    def stopped():
        return info.get('valid') and stationary()

    def base():
        return stopped() and math.hypot(info['x'] + 1.6, info['y'] - 2.9) < .2

    def set_flag(k, value):
        if mode in MODES and not return_fault:
            wait(lambda: faults[k].get_subscription_count() > 0, 4)
        faults[k].publish(Bool(data=value))
        record(k + '=' + str(value))

    try:
        if p1:
            from p1_probe import P1Probe
            extra = P1Probe(node, info, clients, wait, capture, stopped)
        probe = None
        if mode in MODES and not return_fault:
            # Both cases may remove localization. Still require fresh status,
            # odometry, motor-side velocity and an inhibited goal channel.
            loses_pose = mode == 'nav' or (mode == 'clock' and sys.argv[3:4] == ['reset'])
            probe = Probe(node, mode, out, info, wait, stationary if loses_pose else stopped,
                          capture, decision, phase, base, set_flag)
            if mode in ('idle', 'rearm', 'clock'):
                probe.standalone()
                return
        wait(lambda: decision().get('sim') and decision().get('link_ok')
             and model_ready()
             and decision().get('candidate_id') and decision().get('action') == 'proceed'
             and dispatch_ready(info) and base() and len(images) == 2 and clients['approve'].service_is_ready(), 40)
        for topic, owner in [('/cmd_vel', 'p0_link'), ('/p0/nav_cmd_vel', 'velocity_smoother')]:
            wait(lambda: [p.node_name for p in node.get_publishers_info_by_topic(topic)] == [owner], 10)
            owners = [p.node_name for p in node.get_publishers_info_by_topic(topic)]
            record(topic + str(owners))
            if owners != [owner]:
                raise RuntimeError('unexpected command publishers')
        capture('ready')
        if mode == 'p1_delivery':
            extra.before_dispatch()
            wait(lambda: dispatch_ready(info) and base(), 5)
        # A's watchdog remains active across successive mission processes.
        # Observing C here is not an acknowledgement from A.
        wait(lambda: beats.ready(time.monotonic()) and dispatch_ready(info) and base()
             and node.count_publishers('/mission/heartbeat') == 1
             and any(p.node_name == 'mission_watchdog' for p in
                     node.get_subscriptions_info_by_topic('/mission/heartbeat')), 10)
        record('heartbeat_stable')
        invoke('approve')
        if mode == 'restart' and os.getenv('P2_GAZEBO') == '1' and out.parent.name == 'combined':
            (out / 'start_load').touch()
        wait(lambda: (phase() == 'moving' and info['x'] > -.95)
             or (phase() == 'unreceived' and base() and info['nav'] == RobotStatus.NAV_SUCCEEDED), 55)
        if phase() == 'unreceived':
            capture('unexpected_return')
            sys.exit(3)
        mid = info['mission']['mission_id']
        outbound = info['goal']
        capture('outbound')
        if mode == 'audit':
            probe.interrupt()
        if mode in ('normal', 'audit', 'p1_delivery') or sys.argv[3:4] in (['receipt'], ['return']):
            wait(lambda: (phase() == 'receipt' and stopped() and decision().get('can_confirm'))
                 or (phase() == 'unreceived' and base() and info['nav'] == RobotStatus.NAV_SUCCEEDED), 55)
            if phase() == 'unreceived':
                capture('unexpected_return')
                sys.exit(3)
            since = node.get_clock().now().nanoseconds
            wait(lambda: node.get_clock().now().nanoseconds - since > 700_000_000
                 and stopped() and decision().get('can_confirm') and len(images) == 2, 6)
            capture('receipt')
        if mode in ('normal', 'audit', 'p1_delivery') or sys.argv[3:4] == ['return']:
            if mode == 'p1_delivery':
                extra.receipt()
            if mode == 'wall':
                from p2_fault import barrier
                from concurrent.futures import ThreadPoolExecutor
                with ThreadPoolExecutor(max_workers=1) as pool:
                    task = pool.submit(barrier)
                    wait(task.done, 11)
                    task.result()
                capture('wall_created')
            invoke('receive')
            if return_fault:
                wait(lambda: info['mission'].get('recovering') is True and stopped(), 55)
                capture('interrupted')
                until = time.monotonic() + 7

                def locked():
                    if (not stopped() or info['mission'].get('recovering') is not True
                            or info['mission']['mission_id'] != mid):
                        raise RuntimeError('lost stop or recovery lock')
                    return time.monotonic() >= until

                wait(locked, 9)
                capture('locked')
                return
            if mode == 'wall':
                try:
                    wait(lambda: phase() == 'failed' and stopped()
                         and info['mission'].get('recovering') is True, 100)
                except TimeoutError:
                    capture('return_timeout')
                    raise
                capture('interrupted')
                probe.steady(7)
                if phase() != 'failed' or info['x'] < -.8:
                    raise RuntimeError('blocked return was not locked')
                capture('locked')
                return
        elif mode == 'p1_critical':
            extra.battery('insufficient_return', level=0.04)
            wait(lambda: stopped() and phase() in ('operator_wait', 'cancelled', 'canceled'), 10)
            extra.verify_stop()
            return
        elif mode == 'p1_low':
            extra.battery('return_only', level=0.22)
        elif probe:
            probe.interrupt()
            if mode != 'demand':
                return
        else:
            if mode == 'both':
                set_flag('internet', False)
                set_flag('camera_up', False)
                wait(lambda: decision().get('internet_ok') is False
                     and decision().get('cctv_ok') is False, 10)
            else:
                set_flag(mode, False)
            wait(lambda: not decision()['link_ok'] if mode == 'link_up'
                 else decision()['action'] == 'return_base', 10)
            if mode == 'link_up':
                wait(stopped, 4)
            capture('interrupted')
            if mode == 'link_up':
                set_flag(mode, True)
                start = time.monotonic()
                wait(lambda: time.monotonic() - start > 7, 9)
                if not stopped() or decision()['link_ok']:
                    raise RuntimeError('unsafe reconnection')
                capture('locked')
                return
        wait(lambda: phase() == 'moving' and info['goal'] != outbound and info['x'] < -0.45, 35)
        if recovery:
            returning = info['goal']
            wait(lambda: faults['internet'].get_subscription_count() > 0
                 and info['speed'] > .04 and decision().get('internet_ok') is True, 3)
            capture('online_return')
            set_flag('internet', False)
            try:
                wait(lambda: decision().get('internet_ok') is False, 4)
                capture('offline_return')
                until = time.monotonic() + .8
                wait(lambda: time.monotonic() >= until, 2)
            finally:
                set_flag('internet', True)
            wait(lambda: decision().get('internet_ok') is True, 4)
            capture('restored_return')
            if (info['goal'] != returning or phase() != 'moving'
                    or info['mission']['mission_id'] != mid):
                raise RuntimeError('return interrupted during network recovery')
        capture('return')
        if mode == 'estop':
            probe.interrupt()
            return
        wait(lambda: phase() in ('completed', 'cancelled', 'canceled', 'unreceived', 'rejected')
             and base() and info['nav'] == RobotStatus.NAV_SUCCEEDED, 55)
        if info['mission']['mission_id'] != mid:
            raise RuntimeError('mission changed')
        if mode in ('normal', 'audit', 'p1_delivery') and phase() != 'completed':
            raise RuntimeError('delivery incomplete')
        if mode == 'p1_low' and phase() != 'unreceived':
            raise RuntimeError('expected an unreceived return')
        if recovery:
            capture('arrived')
            until = time.monotonic() + 7

            def hold_at_home():
                if not base() or phase() != 'completed' or info['mission']['mission_id'] != mid:
                    raise RuntimeError('unexpected motion after recovery')
                return time.monotonic() >= until

            wait(hold_at_home, 10)
        capture('home')
        if mode == 'internet' and os.getenv('P0_LOCAL_LLM') == '1':
            wait(lambda: decision().get('local') == 'hold' and not decision()['internet_ok']
                 and base() and not decision()['mission_id'], 22)
            capture('offline_hold')
        if mode == 'normal' and 'faults' in sys.argv:
            for key in ('api_up', 'internet', 'camera_up'):
                set_flag(key, False)
                wait(lambda: decision().get('api') == 'unavailable' if key == 'api_up'
                     else decision().get('action') == 'hold' and not decision().get(
                         'internet_ok' if key == 'internet' else 'cctv_ok'), 10)
                capture(key + '_loss')
                set_flag(key, True)
                wait(lambda: decision()['api'] == 'proceed' and decision()['action'] == 'proceed'
                     and base() and info['mission']['mission_id'] == mid, 35)
            capture('recovered')
    finally:
        if mode in faults and mode not in MODES:
            set_flag(mode, True)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
