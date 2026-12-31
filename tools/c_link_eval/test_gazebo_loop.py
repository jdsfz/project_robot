"""Local-only C Gazebo relay tests. No hardware, API or real ROS graph."""
from contextlib import nullcontext
import json
import os
from pathlib import Path
import runpy
import sys
import threading
import time
from types import SimpleNamespace

from launch import LaunchContext
import numpy as np
import pytest

import gazebo_loop as loop

LIMIT = (.2, .2, 1.)
ENV = dict(ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST', ROS_DOMAIN_ID='153')


@pytest.mark.parametrize('updates,domain', [
    ({}, 40), ({'ROS_DOMAIN_ID': '40'}, 40), ({'ROS_DOMAIN_ID': '0'}, 0),
    ({'ROS_AUTOMATIC_DISCOVERY_RANGE': 'SUBNET'}, 153), ({'ROS_STATIC_PEERS': 'remote'}, 153)])
def test_reject_unsafe_graph(updates, domain):
    with pytest.raises(ValueError):
        loop.check_env({**ENV, **updates}, domain)


def test_input_only():
    loop.check_env(ENV, 153)
    rows = loop.inputs()
    assert len(rows) == 9
    assert all(r['direction'] == 'GZ_TO_ROS' and 'cmd_vel' not in str(r) for r in rows)


@pytest.mark.parametrize('topic', list(loop.INPUT))
def test_roundtrip(topic):
    cls = loop.INPUT[topic]
    if cls == loop.Image:
        rgb = np.full((24, 32, 3), [250, 10, 0], dtype=np.uint8)
        msg = loop.CV.cv2_to_imgmsg(rgb, encoding='rgb8')
        msg.header.stamp.sec = 19
        msg.header.frame_id = 'cctv_optical_frame'
        batch = loop.decode(topic, loop.encode(msg))
        jpg = batch[topic + '/compressed']
        assert bytes(jpg.data).startswith(b'\xff\xd8')
        assert batch[topic].header == jpg.header == msg.header
        assert batch[topic].width == 32
        assert batch[topic].encoding == 'bgr8'
        assert batch[topic].data[2] > 240 and batch[topic].data[0] < 10
    else:
        msg = cls()
        assert loop.decode(topic, loop.encode(msg)) == {topic: msg}


def test_frozen_clock_and_rewind(monkeypatch):
    s = loop.Samples()
    t = loop.Clock()
    t.clock.sec = 3
    monkeypatch.setattr(loop.time, 'monotonic', lambda: 1.)
    s.add('/clock', t)
    monkeypatch.setattr(loop.time, 'monotonic', lambda: 2.)
    s.add('/clock', t)
    assert '/clock' in s.missing(2.)
    with pytest.raises(ValueError):
        s.add('/clock', loop.Clock())


@pytest.mark.parametrize('bad', [dict(seq=True), dict(seq=0), dict(reason=False),
                                 dict(safe=[float('nan'), 0, 0]), dict(safe=[1, 0, 0]),
                                 dict(safe=[.1]), dict(safe=[.1, True, 0])])
def test_bad_reply(bad):
    reply = dict(seq=1, reason=0, safe=[.1, 0., 0.])
    with pytest.raises(ValueError):
        loop.velocity({**reply, **bad}, 1, LIMIT)


def test_safety():
    reply = dict(seq=2, reason=0, safe=[.1, 0., 0.])
    assert loop.velocity(reply, 2, LIMIT) == (.1, 0., 0.)
    assert loop.velocity(dict(reply, reason=2), 2, LIMIT) == loop.ZERO


def test_consumers():
    readers = ['peer']
    node = SimpleNamespace(
        get_node_names=lambda: [], get_name=lambda: 'peer',
        get_subscriptions_info_by_topic=lambda k: [SimpleNamespace(node_name=x) for x in readers],
        count_publishers=lambda k: 1,
        get_publishers_info_by_topic=lambda k: [SimpleNamespace(node_name='safety_monitor')])
    loop.graph(node, loop.INPUT)
    readers.append('battery_sim')
    with pytest.raises(RuntimeError):
        loop.graph(node, loop.INPUT)
    loop.graph(node, loop.INPUT, True)
    readers.append('raspbot_driver')
    with pytest.raises(RuntimeError):
        loop.graph(node, loop.INPUT, True)


@pytest.mark.parametrize('failure', ['disconnect', 'late', 'reused', 'moving_start', 'collision'])
def test_final_zero(monkeypatch, failure):
    from time import sleep
    out = []
    samples = SimpleNamespace(pending={'/clock', '/odom'}, stamps={'/clock': 5},
                              missing=lambda _: [], pack=lambda: {})
    monkeypatch.setattr(loop, 'send', lambda pipe, packet, deadline:
                        out.append(packet[1]) if pipe else None)
    replies = iter([0., .1, None] if failure != 'moving_start' else [.1])

    def read(*args):
        v = next(replies)
        if v is None:
            if failure == 'disconnect':
                return b''
            if failure == 'late':
                sleep(loop.RESPONSE + .04)
                return json.dumps(dict(seq=3, reason=0, rx_ns=samples.stamps, safe=[.1, 0., 0.]))
            return json.dumps(dict(seq=1, reason=0, safe=[.1, 0., 0.]))
        return json.dumps(dict(seq=len(out)+1, reason=0, rx_ns=samples.stamps, safe=[v, 0., 0.]))

    monkeypatch.setattr(loop.rclpy, 'ok', lambda: True)
    gz = SimpleNamespace(topic_info=lambda _: (
        [1, 2] if out and failure == 'collision' else [1], [1]))
    expected = {'disconnect': EOFError, 'late': TimeoutError, 'reused': ValueError,
                'moving_start': RuntimeError, 'collision': RuntimeError}
    with pytest.raises(expected[failure]):
        loop.run(None, samples, SimpleNamespace(stdin=None),
                 SimpleNamespace(pending=lambda: True, read=read), LIMIT, 2., True, gz)
    assert out == {'moving_start': [], 'collision': [0.]}.get(failure, [0., .1])


@pytest.mark.parametrize('failure', ['timeout', 'eof', 'expired'])
def test_writer_zero(failure):
    import time
    from gazebo_sink import forward
    out = []
    pub = SimpleNamespace(publish=lambda m: out.append(m.linear.x) or True,
                          has_connections=lambda: True)
    gz = SimpleNamespace(advertise=lambda *args: pub, topic_info=lambda _: ([1], [1]))

    def read(*args):
        if out:
            if failure == 'eof':
                return b''
            if failure == 'timeout':
                raise TimeoutError()
        offset = -1 if out and failure == 'expired' else 1
        return json.dumps([time.monotonic()+offset, .1, 0., 0.])

    try:
        forward(gz, loop.Twist, SimpleNamespace(read=read), loop.FAST, lambda: None)
    except (TimeoutError, RuntimeError):
        assert failure != 'eof'
    assert out == [.1, 0.]


def test_stack_plan(monkeypatch, capsys):
    for k in ('ROS_STATIC_PEERS', 'ROS_DISCOVERY_SERVER', 'CYCLONEDDS_URI',
              'FASTRTPS_DEFAULT_PROFILES_FILE', 'ROS_LOCALHOST_ONLY'):
        monkeypatch.delenv(k, raising=False)
    for k, v in ENV.items():
        monkeypatch.setenv(k, v)
    setup = runpy.run_path(str(Path(__file__).with_name('gazebo_peer.launch.py')))
    context = LaunchContext()
    context.launch_configurations.update(
        sim_domain='153', sim_battery='false', ctm2_port='', no_d='true',
        mission_file=str(loop.ROOT/'src/robot_mission/config/mission.gazebo.yaml'),
        recognition_file=str(loop.ROOT/'src/robot_perception/config/perception_pi.yaml'))
    assert len(setup['stack'](context)) == 12
    assert '[simulated battery]' not in capsys.readouterr().err
    context.launch_configurations.update(sim_battery='true')
    assert len(setup['stack'](context)) == 13
    log = capsys.readouterr().err
    assert setup['BATTERY_SOURCE'] in log and str(setup['battery_parameters']()) in log
    context.launch_configurations.update(ctm2_port='18766')
    with pytest.raises(ValueError, match='no_d'):
        setup['stack'](context)
    context.launch_configurations.update(no_d='false')
    assert len(setup['stack'](context)) == 14
    monkeypatch.setenv('ROS_DOMAIN_ID', '40')
    with pytest.raises(ValueError):
        setup['stack'](context)


@pytest.mark.parametrize('mode', ['ready', 'duplicate', 'no_clock', 'no_safety'])
def test_peer(monkeypatch, mode):
    """Feed a whole sensor cycle and demand a new A output after publication."""
    now = [0.]
    callbacks, published, replies = {}, {}, []
    batch = {}
    for k, cls in loop.INPUT.items():
        if cls == loop.Image:
            msg = loop.CV.cv2_to_imgmsg(np.zeros((8, 8, 3), np.uint8), encoding='bgr8')
        elif cls == loop.TFMessage:
            from geometry_msgs.msg import TransformStamped
            msg = cls(transforms=[TransformStamped()])
        else:
            msg = cls()
        batch[k] = loop.encode(msg)
    if mode == 'no_clock':
        del batch['/clock']
    raw = json.dumps(dict(seq=1, samples=dict(reversed(batch.items()))))
    packets = iter([raw, raw if mode == 'duplicate' else b''])
    node = SimpleNamespace(
        get_node_names=lambda: ['c_gz_peer'], get_name=lambda: 'c_gz_peer',
        get_subscriptions_info_by_topic=lambda k: [SimpleNamespace(node_name='c_gz_peer')],
        count_publishers=lambda k: int(k in published),
        get_publishers_info_by_topic=lambda k: [SimpleNamespace(node_name='safety_monitor')],
        create_subscription=lambda cls, k, cb, qos: callbacks.update({k: cb}),
        create_publisher=lambda cls, k, qos: SimpleNamespace(
            get_subscription_count=lambda: 1, publish=lambda msg: published.update({k: msg})))

    def spin(*args, **kwargs):
        now[0] += .02
        if mode == 'no_safety' and published:
            return
        m = loop.Twist()
        m.linear.x = .0 if published else .1
        callbacks[loop.SAFE](m)
        callbacks[loop.REASON](loop.UInt8())

    monkeypatch.setattr(loop, 'time', SimpleNamespace(monotonic=lambda: now[0]))
    monkeypatch.setattr(loop.rclpy, 'ok', lambda: True)
    monkeypatch.setattr(loop.rclpy, 'spin_once', spin)
    monkeypatch.setattr(loop, 'send', lambda stream, msg, end: replies.append(msg))
    monkeypatch.setattr(loop, 'Lines', lambda stream: SimpleNamespace(read=lambda *a: next(packets)))
    if mode == 'ready':
        loop.exchange(node, None, None, False)
        assert set(published) == set(loop.INPUT) | {
            '/camera/image_raw/compressed', '/cctv/image_raw/compressed'}
        assert next(iter(published)) == '/clock'
        assert len(replies[1].pop('peer_ms')) == 3
        assert replies == [{'ready': 1}, {'seq': 1, 'safe': [0., 0., 0.], 'reason': 0, 'rx_ns': dict.fromkeys(loop.INPUT, 0)}]
    else:
        with pytest.raises({'duplicate': ValueError, 'no_clock': RuntimeError,
                            'no_safety': TimeoutError}[mode]):
            loop.exchange(node, None, None, False)
        if mode == 'no_clock':
            assert not published


def test_sim_battery_profile():
    """Exercise A's timer and C's battery input without opening any ROS endpoints."""
    from geometry_msgs.msg import TransformStamped
    from raspbot_bringup.battery_sim import BatterySim
    from raspbot_bringup.robot_status import RobotStatusNode, battery_report
    from robot_mission.a_link import ALink
    from project_robot_interfaces.msg import RobotStatus
    from rclpy.time import Time
    import yaml

    setup = runpy.run_path(str(Path(__file__).with_name('gazebo_peer.launch.py')))
    config = loop.ROOT/'src/raspbot_bringup/config/battery.yaml'
    p = yaml.safe_load(config.read_text())['battery_sim']['ros__parameters']
    p.update(setup['battery_parameters']())
    pose = TransformStamped()
    pose.transform.translation.y = -3.2
    messages = []
    sim = SimpleNamespace(p=p, percent=p['initial_percent'], speed=p['speed'],
                          tf_clock=p['tf_clock'], last=None, moving=False,
                          pose=lambda: pose, at_dock=lambda t: BatterySim.at_dock(sim, t),
                          get_clock=lambda: SimpleNamespace(now=Time),
                          pub=SimpleNamespace(publish=messages.append))
    receiver = SimpleNamespace(battery=None)
    link = ALink({}, log=lambda *_: None)
    for sec, moving, expected in [(1, False, 1.), (36, False, 1 - 35/79200),
                                  (3601, False, 1 - 1/22), (7201, True, 1 - 1/22 - 1/13),
                                  (54001, True, 0.)]:
        pose.header.stamp.sec = sec
        cmd = loop.Twist()
        cmd.linear.x = .1 if moving else 0.
        BatterySim.on_cmd(sim, cmd)
        BatterySim.tick(sim)
        RobotStatusNode.on_battery(receiver, messages[-1])
        level, charging = battery_report(receiver.battery, receiver.battery[0], 3.)
        assert not charging
        status = RobotStatus(session='sim', battery_percent=level, charging=charging)
        now = sec * 10**9
        link.on_status(status, now, now)
        assert link.readiness(now)['battery'] == pytest.approx(expected)


def test_trial_shutdown_has_no_escalation_timers():
    from gazebo_launch import ExecuteLocal, graceful_only
    from launch.actions import ExecuteProcess
    action = ExecuteProcess(cmd=['unused'])
    hook = '_ExecuteLocal__get_shutdown_timer_actions'
    original = getattr(ExecuteLocal, hook)
    with graceful_only():
        assert getattr(action, hook)() == []
        assert action._ExecuteLocal__get_sigint_event() is not None
    assert getattr(ExecuteLocal, hook) is original


def test_model_warmup_before_handshake():
    readers = {'/camera/image_raw': [SimpleNamespace(node_name='perception_node')],
               '/cctv/image_raw': [SimpleNamespace(node_name='telemetry_server')]}
    node = SimpleNamespace(get_subscriptions_info_by_topic=readers.get)
    assert not loop.camera_readers_ready(node)
    readers['/cctv/image_raw'].append(SimpleNamespace(node_name='cctv_perception_node'))
    assert loop.camera_readers_ready(node)


# 통합 진단 응답 기한 350ms, 정지 감시·시계·odom 250ms. 가짜 시계라 실제 부하와 무관하다.
# 350ms는 C가 시험을 위해 임의로 정한 잠정 값이며 다른 파트와 합의한 값이 아니다.
class Late:
    """run() with real Samples on a fake clock. Each reply arrives a set delay after its batch."""

    def __init__(self, monkeypatch, delays, sync=False):
        self.now, self.delays, self.sync = 100., iter(delays), sync
        self.sent, self.out, self.due = [], [], None
        self.silent = lambda name, now: False
        clock = lambda: self.now
        monkeypatch.setattr(loop, 'time', SimpleNamespace(monotonic=clock, time_ns=lambda: 0))
        monkeypatch.setattr(loop, 'raw_clock', clock)
        monkeypatch.setattr(loop.rclpy, 'ok', lambda: len(self.out) < 2)
        monkeypatch.setattr(loop.rclpy, 'spin_once', self.spin)
        monkeypatch.setattr(loop, 'encode', lambda msg: '')
        monkeypatch.setattr(loop, 'send', self.send)
        self.samples = loop.Samples(loop.SYNC_INPUT if sync else loop.INPUT, clock)
        self.feed()

    def feed(self):
        for name, cls in self.samples.topics.items():
            if self.silent(name, self.now):
                continue
            msg = cls()
            if cls is loop.TFMessage:
                from geometry_msgs.msg import TransformStamped
                msg.transforms = [TransformStamped()]
            t = (msg.clock if cls is loop.Clock else
                 msg.transforms[0].header.stamp if cls is loop.TFMessage else msg.header.stamp)
            t.sec, t.nanosec = divmod(round(self.now * 1e9), 10**9)
            self.samples.add(name, msg)

    def spin(self, node, timeout_sec):
        self.now += timeout_sec
        self.feed()

    def send(self, pipe, packet, deadline, clock=None):
        if pipe == 'gz':
            self.out.append((self.now, packet))
        else:
            self.sent.append(self.now)
            self.stamps = self.samples.stamps.copy()
            self.due = self.now + next(self.delays)

    def read(self, limit, deadline):
        if self.now < self.due:
            raise TimeoutError()
        seq = len(self.sent)
        reply = dict(seq=seq, reason=0, rx_ns=self.stamps, safe=[0. if seq == 1 else .05, 0., 0.])
        if self.sync:
            reply['sync'] = dict(a_mode=None, done=seq == 2, fault='')
            reply['safe'] = [0., 0., 0.]
        return json.dumps(reply)

    def run(self, duration=9.):
        lines = SimpleNamespace(pending=lambda: self.now >= self.due, read=self.read)
        gz = SimpleNamespace(topic_info=lambda _: ([1], [1]))
        loop.run(None, self.samples, SimpleNamespace(stdin='pi'), lines, LIMIT, duration, 'gz',
                 gz, sync=self.sync)


def test_windows():
    assert (loop.FAST, loop.RESPONSE, loop.SLOW) == (.25, .35, .8)
    assert loop.sync_profile(False) == (.25, {'ready': 'sync-1'})


@pytest.mark.parametrize('delay,accepted', [(.24, True), (.26, True), (.34, True),
                                            (.352, False), (.4, False)])
def test_cctv_response_cutoff(monkeypatch, capsys, delay, accepted):
    trial = Late(monkeypatch, [.01, delay])
    if accepted:
        trial.run()
        assert [p[1] for _, p in trial.out] == [0., .05]
        # The forwarded expiry stays anchored to the previous accepted reply.
        assert trial.out[1][1][0] == pytest.approx(trial.out[0][0] + .35)
        rows = [json.loads(x) for x in capsys.readouterr().out.splitlines()]
        assert {(r['lease_ms'], r['watchdog_ms']) for r in rows} == {(350, 250)}
    else:
        with pytest.raises(TimeoutError, match='seq=2 deadline exceeded'):
            trial.run()
        assert [p[1] for _, p in trial.out] == [0.]


@pytest.mark.parametrize('delay,accepted', [(.23, True), (.26, False)])
def test_sync_response_cutoff_unchanged(monkeypatch, delay, accepted):
    trial = Late(monkeypatch, [.01, delay], sync=True)
    with nullcontext() if accepted else pytest.raises(TimeoutError, match='seq=2'):
        trial.run()
    assert len(trial.out) == 1 + accepted


@pytest.mark.parametrize('name', ['/clock', '/odom'])
def test_clock_odom_stall_unchanged(monkeypatch, name):
    """Waiting for the next batch must still stop at 250 ms, not at the reply limit."""
    trial = Late(monkeypatch, [.01])
    trial.silent = lambda k, now: k == name and bool(trial.out or trial.sent)
    with pytest.raises(TimeoutError, match='clock/odom stalled'):
        trial.run()
    assert .25 <= trial.now - trial.out[0][0] < .26


@pytest.mark.parametrize('name', ['/clock', '/odom'])
def test_slow_reply_does_not_hide_stale_input(monkeypatch, name):
    trial = Late(monkeypatch, [.01, .3])
    trial.silent = lambda k, now: k == name and len(trial.sent) == 2
    with pytest.raises(RuntimeError, match='stale inputs .*' + name):
        trial.run()
    assert len(trial.out) == 1


@pytest.mark.parametrize('name', list(loop.INPUT))
def test_sensor_windows_unchanged(name):
    window = .25 if name in ('/clock', '/odom') else .8
    samples = loop.Samples()
    samples.times = dict.fromkeys(loop.INPUT, 10.)
    samples.times.update({k: 11. for k in loop.INPUT if k != name})
    assert samples.missing(10. + window - .01) == []
    assert samples.missing(10. + window + .01) == [name]


def sink(commands, limit=.35, ok=lambda v: True, ttl=.25):
    """Run the writer on a fake clock. commands are (arrival, expiry, velocity)."""
    from gazebo_sink import forward
    now, out, queue = [0.], [], list(commands)

    def read(size, deadline):
        if not queue or queue[0][0] >= deadline:
            now[0] = max(now[0], deadline)
            raise TimeoutError()
        arrival, expires, v = queue.pop(0)
        now[0] = max(now[0], arrival)
        return json.dumps([expires, v, 0., 0.])

    def publish(msg):
        out.append((round(now[0], 3), msg.linear.x))
        return ok(msg.linear.x)

    gz = SimpleNamespace(topic_info=lambda _: ([1], [1]), advertise=lambda *a: SimpleNamespace(
        publish=publish, has_connections=lambda: True))
    error = None
    try:
        forward(gz, loop.Twist, SimpleNamespace(read=read), ttl, lambda: None,
                lambda: now[0], limit)
    except (TimeoutError, RuntimeError) as exc:
        error = exc
    return out, error


def test_watchdog_zero_then_fresh_reply():
    """Zero at 250 ms, resume on a fresh reply at 300 ms, then the watchdog is armed again."""
    out, error = sink([(.1, 1., .1), (.4, .45, .2)])
    assert out == [(.1, .1), (.35, 0.), (.4, .2), (.65, 0.), (.75, 0.)]
    assert isinstance(error, TimeoutError)


@pytest.mark.parametrize('command', [
    (.46, 9., .2),     # arrives after the 350 ms limit
    (.4, .39, .2)])    # arrives in time but its own expiry has passed
def test_watchdog_rejects_late_or_expired(command):
    out, error = sink([(.1, 1., .1), command])
    assert out[:2] == [(.1, .1), (.35, 0.)]
    assert all(v == 0. for _, v in out[1:])
    assert isinstance(error, TimeoutError)


def test_watchdog_without_limit_ends_at_250():
    out, error = sink([(.1, 1., .1), (.4, 1., .2)], limit=None)
    assert out == [(.1, .1), (.35, 0.)]
    assert isinstance(error, TimeoutError)


def test_watchdog_failed_zero_ends_trial():
    out, error = sink([(.1, 1., .1), (.4, 1., .2)], ok=lambda v: v != 0.)
    assert .2 not in [v for _, v in out]
    assert isinstance(error, RuntimeError)


def test_watchdog_cannot_exceed_limit():
    with pytest.raises(ValueError):
        sink([], limit=.2)


@pytest.mark.parametrize('sync', [False, True])
def test_pc_starts_writer_with_limits(monkeypatch, sync):
    """pc() and writer() for real. Only the processes, sensors and run() are replaced."""
    commands, ran = [], []

    def popen(command, **kwargs):
        commands.append(command)
        stream = SimpleNamespace(close=lambda: None, first=len(commands) == 1)
        return nullcontext(SimpleNamespace(stdin=stream, stdout=stream, wait=lambda timeout: 0,
                                           pid=0)) if len(commands) > 1 else SimpleNamespace(
            stdin=stream, stdout=stream, wait=lambda timeout: 0, pid=0)

    hello = json.dumps({'ready': 'sync-1' if sync else 1}).encode()
    monkeypatch.setattr(loop.subprocess, 'Popen', popen)
    monkeypatch.setattr(loop, 'Lines', lambda stream, clock: SimpleNamespace(
        pending=lambda: True, read=lambda *a: hello if stream.first else b'ready\n'))
    monkeypatch.setattr(loop, 'sensors', lambda topics: nullcontext(
        SimpleNamespace(poll=lambda: None)))
    monkeypatch.setattr(loop.Samples, 'missing', lambda self, now: [])
    monkeypatch.setattr(loop, 'run', lambda *a, **k: ran.append(k['sync']))
    gz = SimpleNamespace(topic_info=lambda _: ([], [1]))
    monkeypatch.setitem(sys.modules, 'gz', SimpleNamespace())
    monkeypatch.setitem(sys.modules, 'gz.transport13', SimpleNamespace(Node=lambda: gz))
    monkeypatch.setenv('GZ_PARTITION', 'test')
    monkeypatch.setenv('GZ_IP', '127.0.0.1')
    loop.pc(SimpleNamespace(create_subscription=lambda *a: None), ['peer'], 1., sync=sync)
    assert ran == [sync]
    assert commands[1][2:] == (['0.25', '--raw'] if sync else ['0.25', '0.35'])


@pytest.mark.parametrize('option', ['5', '--raw'])
def test_writer_command_line(monkeypatch, option):
    """The real script over a real pipe, with only the Gazebo modules replaced."""
    from sight_io import raw_clock
    out, zero = [], threading.Event()

    def publish(msg):
        out.append(msg.linear.x)
        if msg.linear.x == 0.:
            zero.set()
        return True

    gz = SimpleNamespace(topic_info=lambda _: ([1], [1]), advertise=lambda *a: SimpleNamespace(
        publish=publish, has_connections=lambda: True))
    for name, module in {'gz': {}, 'gz.msgs10': {}, 'gz.msgs10.twist_pb2': {'Twist': loop.Twist},
                         'gz.transport13': {'Node': lambda: gz}}.items():
        monkeypatch.setitem(sys.modules, name, SimpleNamespace(**module))
    path = str(Path(__file__).with_name('gazebo_sink.py'))
    monkeypatch.setattr(sys, 'argv', [path, '0.2', option])
    monkeypatch.setattr(loop.signal, 'signal', lambda *a: None)
    clock = raw_clock if option == '--raw' else time.monotonic
    reader, tx = os.pipe()

    def command(v):
        os.write(tx, (json.dumps([clock() + 5, v, 0., 0.]) + '\n').encode())

    def resume():
        if zero.wait(5):
            command(.2)
        os.close(tx)

    command(.1)
    worker = threading.Thread(target=resume)
    with os.fdopen(reader, 'rb', buffering=0) as stream:
        monkeypatch.setattr(sys, 'stdin', SimpleNamespace(buffer=stream))
        worker.start()
        try:
            with pytest.raises(TimeoutError) if option == '--raw' else nullcontext():
                runpy.run_path(path, run_name='__main__')
        finally:
            zero.set()
            worker.join()
    assert out == ([.1, 0.] if option == '--raw' else [.1, 0., .2, 0.])
