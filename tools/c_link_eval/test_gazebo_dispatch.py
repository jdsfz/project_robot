"""Offline Gazebo approval replay. Commands stay in memory, no ROS node. Real models require explicit opt-in."""
from copy import deepcopy
from dataclasses import fields, replace
import json
import os
import time
from pathlib import Path
import runpy
from types import SimpleNamespace as NS

import pytest
import yaml

from robot_mission import dispatch
from robot_mission.a_link import ALink, Send
from robot_mission.mission_bridge import MissionBridge, SimConfig
from robot_mission.observation_intake import time_to_ns
from robot_mission.onboard_control import OnboardControl
from robot_mission.p0_observations import CCTV_ID, P0Observations

MISSION = Path(__file__).resolve().parents[2] / 'src/robot_mission'


@pytest.fixture
def scenario():
    document = yaml.safe_load((MISSION / 'config/mission.gazebo.yaml').read_text())
    cfg = document['/**']['ros__parameters']
    config = SimConfig(**{f.name: cfg['sim_' + f.name] for f in fields(SimConfig)
                          if 'sim_' + f.name in cfg},
                       heartbeat_freshness_ns=int(cfg['status_timeout_sec'] * 1e9))
    cases = json.loads((MISSION / 'test/fixtures/day2_observation_replay.json').read_text(),
                       object_hook=lambda x: NS(**x)).cases
    sample = next(c for c in cases if c.name == 'normal')
    now = time_to_ns(sample.now)
    frame = sample.frame
    frame.camera_id = CCTV_ID
    points = {k: cfg['point_' + k] for k in ('base', 'handover')}
    link = ALink(points, status_timeout_ns=config.heartbeat_freshness_ns)
    sent = []
    server_ready = True
    assert config.loaded and not config.locker_enabled
    assert config.min_battery == 0.2

    def replay(*, percent=100., loaded=True, ready=True, pose=True, internet=True,
               auto_judge=None, verdict='proceed', recovering=False, confirmed=True, ambiguous=False,
               auto_on=True):
        nonlocal server_ready
        server_ready = ready
        base = points['base'][:2]
        status = NS(session='sim', battery_percent=percent, pose_valid=pose, stop_reason=0,
                    pose=NS(position=NS(x=base[0], y=base[1])))
        judge = NS(update=lambda ctx: dict(internet_ok=internet, api=verdict))
        control = OnboardControl(auto_judge or judge, NS(submit=lambda event: None), base_xy=base,
                                 start_mono=0, require_position=True,
                                 require_consensus=auto_judge is not None)
        if recovering:
            # Prior loss still blocks a manual approval on the first good frame.
            control.cctv = NS(state=lambda mono: 'silent')
            control.update(now - 100_000_000, phase='idle', robot_xy=base)
        if not confirmed:
            frame.observations[0].helmet.confirmed_state = 0
        if ambiguous:
            other = deepcopy(frame.observations[0])
            other.track_id, other.observation_id = 2, 'second'
            frame.observations.append(other)
        if not loaded:
            bridge.config = replace(config, loaded=False)
        _, events = link.on_status(status, now, now)
        for event in events:
            bridge.on_status(event, now, now)
        dual = P0Observations()
        assert dual.cctv(frame, now, now)
        control.cctv = NS(state=lambda mono: dual.health(mono, mono))
        bridge.onboard = control.block
        if auto_judge is not None:
            def review(stamp, mono):
                control.update(mono, robot_xy=link.readiness(mono)['robot_xy'],
                               candidate_id=bridge.candidate_id(stamp), stopped=True)
            bridge.review_frame = review
            bridge.on_frame(frame, now, now)
            if auto_on:
                assert bridge.auto_on(now, now)[0]
                bridge.on_frame(frame, now, now)

            def refresh(elapsed):
                current = now + elapsed
                sample = deepcopy(frame)
                ob = sample.observations[0]
                ob.observation_id += '-' + str(elapsed)
                for stamp in (sample.header.stamp, ob.last_seen, ob.valid_until):
                    stamp.sec, stamp.nanosec = divmod(time_to_ns(stamp) + elapsed, 10**9)
                _, updates = link.on_status(status, current, current)
                for update in updates:
                    bridge.on_status(update, current, current)
                assert dual.cctv(sample, current, current)
                bridge.on_frame(sample, current, current)
                return current

            return control, refresh
        bridge.on_frame(frame, now, now)
        control.update(now, phase='idle', robot_xy=link.readiness(now)['robot_xy'],
                       candidate_id=bridge.candidate_id(now), stopped=True)
        assert not sent and not bridge.controller.auto['on']
        return bridge.approve(now, now)

    bridge = MissionBridge(':memory:', env='gazebo', config=config, publish=sent.append,
                           log=lambda *_: None, robot_inputs=link.readiness,
                           command_ready=lambda: link.ready(server_ready))
    try:
        yield replay, bridge, sent, link, now
    finally:
        bridge.close()


@pytest.mark.parametrize('inputs, reason', [
    (dict(percent=float('nan')), 'battery_unknown'),
    (dict(percent=19.99), 'battery_low'),
    (dict(loaded=False), 'load'),
    (dict(ready=False), 'robot_ready'),
    (dict(pose=False), 'sensors'),
    (dict(recovering=True), 'cctv_lost'),
    (dict(internet=False), 'internet_lost'),
    (dict(confirmed=False), 'confirmed_state'),
    (dict(ambiguous=True), 'ambiguous_target'),
])
def test_approval_refused(scenario, inputs, reason):
    replay, bridge, sent, _, _ = scenario
    ok, detail = replay(**inputs)
    assert not ok and reason in detail.split(',')
    assert bridge.controller.state is None and not sent


def test_gazebo_battery_to_single_handover(scenario):
    pytest.importorskip('launch_ros')
    step = pytest.importorskip('raspbot_bringup.battery_sim').step
    profile = runpy.run_path(str(Path(__file__).with_name('gazebo_peer.launch.py')))
    params = profile['battery_parameters']()
    level, charging = step(params['initial_percent'], 35 / 60, False, False, params)
    assert level == pytest.approx(99.955808) and not charging
    replay, bridge, sent, link, now = scenario
    ok, mid = replay(percent=level)
    assert ok and bridge.inputs(now).battery == pytest.approx(level / 100)
    assert bridge.approve(now, now) == (False, 'active_mission')
    assert len(sent) == 1
    requests, events = link.command(sent[0], now, now, server_ready=True)
    assert not events
    assert requests == [Send(mid + '/handover', link.poses['handover'])]


def test_threshold_and_model_hold_require_operator(scenario):
    replay, bridge, sent, _, now = scenario
    ok, _ = replay(percent=20., verdict='hold')
    assert ok and len(sent) == 1
    inputs = bridge.inputs(now, now)
    assert dispatch.unmet(
        bridge.frame.observations[0], inputs.confirmed, inputs, bridge.controller.settings,
        now=now, freshness_ns=bridge.config.heartbeat_freshness_ns, auto=True
    ) == ['onboard_hold']


@pytest.mark.parametrize('api,local,options,expect', [
    ('proceed', 'proceed', {}, True),
    ('hold', 'proceed', {}, False),
    ('proceed', 'hold', {}, False),
    ('unavailable', 'proceed', {}, False),
    ('proceed', 'unavailable', {}, False),
    ('proceed', 'proceed', {'percent': 10}, False),
    ('proceed', 'proceed', {'confirmed': False}, False),
    ('proceed', 'proceed', {'ambiguous': True}, False),
])
def test_dual_auto(scenario, api, local, options, expect):
    replay, bridge, sent, link, now = scenario
    judge = NS(update=lambda ctx: dict(internet_ok=True, api=api, local=local))
    replay(auto_judge=judge, **options)
    assert len(sent) == int(expect)
    if expect:
        requests, events = link.command(sent[0], now, now, server_ready=True)
        assert not events and requests == [Send(bridge.controller.state.mid + '/handover',
                                                link.poses['handover'])]


@pytest.mark.skipif(os.getenv('TEST_DISPATCH_MODELS') != '1', reason='live API and local GGUF')
def test_live_consensus(scenario, monkeypatch):
    from robot_mission import onboard_inference as oi
    # Only synthetic state flags go to Haiku. Exercise the PC CLI instead of the Pi SSH relay.
    monkeypatch.setattr(oi, 'relay_api', oi.ask_haiku_cli)
    monkeypatch.setattr(oi, 'tcp_probe', lambda targets: True)
    judge = oi.pi_inference()
    replay, bridge, sent, link, now = scenario
    try:
        start = time.monotonic_ns()
        control, refresh = replay(auto_judge=judge)
        end = time.monotonic() + 18
        while not sent and time.monotonic() < end:
            time.sleep(.05)
            # Fresh synthetic observations and robot status during model latency.
            now = refresh(time.monotonic_ns() - start)
        print("elapsed_ms", (time.monotonic_ns() - start) // 10**6)
        print({k: control.event[k] for k in
               ('api', 'local', 'api_reason', 'local_reason', 'action')})
        assert len(sent) == 1
        requests, events = link.command(sent[0], now, now, server_ready=True)
        assert not events and requests == [Send(bridge.controller.state.mid + '/handover',
                                                link.poses['handover'])]
    finally:
        judge.close()


def test_candidate_change_drops_old_consensus(scenario):
    replay, bridge, sent, _, now = scenario
    seen = []

    def decide(ctx):
        seen.append(ctx['candidate_id'])
        answer = 'proceed' if ctx['candidate_id'] == seen[0] else 'unavailable'
        return dict(internet_ok=True, api=answer, local=answer)

    control, refresh = replay(auto_judge=NS(update=decide), percent=10)
    assert control.event['action'] == 'proceed' and not sent
    refresh(100_000_000)
    other = deepcopy(bridge.frame)
    other.observations[0].track_id += 1
    other.observations[0].observation_id += '-other'
    bridge.on_frame(other, now + 100_000_000, now + 100_000_000)
    assert seen[-1] and seen[-1] != seen[0]
    assert control.event['action'] == 'hold' and not sent


def test_pi_workers_review_only_current_stopped_candidate(monkeypatch):
    from contextlib import nullcontext
    from robot_mission import onboard_inference as oi
    calls = []

    def local(facts, call, port, *, actions):
        assert actions and facts['has_candidate'] and not facts['has_mission']
        calls.append('local')
        return '{"choice":"proceed"}'

    monkeypatch.setattr(oi, 'local_completion', local)
    monkeypatch.setattr(oi, 'local_server', lambda *args: nullcontext())
    monkeypatch.setattr(oi, 'relay_api', lambda *_: ('proceed', 'test'))
    monkeypatch.setenv('ONBOARD_MODEL_FILE', 'fixture.gguf')
    monkeypatch.setattr(oi, 'tcp_probe', lambda targets: True)
    judge = oi.pi_inference()
    try:
        ctx = dict(at_base=True, cctv_ok=True, stopped=True, candidate_id='camera/s/1')
        for invalid in (dict(stopped=False), dict(cctv_ok=False), dict(candidate_id='')):
            event = judge.update({**ctx, **invalid}, simulated_internet=True)
            assert event['local'] == 'unavailable'
        assert not calls
        end = time.monotonic() + 3
        while time.monotonic() < end:
            event = judge.update(ctx, simulated_internet=True)
            if event['api'] == event['local'] == 'proceed':
                break
            time.sleep(.01)
        assert event['api'] == event['local'] == 'proceed' and calls == ['local']
        ctx['candidate_id'] = 'camera/s/2'
        changed = judge.update(ctx, simulated_internet=True)
        assert changed['local'] == 'unavailable'
    finally:
        judge.close()


@pytest.mark.parametrize('fail_first', [True, False])
def test_same_candidate_retries_and_refreshes_local(monkeypatch, fail_first):
    from robot_mission import onboard_inference as oi
    calls = []

    def local(facts, call):
        calls.append(time.monotonic())
        if fail_first and len(calls) == 1:
            raise OSError('test startup failure')
        return 'proceed', 'test'

    monkeypatch.setattr(oi, 'LOCAL_GAP_SEC', .03)
    monkeypatch.setattr(oi, 'REFRESH_SEC', .1)
    monkeypatch.setattr(oi, 'TTL_SEC', .2)
    monkeypatch.setattr(oi, 'relay_api', lambda *_: ('proceed', 'test'))
    judge = oi.OnboardInference(probe=lambda: True, api=oi.relay_api, local=local)
    ctx = dict(stopped=True, at_base=True, cctv_ok=True, candidate_id='camera/s/1')
    try:
        start = time.monotonic()
        while time.monotonic() - start < 2:
            reply = judge.update(ctx, simulated_internet=True)
            if (time.monotonic() - start > .25 and len(calls) >= 2
                    and reply['local'] == 'proceed'):
                break
            time.sleep(.01)
        assert len(calls) >= 2 and reply['local'] == 'proceed'
        assert calls[1] - calls[0] >= (.05 if fail_first else .09)
    finally:
        judge.close()


class DiagNode:
    """The diagnostic methods of the real MissionNode on a plain object: no rclpy node is created."""

    def __init__(self, bridge, last_sample_ns):
        self.module = pytest.importorskip('robot_mission.mission_node')
        self.bridge, self.env, self.link = bridge, 'gazebo', None
        self._gazebo_diag_ns = last_sample_ns
        self.lines, self.used = [], []
        bridge.log = self.log
        bridge.before_auto_dispatch = self._gazebo_before_dispatch
        decide = bridge.controller.auto_dispatch

        def auto_dispatch(mid, target, frame, inputs, **kwargs):
            self.used.append((mid, inputs))
            return decide(mid, target, frame, inputs, **kwargs)

        bridge.controller.auto_dispatch = auto_dispatch

    def __getattr__(self, name):
        if name in ('_gazebo_before_dispatch', '_gazebo_dispatch_diag', '_state_data'):
            return getattr(self.module.MissionNode, name).__get__(self)
        raise AttributeError(name)

    @property
    def onboard(self):
        return self.bridge.onboard.__self__   # The OnboardControl that replay() installed.

    def d_link_status(self):
        return None

    def log(self, level, text):
        self.lines.append((level, text))

    def samples(self):
        return [json.loads(text.split(' ', 1)[1]) for _, text in self.lines
                if text.startswith('gazebo_dispatch_diag {')]


def votes(api='proceed', local='proceed'):
    return NS(update=lambda ctx: dict(internet_ok=True, api=api, local=local))


def test_dispatch_sample_ignores_throttle_and_matches_decision(scenario):
    replay, bridge, sent, _, now = scenario
    node = DiagNode(bridge, now)
    node._gazebo_dispatch_diag(now, now, {})
    assert not node.lines   # The periodic sample is throttled at this moment.
    seen = []
    hook = bridge.before_auto_dispatch

    def before(stamp, mono, inputs, attempt_id):
        assert not sent and bridge.controller.state is None
        seen.append((stamp, mono, inputs, attempt_id))
        hook(stamp, mono, inputs, attempt_id)

    bridge.before_auto_dispatch = before
    replay(auto_judge=votes())
    assert len(sent) == len(seen) == len(node.used) == 1
    event, = node.samples()
    mid = bridge.controller.state.mid
    assert event['sample'] == 'before_auto_dispatch'
    assert event['attempt_id'] == seen[0][3] == node.used[0][0] == mid
    assert seen[0][2] is node.used[0][1]   # Sampled inputs are the ones the decision used.
    assert (event['sim_ns'], event['mono_ns']) == seen[0][:2] == (now, now)
    assert event['observation_id'] == bridge.frame.observations[0].observation_id
    assert not event['mission_id'] and event['auto_on'] is True
    assert event['auto_checks'] == event['manual_checks'] == []
    assert event['battery'] == node.used[0][1].battery and event['a_ready'] is True
    assert [event['onboard_decision'][k] for k in ('action', 'api', 'local')] == ['proceed'] * 3
    texts = [text for _, text in node.lines]
    assert (next(i for i, t in enumerate(texts) if t.startswith('gazebo_dispatch_diag {'))
            < texts.index('auto dispatch mission_id=' + mid))
    assert node._gazebo_diag_ns == now   # The extra sample does not move the periodic one.


def test_waiting_attempt_keeps_id_and_samples_every_frame(scenario):
    replay, bridge, sent, _, now = scenario
    node = DiagNode(bridge, now)
    answer = dict(internet_ok=True, api='hold', local='proceed')
    _, refresh = replay(auto_judge=NS(update=lambda ctx: dict(answer)))
    refresh(100_000_000)
    assert not sent and bridge.controller.state is None
    answer['api'] = 'proceed'
    current = refresh(200_000_000)
    assert len(sent) == 1
    events = node.samples()
    assert [e['sim_ns'] for e in events] == [now, now + 100_000_000, current]
    assert {e['attempt_id'] for e in events} == {bridge.controller.state.mid}
    assert [e['auto_checks'] for e in events] == [['onboard_hold'], ['onboard_hold'], []]
    assert [e['onboard_decision']['api'] for e in events] == ['hold', 'hold', 'proceed']


@pytest.mark.parametrize('api,local,options,reason', [
    ('hold', 'proceed', {}, 'onboard_hold'),
    ('proceed', 'hold', {}, 'onboard_hold'),
    ('unavailable', 'proceed', {}, 'onboard_unavailable'),
    ('proceed', 'proceed', {'percent': 10}, 'battery_low'),
])
def test_dispatch_sample_reports_refusal(scenario, api, local, options, reason):
    replay, bridge, sent, _, now = scenario
    node = DiagNode(bridge, now)
    replay(auto_judge=votes(api, local), **options)
    event, = node.samples()
    assert reason in event['auto_checks'] and event['auto_checks'] == bridge._auto_wait
    assert not sent and bridge.controller.state is None


@pytest.mark.parametrize('options', [dict(confirmed=False), dict(ambiguous=True)])
def test_no_dispatch_sample_without_single_target(scenario, options):
    replay, bridge, sent, _, now = scenario
    node = DiagNode(bridge, now)
    replay(auto_judge=votes(), **options)
    assert not node.samples() and not node.used and not sent


@pytest.mark.parametrize('api,percent,reasons', [
    ('proceed', 100., []), ('hold', 100., ['onboard_hold']),
    ('unavailable', 100., ['onboard_unavailable']), ('proceed', 10., ['battery_low'])])
@pytest.mark.parametrize('failure', ['hook', 'state', 'sample', 'log', 'approves', 'refuses'])
def test_diagnostic_never_changes_decision(scenario, monkeypatch, failure, api, percent, reasons):
    replay, bridge, sent, _, now = scenario
    node = DiagNode(bridge, now)
    calls = []

    def broken(*args, **kwargs):
        calls.append(failure)
        raise RuntimeError('diagnostic test failure')

    def answers(*args):
        calls.append(failure)
        return [] if failure == 'approves' else ['diagnostic_refusal']

    if failure == 'hook':
        bridge.before_auto_dispatch = broken
    elif failure == 'state':
        monkeypatch.setattr(bridge, 'mission_state', broken)
    elif failure == 'sample':
        monkeypatch.setattr(node.module, 'candidate', broken)
    elif failure == 'log':
        node.log = broken   # The bridge keeps its own working log.
    else:
        bridge.before_auto_dispatch = answers
    replay(auto_judge=votes(api), percent=percent)
    assert calls and len(node.used) == 1
    assert bridge._auto_wait == reasons
    assert len(sent) == int(not reasons) and (bridge.controller.state is None) == bool(reasons)
    warned = [text for level, text in node.lines if level == 'warn' and 'RuntimeError' in text]
    assert len(warned) == int(failure not in ('approves', 'refuses'))


def test_dispatch_sample_covers_end_of_cctv_recovery(scenario):
    """Round 3: the last periodic sample still said cctv_lost when the dispatch followed."""
    replay, bridge, sent, _, now = scenario
    node = DiagNode(bridge, None)
    _, refresh = replay(auto_judge=votes(), recovering=True, auto_on=False)
    current = refresh(9_900_000_000)
    node._gazebo_dispatch_diag(current, current, node._state_data(current, current))
    periodic = node.samples()[-1]
    assert 'sample' not in periodic and periodic['manual_checks'] == ['cctv_lost'] and not sent
    current = refresh(10_000_000_000)
    assert bridge.auto_on(current, current)[0] and not sent
    current = refresh(10_200_000_000)
    # Less than one second after the periodic sample, so only the extra sample can show this.
    node._gazebo_dispatch_diag(current, current, node._state_data(current, current))
    event = node.samples()[-1]
    assert len(sent) == 1 and event['sim_ns'] == current
    assert event['sample'] == 'before_auto_dispatch'
    assert event['attempt_id'] == bridge.controller.state.mid
    assert event['auto_checks'] == event['manual_checks'] == []
