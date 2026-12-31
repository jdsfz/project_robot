"""Offline Gazebo approval replay. Commands stay in memory, no ROS node or model calls."""
from copy import deepcopy
from dataclasses import fields, replace
import json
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
               verdict='proceed', recovering=False, confirmed=True, ambiguous=False):
        nonlocal server_ready
        server_ready = ready
        base = points['base'][:2]
        status = NS(session='sim', battery_percent=percent, pose_valid=pose, stop_reason=0,
                    pose=NS(position=NS(x=base[0], y=base[1])))
        judge = NS(update=lambda ctx: dict(internet_ok=internet, api=verdict))
        control = OnboardControl(judge, NS(submit=lambda event: None), base_xy=base,
                                 start_mono=0, require_position=True)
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
        control.cctv = NS(state=lambda mono: dual.health(now, mono))
        bridge.on_frame(frame, now, now)
        bridge.onboard = control.block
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
