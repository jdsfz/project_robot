"""Rules of the C-to-A link (Nav2 goals, RobotStatus, odometry), without ROS."""

import json
import math
from types import SimpleNamespace as NS

import pytest

from robot_mission import a_link
from robot_mission.a_link import ALink, Cancel, CancelAll, pose_of, Send, startup_problems
from robot_mission.mission_bridge import MissionBridge, SimConfig

MS = 1_000_000
SEC = 1_000_000_000
POINTS = {'handover': [1.225, 0.9, 1.5708], 'base': [-2.0, -3.455, -1.5708]}
UUID = 'ab' * 16


def status(session='s1', **kw):
    fields = {'session': session, 'nav_state': 0, 'goal_id': '', 'stop_reason': 0,
              'pose_valid': True, 'pose': NS(position=NS(x=0.0, y=-3.2)),
              'battery_percent': 80.0, 'charging': False}
    return NS(**(fields | kw))


def ev(text):
    return json.loads(text)


def stops(lk, now, mono):
    """Events of one tick; a tick here never issues requests."""
    requests, events = lk.tick(now, mono)
    assert requests == []
    return events


@pytest.fixture
def link():
    logs = []
    lk = ALink(POINTS, log=lambda level, text: logs.append((level, text)))
    lk.logs = logs
    lk.on_status(status(), 10 * SEC, 10 * SEC)
    return lk


def move(lk, goal='m1/handover', point='handover', session='s1', ready=True, now=11 * SEC):
    data = {'kind': 'move', 'goal': goal, 'session': session, 'point': point,
            'mission_id': 'm1', 'observation_id': 'o1'}
    return lk.command(data, now, now, server_ready=ready)


def accepted(lk, goal='m1/handover', now=12 * SEC):
    move(lk, goal)
    return lk.goal_response(goal, True, UUID, now, now)


# ------------------------------------------------------------- goal poses
def test_point_becomes_map_pose_with_normalized_quaternion(link):
    requests, events = move(link)
    assert events == []
    (send,) = requests
    assert isinstance(send, Send) and send.goal == 'm1/handover'
    p = send.pose
    assert (p.frame_id, p.x, p.y) == ('map', 1.225, 0.9)
    assert p.qz == pytest.approx(math.sin(1.5708 / 2))
    assert p.qw == pytest.approx(math.cos(1.5708 / 2))
    assert math.hypot(p.qz, p.qw) == pytest.approx(1.0)


def test_map_frame_comes_from_the_setting():
    lk = ALink(POINTS, map_frame='site_map')
    assert all(p.frame_id == 'site_map' for p in lk.poses.values())


@pytest.mark.parametrize('point', [None, [], [1, 2], [1, 2, 3, 4], 'abc', [1, math.nan, 0],
                                   [1, math.inf, 0], [True, 0, 0], ['1', 0, 0]])
def test_invalid_point_is_refused(point):
    assert pose_of(point, 'map') is None
    with pytest.raises(ValueError):
        ALink({'handover': point})


def test_integer_point_is_accepted():
    assert pose_of([1, 2, 0], 'map').qw == 1.0


def test_unknown_point_is_rejected_and_not_sent(link):
    requests, events = move(link, point='somewhere')
    assert requests == []
    assert ev(events[0]) == {'event': 'rejected', 'session': 's1', 'goal': 'm1/handover',
                             'stamp_ns': 11 * SEC}


def test_missing_server_is_rejected_and_not_sent(link):
    requests, events = move(link, ready=False)
    assert requests == [] and ev(events[0])['event'] == 'rejected'


def test_old_session_move_is_rejected_under_the_current_session(link):
    requests, events = move(link, session='old')
    assert requests == []
    assert ev(events[0])['event'] == 'rejected' and ev(events[0])['session'] == 's1'


def test_duplicate_move_is_sent_once(link):
    assert len(move(link)[0]) == 1
    assert move(link) == ([], [])


@pytest.mark.parametrize('data', [{}, {'kind': 'move'}, {'kind': 'fly', 'goal': 'g'},
                                  {'kind': 'move', 'goal': 'g\nx'}, {'kind': 'move', 'goal': ''}])
def test_malformed_command_is_ignored(link, data):
    assert link.command(data, 1, 1, server_ready=True) == ([], [])


# --------------------------------------------------------- goal answers
def test_accepted_goal_is_mapped_to_its_nav2_uuid(link):
    requests, events = accepted(link)
    assert requests == []
    assert ev(events[0])['event'] == 'accepted'
    assert link.goal_map() == {'m1/handover': UUID}
    assert link.goal_of(UUID) == 'm1/handover' and link.goal_of('cd' * 16) == ''
    assert any('nav2_goal_id=' + UUID in text for _, text in link.logs)


def test_goal_refused_by_nav2_is_rejected(link):
    move(link)
    requests, events = link.goal_response('m1/handover', False, '', 12 * SEC, 12 * SEC)
    assert requests == [] and ev(events[0])['event'] == 'rejected'


def test_send_failure_is_rejected(link):
    move(link)
    (event,) = link.send_failed('m1/handover', 12 * SEC, 12 * SEC, 'timeout')
    assert ev(event)['event'] == 'rejected'


@pytest.mark.parametrize('code,event', [(4, 'success'), (5, 'canceled'), (6, 'aborted'),
                                        (0, 'aborted'), (2, 'aborted')])
def test_result_codes(link, code, event):
    accepted(link)
    (out,) = link.result('m1/handover', code, 13 * SEC, 13 * SEC)
    assert ev(out) == {'event': event, 'session': 's1', 'goal': 'm1/handover',
                       'stamp_ns': 13 * SEC}


def test_result_of_another_goal_is_not_read_as_the_current_one(link):
    accepted(link)
    assert link.result('other/handover', 4, 13 * SEC, 13 * SEC) == []
    assert link.result('m1/handover', 4, 13 * SEC, 13 * SEC) != []
    assert link.result('m1/handover', 4, 14 * SEC, 14 * SEC) == []  # only once


def test_robot_status_of_another_goal_id_is_not_a_result(link):
    accepted(link)
    _, events = link.on_status(status(nav_state=2, goal_id='cd' * 16), 13 * SEC, 13 * SEC)
    assert [ev(e)['event'] for e in events] == ['heartbeat']
    assert link.status_goal() == ('', 2)
    _, events = link.on_status(status(nav_state=2, goal_id=UUID), 14 * SEC, 14 * SEC)
    assert [ev(e)['event'] for e in events] == ['heartbeat']  # status never ends a goal
    assert link.status_goal() == ('m1/handover', 2)


# -------------------------------------------------------------- cancel
def test_every_cancel_of_an_active_goal_is_sent_again(link):
    accepted(link)
    cancel = {'kind': 'cancel', 'goal': 'm1/handover', 'session': 's1'}
    assert link.command(cancel, 1, 1, server_ready=True) == ([Cancel('m1/handover')], [])
    # The first one may have been lost; Nav2 cancels are idempotent.
    assert link.command(cancel, 1, 1, server_ready=True) == ([Cancel('m1/handover')], [])


def test_cancel_after_the_result_is_not_sent(link):
    accepted(link)
    link.result('m1/handover', 4, 13 * SEC, 13 * SEC)
    cancel = {'kind': 'cancel', 'goal': 'm1/handover', 'session': 's1'}
    assert link.command(cancel, 1, 1, server_ready=True) == ([], [])


@pytest.mark.parametrize('code,refused,level', [(0, False, 'info'), (3, False, 'info'),
                                                (1, True, 'error'), (2, True, 'error')])
def test_refused_cancel_of_a_live_goal_is_an_error(link, code, refused, level):
    accepted(link)
    assert link.cancel_response('m1/handover', code) is refused
    assert link.logs[-1][0] == level


def test_cancel_before_the_answer_is_sent_when_accepted(link):
    move(link)
    cancel = {'kind': 'cancel', 'goal': 'm1/handover', 'session': 's1'}
    assert link.command(cancel, 1, 1, server_ready=True) == ([], [])
    requests, events = link.goal_response('m1/handover', True, UUID, 12 * SEC, 12 * SEC)
    assert requests == [Cancel('m1/handover')] and ev(events[0])['event'] == 'accepted'


def test_cancel_without_a_handle_is_an_error_by_default(link):
    cancel = {'kind': 'cancel', 'goal': 'old/handover', 'session': 's1'}
    assert link.command(cancel, 1, 1, server_ready=True) == ([], [])
    assert link.logs[-1][0] == 'error' and 'cancel_all_on_unknown_goal' in link.logs[-1][1]


def test_cancel_without_a_handle_cancels_every_goal_when_allowed():
    lk = ALink(POINTS, cancel_all_on_unknown_goal=True)
    cancel = {'kind': 'cancel', 'goal': 'old/handover', 'session': 's1'}
    (request,) = lk.command(cancel, 1, 1, server_ready=True)[0]
    assert isinstance(request, CancelAll)


def test_cancel_answer_of_an_unknown_goal_is_a_warning(link):
    assert link.cancel_response('m1/handover', 1) is True
    assert link.logs[-1][0] == 'warn' and 'rejected' in link.logs[-1][1]


# ------------------------------------------------- unanswered goal requests
def test_unanswered_request_ends_as_rejected_after_the_timeout(link):
    move(link, now=11 * SEC)
    assert link.tick(12 * SEC, 12 * SEC) == ([], [])
    requests, events = link.tick(13 * SEC, 13 * SEC)   # send_timeout 2 s
    assert requests == [] and ev(events[0])['event'] == 'rejected'
    assert link._live() == []


def test_unanswered_request_no_longer_blocks_stopped(link):
    move(link, now=11 * SEC)
    still(link, 11 * SEC, 13 * SEC + 600 * MS)
    link.tick(13 * SEC, 13 * SEC)
    (out,) = stops(link, 13 * SEC + 600 * MS, 13 * SEC + 600 * MS)
    assert ev(out)['event'] == 'stopped'


def test_late_acceptance_is_canceled_at_once(link):
    move(link, now=11 * SEC)
    link.tick(13 * SEC, 13 * SEC)
    requests, events = link.goal_response('m1/handover', True, UUID, 14 * SEC, 14 * SEC)
    assert requests == [Cancel('m1/handover')] and events == []
    assert link.goal_of(UUID) == 'm1/handover'
    cancel = {'kind': 'cancel', 'goal': 'm1/handover', 'session': 's1'}
    assert link.command(cancel, 1, 1, server_ready=True) == ([Cancel('m1/handover')], [])
    assert link.result('m1/handover', 5, 15 * SEC, 15 * SEC) == []  # already rejected


def test_late_refusal_is_ignored(link):
    move(link, now=11 * SEC)
    link.tick(13 * SEC, 13 * SEC)
    assert link.goal_response('m1/handover', False, '', 14 * SEC, 14 * SEC) == ([], [])


def test_canceled_while_unanswered_reports_that_it_cannot_cancel(link):
    move(link, now=11 * SEC)
    link.command({'kind': 'cancel', 'goal': 'm1/handover', 'session': 's1'}, 1, 1,
                 server_ready=True)
    requests, _ = link.tick(13 * SEC, 13 * SEC)
    assert requests == [] and any(level == 'error' for level, _ in link.logs)
    lk = ALink(POINTS, cancel_all_on_unknown_goal=True)
    lk.on_status(status(), 10 * SEC, 10 * SEC)
    move(lk, now=11 * SEC)
    lk.command({'kind': 'cancel', 'goal': 'm1/handover', 'session': 's1'}, 1, 1,
               server_ready=True)
    requests, _ = lk.tick(13 * SEC, 13 * SEC)
    assert len(requests) == 1 and isinstance(requests[0], CancelAll)


def test_ended_goals_are_pruned():
    lk = ALink(POINTS)
    lk.on_status(status(), 1, 1)
    for i in range(a_link.MAX_ENDED + 20):
        goal, uuid_hex = f'm{i}/handover', f'{i:032x}'
        move(lk, goal, now=2 + i)
        lk.goal_response(goal, True, uuid_hex, 2 + i, 2 + i)
        lk.result(goal, 4, 3 + i, 3 + i)
    assert len(lk.goals) == a_link.MAX_ENDED + 1
    assert len(lk.uuids) == a_link.MAX_ENDED + 1
    assert f'm{a_link.MAX_ENDED + 19}/handover' in lk.goals and 'm0/handover' not in lk.goals


# ------------------------------------------------------------ stopped
def finished(lk, code=4, now=13 * SEC):
    accepted(lk)
    lk.result('m1/handover', code, now, now)


def still(lk, start, end, step=33 * MS, v=0.0):
    t = start
    while t <= end:
        lk.on_odom(v, 0.0, 0.0, t)
        t += step


def test_canceled_status_alone_is_not_stopped(link):
    accepted(link)
    link.on_status(status(nav_state=4, goal_id=UUID), 13 * SEC, 13 * SEC)
    still(link, 13 * SEC, 15 * SEC)
    assert stops(link, 15 * SEC, 15 * SEC) == []  # the action has not ended


def test_stopped_needs_odometry(link):
    finished(link)
    assert stops(link, 15 * SEC, 15 * SEC) == []


def test_stopped_after_the_hold_since_the_result(link):
    still(link, 12 * SEC, 13 * SEC)            # already still before the result
    finished(link, now=13 * SEC)
    still(link, 13 * SEC + 33 * MS, 13 * SEC + 400 * MS)
    assert stops(link, 13 * SEC + 400 * MS, 13 * SEC + 400 * MS) == []
    still(link, 13 * SEC + 433 * MS, 13 * SEC + 500 * MS)
    (out,) = stops(link, 13 * SEC + 520 * MS, 13 * SEC + 520 * MS)
    assert ev(out) == {'event': 'stopped', 'session': 's1', 'goal': 'm1/handover',
                       'stamp_ns': 13 * SEC + 520 * MS}


@pytest.mark.parametrize('v', [0.05, -0.03])
def test_moving_resets_the_hold(link, v):
    finished(link)
    still(link, 13 * SEC, 14 * SEC)
    link.on_odom(v, 0.0, 0.0, 14 * SEC + 33 * MS)
    still(link, 14 * SEC + 66 * MS, 14 * SEC + 400 * MS)
    assert stops(link, 14 * SEC + 400 * MS, 14 * SEC + 400 * MS) == []


def test_turning_in_place_is_not_stopped(link):
    finished(link)
    t = 13 * SEC
    while t < 15 * SEC:
        link.on_odom(0.0, 0.0, 0.5, t)
        t += 33 * MS
    assert stops(link, 15 * SEC, 15 * SEC) == []


def test_sideways_speed_counts(link):
    finished(link)
    t = 13 * SEC
    while t < 15 * SEC:
        link.on_odom(0.0, 0.05, 0.0, t)
        t += 33 * MS
    assert stops(link, 15 * SEC, 15 * SEC) == []


def test_stale_odometry_gives_no_stopped(link):
    finished(link)
    still(link, 13 * SEC, 14 * SEC)
    assert stops(link, 15 * SEC, 15 * SEC) == []  # last odom 1 s old


def test_no_stopped_while_another_goal_is_live(link):
    finished(link)
    still(link, 13 * SEC, 14 * SEC)
    move(link, 'm1/base', 'base', now=14 * SEC)
    assert stops(link, 14 * SEC, 14 * SEC) == []


def test_rejected_goal_can_get_stop_evidence(link):
    move(link, point='nowhere')
    still(link, 11 * SEC, 12 * SEC)
    (out,) = stops(link, 12 * SEC, 12 * SEC)
    assert ev(out)['event'] == 'stopped' and ev(out)['goal'] == 'm1/handover'


# ------------------------------------------------------ status and session
def test_heartbeat_per_status_uses_c_time_and_increases(link):
    _, a = link.on_status(status(), 20 * SEC, 20 * SEC)
    _, b = link.on_status(status(), 20 * SEC, 20 * SEC)
    assert ev(a[0]) == {'event': 'heartbeat', 'session': 's1', 'goal': '',
                        'stamp_ns': 20 * SEC}
    assert ev(b[0])['stamp_ns'] == 20 * SEC + 1


def test_clock_going_back_is_logged_and_heartbeats_follow_it(link):
    link.on_status(status(), 50 * SEC, 50 * SEC)
    _, events = link.on_status(status(), 5 * SEC, 51 * SEC)
    assert ev(events[0])['stamp_ns'] == 5 * SEC
    assert link.logs[-1][0] == 'error' and 'went back' in link.logs[-1][1]


def test_stopped_is_logged_once_as_c_judgement(link):
    finished(link)
    still(link, 13 * SEC, 14 * SEC)
    stops(link, 14 * SEC, 14 * SEC)
    stops(link, 14 * SEC + 100 * MS, 14 * SEC + 100 * MS)
    notes = [text for _, text in link.logs if 'C judgement' in text]
    assert len(notes) == 1 and 'C-A1 #4' in notes[0]


def test_turn_threshold_is_a_setting():
    lk = ALink(POINTS, stop_turn_radps=1.0)
    lk.on_status(status(), 10 * SEC, 10 * SEC)
    accepted(lk)
    lk.result('m1/handover', 4, 13 * SEC, 13 * SEC)
    t = 13 * SEC
    while t <= 14 * SEC:
        lk.on_odom(0.0, 0.0, 0.5, t)
        t += 33 * MS
    assert len(stops(lk, 14 * SEC, 14 * SEC)) == 1


@pytest.mark.parametrize('default,value,out', [
    (2.0, 2, 2.0), (2.0, 2.5, 2.5), (5, 5.0, 5), (5, 5.5, 5.5), (True, 1, 1),
    ('map', 3, 3), (None, [1, 2, 3], [1, 2, 3]), (2.0, 'x', 'x')])
def test_coerce(default, value, out):
    result = a_link.coerce(default, value)
    assert result == out and type(result) is type(out)


def test_status_stamp_is_never_used(link):
    msg = status(header=NS(stamp=NS(sec=1_797_000_000, nanosec=0)))
    _, events = link.on_status(msg, 20 * SEC, 20 * SEC)
    assert ev(events[0])['stamp_ns'] == 20 * SEC


@pytest.mark.parametrize('session', ['', None, 'a\nb', 'x' * 257])
def test_status_without_valid_session_is_ignored(link, session):
    assert link.on_status(status(session=session), 20 * SEC, 20 * SEC) == ([], [])


def test_session_change_keeps_old_goal_session_and_cancels_it(link):
    accepted(link)
    requests, events = link.on_status(status(session='s2'), 13 * SEC, 13 * SEC)
    assert requests == [Cancel('m1/handover')]
    assert ev(events[0])['session'] == 's2'
    (out,) = link.result('m1/handover', 4, 14 * SEC, 14 * SEC)
    assert ev(out)['session'] == 's1'  # the bridge drops it: never a success for s2


def test_readiness_values(link):
    r = link.readiness(10 * SEC)
    assert r == {'battery': 0.8, 'sensors_ok': True, 'robot_xy': (0.0, -3.2),
                 'pose_valid': True, 'stop_reason': 0, 'charging': False}


@pytest.mark.parametrize('kw,key,value', [
    ({'battery_percent': math.nan}, 'battery', None),
    ({'battery_percent': 150.0}, 'battery', None),
    ({'pose_valid': False}, 'sensors_ok', False),
    ({'pose_valid': False}, 'robot_xy', None),
    ({'stop_reason': 2}, 'sensors_ok', False),
    ({'stop_reason': 2}, 'stop_reason', 2),
    ({'charging': True}, 'charging', True),
])
def test_readiness_unknown_or_unsafe(link, kw, key, value):
    link.on_status(status(**kw), 20 * SEC, 20 * SEC)
    assert link.readiness(20 * SEC)[key] == value


def test_status_outage_makes_everything_unknown(link):
    assert link.fresh(12 * SEC)
    assert not link.fresh(12 * SEC + 1)
    assert set(link.readiness(13 * SEC).values()) == {None}


# ------------------------------------------------------------ start checks
GOOD = {'sim_defaults': [], 'points': POINTS, 'map_frame': 'map',
        'nav_action': '/navigate_to_pose', 'status_timeout_sec': 2.0,
        'stop_speed_mps': 0.02, 'stop_hold_sec': 0.5}


def test_mock_starts_without_points():
    mock = GOOD | {'points': {}, 'sim_defaults': ['map_version']}
    assert startup_problems('mock', **mock) == []


@pytest.mark.parametrize('env', ['gazebo', 'real'])
def test_real_settings_start(env):
    assert startup_problems(env, **GOOD) == []


@pytest.mark.parametrize('change,word', [
    ({'sim_defaults': ['handover_point']}, 'sim_handover_point'),
    ({'sim_defaults': ['map_version']}, 'sim_map_version'),
    ({'sim_defaults': ['config_version']}, 'sim_config_version'),
    ({'points': {'handover': POINTS['handover']}}, 'point_base'),
    ({'points': {'base': POINTS['base'], 'handover': None}}, 'point_handover'),
    ({'map_frame': ''}, 'map_frame'),
    ({'nav_action': ' '}, 'nav_action'),
    ({'status_timeout_sec': 0.0}, 'status_timeout_sec'),
    ({'stop_speed_mps': -1.0}, 'stop_speed_mps'),
    ({'stop_hold_sec': math.nan}, 'stop_hold_sec'),
])
def test_unsafe_settings_refuse_start(change, word):
    problems = startup_problems('gazebo', **(GOOD | change))
    assert problems and any(word in p for p in problems)


@pytest.mark.parametrize('change,word', [
    ({'sim_unset': ['loaded']}, 'sim_loaded'),
    ({'sim_unset': ['stop_timeout_ns']}, 'sim_stop_timeout_ns'),
    ({'demo_approve_once': True}, 'demo_approve_once'),
    ({'stop_turn_radps': 0.0}, 'stop_turn_radps'),
])
def test_more_unsafe_settings_refuse_start(change, word):
    assert any(word in p for p in startup_problems('gazebo', **(GOOD | change)))


def test_sim_time_is_refused_only_on_the_robot():
    assert startup_problems('gazebo', **(GOOD | {'use_sim_time': True})) == []
    assert any('use_sim_time' in p
               for p in startup_problems('real', **(GOOD | {'use_sim_time': True})))


def test_unknown_env_refuses():
    assert startup_problems('Gazebo', **GOOD)


# ---------------------------------------------- whole loop with the bridge
class Loop:
    """MissionBridge wired to ALink the way mission_node wires them, without ROS."""

    def __init__(self):
        self.now = 10 * SEC
        self.ready, self.obs_id = True, 'ob-1'
        self.requests, self.queue = [], []
        self.link = ALink(POINTS)
        cfg = SimConfig(handover_point='bay_1', map_version='classroom_v1',
                        config_version='c1', min_battery=0.2,
                        heartbeat_freshness_ns=2 * SEC)
        self.logs = []
        self.bridge = MissionBridge(':memory:', publish=self.publish,
                                    log=lambda level, text: self.logs.append((level, text)),
                                    command_ready=lambda: self.ready, config=cfg,
                                    robot_inputs=self.link.readiness,
                                    on_close=lambda mid: self.link.close_mission(mid, self.now))

    def publish(self, data):
        requests, events = self.link.command(data, self.now, self.now,
                                             server_ready=self.ready)
        self.requests += requests
        self.queue += events

    def drain(self):
        while self.queue:
            self.bridge.on_status(self.queue.pop(0), self.now, self.now)

    def feed(self, pair_or_events):
        if isinstance(pair_or_events, tuple):
            self.requests += pair_or_events[0]
            pair_or_events = pair_or_events[1]
        self.queue += pair_or_events
        self.drain()

    def step(self, ms=100, **kw):
        self.now += ms * MS
        self.feed(self.link.on_status(status(**kw), self.now, self.now))
        self.link.on_odom(0.0, 0.0, 0.0, self.now)
        self.feed(self.link.tick(self.now, self.now))
        self.bridge.tick(self.now, self.now)
        self.drain()
        self.frame()  # B keeps reporting the same worker

    def frame(self):
        def ppe(value):
            return NS(state=value, confirmed_state=value,
                      confidence=0.9 if value else 0.0, reason='')
        stamp = NS(sec=self.now // SEC, nanosec=self.now % SEC)
        until = NS(sec=self.now // SEC + 1, nanosec=self.now % SEC)
        ob = NS(observation_id=self.obs_id, track_id=1, track_state=1, last_seen=stamp,
                valid_until=until, position_valid=True, position=NS(x=2.5, y=-2.5, z=0.0),
                helmet=ppe(2), vest=ppe(0), gloves=ppe(0))
        self.bridge.on_frame(NS(header=NS(stamp=stamp, frame_id='map'), camera_id='cam',
                                session_id='b0', source_status=1, observations=[ob]),
                             self.now, self.now)
        self.drain()

    @property
    def state(self):
        return self.bridge.controller.state


@pytest.fixture
def loop():
    lp = Loop()
    yield lp
    lp.bridge.close()


def dispatched(lp, **kw):
    lp.step(**kw)
    ok, detail = lp.bridge.approve(lp.now, lp.now)
    lp.drain()
    return ok, detail


def test_full_trip_to_receipt(loop):
    assert dispatched(loop)[0]
    (send,) = loop.requests
    assert isinstance(send, Send) and send.goal.endswith('/handover')
    loop.feed(loop.link.goal_response(send.goal, True, UUID, loop.now, loop.now))
    assert loop.state.phase == 'moving'
    loop.step()
    loop.feed(loop.link.result(send.goal, 4, loop.now, loop.now))
    assert loop.state.phase == 'await_stop'
    for _ in range(8):
        loop.step()
    assert loop.state.phase == 'receipt'


def test_nav2_failure_reaches_the_operator(loop):
    assert dispatched(loop)[0]
    goal = loop.requests[0].goal
    loop.feed(loop.link.goal_response(goal, True, UUID, loop.now, loop.now))
    loop.step()
    loop.feed(loop.link.result(goal, 6, loop.now, loop.now))
    assert loop.state.result == 'aborted'
    for _ in range(8):
        loop.step()
    assert loop.state.phase == 'operator_wait' and loop.state.reason == 'goal_aborted'


def test_nan_battery_holds_dispatch(loop):
    ok, detail = dispatched(loop, battery_percent=math.nan)
    assert not ok and 'battery_unknown' in detail and loop.requests == []


def test_low_battery_and_safety_stop_hold_dispatch(loop):
    ok, detail = dispatched(loop, battery_percent=10.0, stop_reason=2)
    assert not ok and 'battery_low' in detail and 'sensors' in detail


def test_invalid_pose_holds_dispatch(loop):
    ok, detail = dispatched(loop, pose_valid=False)
    assert not ok and 'sensors' in detail


def test_missing_action_server_holds_dispatch(loop):
    loop.ready = False
    ok, detail = dispatched(loop)
    assert not ok and 'robot_ready' in detail


def test_status_outage_cancels_the_live_goal(loop):
    assert dispatched(loop)[0]
    goal = loop.requests[0].goal
    loop.feed(loop.link.goal_response(goal, True, UUID, loop.now, loop.now))
    loop.now += 3 * SEC   # no RobotStatus for 3 s
    loop.bridge.tick(loop.now, loop.now)
    loop.drain()
    assert Cancel(goal) in loop.requests


def test_cancel_lost_in_an_outage_is_sent_again_after_recovery(loop):
    assert dispatched(loop)[0]
    goal = loop.requests[0].goal
    loop.feed(loop.link.goal_response(goal, True, UUID, loop.now, loop.now))
    assert loop.bridge.cancel(loop.now, loop.now) == (True, 'requested')
    loop.drain()
    first = loop.requests.count(Cancel(goal))
    assert first == 1   # suppose this request is lost on the way
    loop.now += 3 * SEC  # outage: no RobotStatus
    loop.bridge.tick(loop.now, loop.now)
    loop.drain()
    loop.step()         # A is back
    loop.step()
    assert loop.requests.count(Cancel(goal)) == first + 1


def test_a_restart_never_turns_the_old_goal_into_success(loop):
    assert dispatched(loop)[0]
    goal = loop.requests[0].goal
    loop.feed(loop.link.goal_response(goal, True, UUID, loop.now, loop.now))
    loop.step(session='s2')
    loop.feed(loop.link.result(goal, 4, loop.now, loop.now))
    for _ in range(10):
        loop.step(session='s2')
    # The old goal's own result is recorded, but the lock never lets it count.
    assert loop.state.recovering and loop.state.phase not in ('receipt', 'completed')
    assert Cancel(goal) in loop.requests
    assert loop.bridge.recover(loop.now, loop.now)[0]
    assert loop.state.phase == 'cancelled' and not loop.state.received


def test_operator_cancel_ends_after_result_and_stop(loop):
    assert dispatched(loop)[0]
    goal = loop.requests[0].goal
    loop.feed(loop.link.goal_response(goal, True, UUID, loop.now, loop.now))
    assert loop.bridge.cancel(loop.now, loop.now) == (True, 'requested')
    loop.drain()
    assert Cancel(goal) in loop.requests
    loop.step()
    assert loop.state.phase == 'cancelling'   # RobotStatus CANCELED is not enough
    loop.feed(loop.link.result(goal, 5, loop.now, loop.now))
    for _ in range(8):
        loop.step()
    assert loop.state.phase == 'cancelled'


# ------------------------------------------------------- recovery lock release
def outage_then_cancel(lp, moving=0.18):
    """Approve and move, lose RobotStatus for 2.5 s: C locks and cancels."""
    assert dispatched(lp)[0]
    goal = lp.requests[0].goal
    lp.feed(lp.link.goal_response(goal, True, UUID, lp.now, lp.now))
    for _ in range(25):
        lp.now += 100 * MS
        lp.link.on_odom(moving, 0.0, 0.0, lp.now)
        lp.feed(lp.link.tick(lp.now, lp.now))
        lp.bridge.tick(lp.now, lp.now)
        lp.drain()
        lp.frame()
    assert lp.state.recovering and Cancel(goal) in lp.requests
    return goal


def moved(lp, steps, **kw):
    """Step with RobotStatus while the robot keeps moving."""
    for _ in range(steps):
        lp.now += 100 * MS
        lp.feed(lp.link.on_status(status(**kw), lp.now, lp.now))
        lp.link.on_odom(0.18, 0.0, 0.0, lp.now)
        lp.feed(lp.link.tick(lp.now, lp.now))
        lp.bridge.tick(lp.now, lp.now)
        lp.drain()
        lp.frame()


def test_recover_after_an_outage_allows_a_new_approval(loop):
    goal = outage_then_cancel(loop)
    loop.feed(loop.link.result(goal, 5, loop.now, loop.now))
    for _ in range(10):
        loop.step()
    sent = len(loop.requests)
    ok, message = loop.bridge.recover(loop.now, loop.now)
    assert ok and message.startswith('recovered: mission ') and 'cancelled' in message
    assert loop.state.phase == 'cancelled' and not loop.state.recovering
    for _ in range(10):
        loop.step()
    assert len(loop.requests) == sent          # nothing resumes by itself
    assert loop.bridge.approve(loop.now, loop.now) == (False, 'observation_already_used')
    loop.obs_id = 'ob-2'                       # B reports the worker again
    loop.step()
    ok, _ = loop.bridge.approve(loop.now, loop.now)
    loop.drain()
    assert ok and isinstance(loop.requests[-1], Send) and loop.requests[-1].goal != goal


def test_recover_after_an_a_restart(loop):
    goal = outage_then_cancel(loop)
    for _ in range(3):
        loop.step(session='s2')              # A came back as a new session
    loop.feed(loop.link.result(goal, 5, loop.now, loop.now))
    for _ in range(10):
        loop.step(session='s2')
    assert loop.bridge.recover(loop.now, loop.now)[0]
    assert loop.state.phase == 'cancelled'


def test_recover_is_refused_without_stop_evidence(loop):
    goal = outage_then_cancel(loop)
    loop.feed(loop.link.result(goal, 5, loop.now, loop.now))
    moved(loop, 10)
    assert loop.bridge.recover(loop.now, loop.now) == (False, 'refused: stop_evidence')
    assert loop.state.recovering


def test_recover_is_refused_while_the_result_is_pending(loop):
    outage_then_cancel(loop)
    for _ in range(10):
        loop.step()
    ok, message = loop.bridge.recover(loop.now, loop.now)
    assert not ok and 'result_pending' in message and loop.state.recovering


def test_recover_is_refused_while_a_is_unreachable(loop):
    goal = outage_then_cancel(loop)
    loop.feed(loop.link.result(goal, 5, loop.now, loop.now))
    for _ in range(10):
        loop.step()
    loop.ready = False
    ok, message = loop.bridge.recover(loop.now, loop.now)
    assert not ok and 'robot_not_ready' in message


def test_recover_is_refused_without_a_lock(loop):
    assert loop.bridge.recover(loop.now, loop.now) == (False, 'refused: no_open_mission')
    assert dispatched(loop)[0]
    ok, message = loop.bridge.recover(loop.now, loop.now)
    assert not ok and message.startswith('refused: not_locked')


def test_stop_evidence_refreshes_keep_two_rows(loop):
    goal = outage_then_cancel(loop)
    loop.feed(loop.link.result(goal, 5, loop.now, loop.now))
    db = loop.bridge.controller.db
    loop.step()
    before = db.execute('SELECT count(*) FROM events').fetchone()[0]
    for _ in range(50):
        loop.step()
    rows = db.execute('SELECT event FROM events WHERE seq>? ORDER BY seq',
                      (before,)).fetchall()
    assert len(rows) <= 2
    assert loop.bridge.controller._stopped(loop.state, loop.now)


def test_stopped_is_repeated_at_most_every_half_second():
    lk = ALink(POINTS)
    lk.on_status(status(), 10 * SEC, 10 * SEC)
    finished(lk)
    still(lk, 13 * SEC, 14 * SEC - 1)
    t, sent = 14 * SEC, 0
    while t < 16 * SEC:
        lk.on_odom(0.0, 0.0, 0.0, t)
        sent += len(stops(lk, t, t))
        t += 100 * MS
    assert sent == 4


def test_wrong_session_warning_is_rate_limited(loop):
    assert dispatched(loop)[0]
    goal = loop.requests[0].goal
    loop.feed(loop.link.goal_response(goal, True, UUID, loop.now, loop.now))
    loop.feed(loop.link.result(goal, 4, loop.now, loop.now))
    for _ in range(10):
        loop.step()
    loop.bridge.cancel(loop.now, loop.now)
    for _ in range(150):
        loop.bridge.on_status(json.dumps({'event': 'stopped', 'session': 'old',
                                          'goal': goal, 'stamp_ns': loop.now}),
                              loop.now, loop.now)
        loop.now += 100 * MS
    warnings = [t for _, t in loop.logs if 'wrong session' in t]
    assert len(warnings) == 2 and 'repeated' in warnings[1]


def test_no_stopped_warning_once_the_mission_is_closed(loop):
    goal = outage_then_cancel(loop)
    for _ in range(3):
        loop.step(session='s2')
    loop.feed(loop.link.result(goal, 5, loop.now, loop.now))
    for _ in range(10):
        loop.step(session='s2')
    assert loop.bridge.recover(loop.now, loop.now)[0]
    loop.logs.clear()
    for _ in range(200):                       # 20 s of the old goal's stop
        loop.step(session='s2')
    assert not any('wrong session' in t for _, t in loop.logs)


def test_session_log_names_a_not_mock(loop):
    loop.step()
    assert any(t == 'A session=s1' for _, t in loop.logs)


def test_module_has_no_ros_imports():
    src = open(a_link.__file__, encoding='utf-8').read()
    assert 'rclpy' not in src and 'import nav2' not in src


# ------------------------------------------------- late and unknown acceptance
def late(lk, now=14 * SEC):
    move(lk, now=11 * SEC)
    lk.tick(13 * SEC, 13 * SEC)            # timed out: rejected
    return lk.goal_response('m1/handover', True, UUID, now, now)


def test_late_goal_is_live_and_holds_stopped_until_its_result(link):
    late(link)
    assert link._live() == ['m1/handover']
    still(link, 14 * SEC, 16 * SEC)
    requests, events = link.tick(16 * SEC, 16 * SEC)
    assert events == []                     # no stopped while it may still move
    link.result('m1/handover', 5, 16 * SEC, 16 * SEC)
    assert link._live() == []
    assert stops(link, 16 * SEC + 400 * MS, 16 * SEC + 400 * MS) == []  # hold restarts
    still(link, 16 * SEC, 16 * SEC + 600 * MS)
    (out,) = stops(link, 16 * SEC + 600 * MS, 16 * SEC + 600 * MS)
    assert ev(out)['event'] == 'stopped' and ev(out)['goal'] == 'm1/handover'


def test_late_goal_is_canceled_again_until_its_result(link):
    assert late(link)[0] == [Cancel('m1/handover')]
    assert link.tick(14 * SEC + 500 * MS, 14 * SEC + 500 * MS)[0] == []   # not too often
    assert link.tick(15 * SEC, 15 * SEC)[0] == [Cancel('m1/handover')]
    assert link.tick(15 * SEC + 900 * MS, 15 * SEC + 900 * MS)[0] == []
    assert link.tick(16 * SEC, 16 * SEC)[0] == [Cancel('m1/handover')]
    assert link.result('m1/handover', 5, 16 * SEC, 16 * SEC) == []      # no event
    assert link.tick(20 * SEC, 20 * SEC)[0] == []


def test_late_goal_is_never_pruned():
    lk = ALink(POINTS)
    lk.on_status(status(), 10 * SEC, 10 * SEC)
    late(lk)
    for i in range(a_link.MAX_ENDED + 5):
        goal = f'x{i}/handover'
        move(lk, goal, now=20 * SEC)
        lk.goal_response(goal, False, '', 20 * SEC, 20 * SEC)
    assert 'm1/handover' in lk.goals and lk.goal_of(UUID) == 'm1/handover'


def test_acceptance_of_an_unknown_goal_is_canceled_until_its_result(link):
    requests, events = link.goal_response('gone/handover', True, UUID, 14 * SEC, 14 * SEC)
    assert requests == [Cancel('gone/handover')] and events == []
    assert link.tick(15 * SEC, 15 * SEC)[0] == [Cancel('gone/handover')]
    assert link.result('gone/handover', 5, 15 * SEC, 15 * SEC) == []
    assert link.tick(17 * SEC, 17 * SEC)[0] == []


def test_refusal_of_an_unknown_goal_is_ignored(link):
    assert link.goal_response('gone/handover', False, '', 14 * SEC, 14 * SEC) == ([], [])
    assert 'gone/handover' not in link.goals


def _to_receipt(lp):
    assert dispatched(lp)[0]
    send = lp.requests[-1]
    lp.feed(lp.link.goal_response(send.goal, True, UUID, lp.now, lp.now))
    lp.step()
    lp.feed(lp.link.result(send.goal, 4, lp.now, lp.now))
    for _ in range(8):
        lp.step()
    assert lp.state.phase == 'receipt'
    return send


def test_receive_sends_the_return_goal_to_base_through_the_link(loop):
    _to_receipt(loop)
    ok, message = loop.bridge.receive(loop.now, loop.now)
    assert ok and message.startswith('received: ')
    sends = [r for r in loop.requests if isinstance(r, Send)]
    assert len(sends) == 2 and sends[-1].goal.endswith('/base')
    assert (sends[-1].pose.x, sends[-1].pose.y) == (-2.0, -3.455)
    loop.feed(loop.link.goal_response(sends[-1].goal, True, 'ef' * 16, loop.now, loop.now))
    loop.step()
    loop.feed(loop.link.result(sends[-1].goal, 4, loop.now, loop.now))
    for _ in range(8):
        loop.step()
    assert loop.state.phase == 'completed'
    assert len([r for r in loop.requests if isinstance(r, Send)]) == 2


def test_close_on_site_cancels_once_and_frees_the_stop_judgement(loop):
    assert dispatched(loop)[0]
    goal = loop.requests[-1].goal
    loop.feed(loop.link.goal_response(goal, True, UUID, loop.now, loop.now))
    for _ in range(3):
        loop.step(session='s2')            # A restarted: the old result never comes
    assert loop.state.recovering
    before = loop.requests.count(Cancel(goal))
    ok, message = loop.bridge.close_on_site(True, loop.now, loop.now)
    assert ok and message.endswith('cancel sent again, no move sent')
    assert loop.requests.count(Cancel(goal)) == before + 1
    assert loop.link.goals[goal]['state'] == 'closed' and goal not in loop.link._live()
    for _ in range(5):
        loop.step(session='s2')
    assert len([r for r in loop.requests if isinstance(r, Send)]) == 1
    # A new approval: the next mission gets its stop evidence and reaches receipt.
    loop.obs_id = 'ob-2'
    ok, _ = dispatched(loop, session='s2')
    assert ok
    send = loop.requests[-1]
    assert isinstance(send, Send) and send.goal != goal
    loop.feed(loop.link.goal_response(send.goal, True, 'ab' * 16, loop.now, loop.now))
    loop.step(session='s2')
    loop.feed(loop.link.result(send.goal, 4, loop.now, loop.now))
    for _ in range(8):
        loop.step(session='s2')
    assert loop.state.phase == 'receipt' and not loop.state.recovering
    # A late result of the closed goal changes nothing.
    assert loop.link.result(goal, 4, loop.now, loop.now) == []


def test_close_mission_ends_an_unanswered_request_so_a_late_acceptance_is_canceled():
    lk = ALink(POINTS)
    lk.on_status(status(), 10 * SEC, 10 * SEC)
    move(lk)
    assert lk.close_mission('m1', 12 * SEC) == ['m1/handover']
    assert lk._live() == []
    requests, events = lk.goal_response('m1/handover', True, UUID, 13 * SEC, 13 * SEC)
    assert requests == [Cancel('m1/handover')] and events == []
