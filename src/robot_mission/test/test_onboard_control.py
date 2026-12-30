"""
실물 전용 온보드 판단 (onboard_control 과 MissionBridge.onboard_return) 의 핵심 동작.

네트워크·ROS·실물 없이 가짜 판단기와 가짜 기록기만 쓴다. 시간과 사유 이름은 C 임의, 다른 파트 미합의.
"""

import time
from types import SimpleNamespace as NS

import pytest
from robot_mission import onboard_control as oc
from robot_mission.mission_bridge import MissionBridge, ONBOARD_OPERATOR
from test_mission_node import GAZEBO, own, ros, Run  # noqa: F401 - ros is a fixture

SEC = oc.SEC


@pytest.fixture(autouse=True)
def isolated_ros(monkeypatch):
    """노드를 만드는 시험은 이 PC 안, 시험 전용 도메인에서만 돈다 (번호는 C 임의, 다른 파트 미합의)."""
    monkeypatch.setenv('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST')
    monkeypatch.setenv('ROS_DOMAIN_ID', '82')
    monkeypatch.delenv('ROS_STATIC_PEERS', raising=False)


OK = {'internet_ok': True, 'api': 'proceed', 'local': 'proceed',
      'api_reason': 'a', 'local_reason': 'l'}


class Judge:
    """가짜 OnboardInference: result 를 그대로 돌려준다."""

    def __init__(self, **result):
        self.result, self.seen, self.closed = {**OK, **result}, [], False

    def update(self, context):
        self.seen.append(context)
        if self.result.get('raise'):
            raise RuntimeError('judge broke')
        return dict(self.result)

    def close(self):
        self.closed = True


class Feed:
    def __init__(self):
        self.events, self.closed = [], False

    def submit(self, event):
        self.events.append(event)

    def close(self):
        self.closed = True


class Rig:
    """OnboardControl 하나와 그 시계. tick 은 CCTV 새 프레임 한 장과 update 한 번이다."""

    def __init__(self, **result):
        self.judge, self.feed, self.mono, self.n = Judge(**result), Feed(), 100 * SEC, 0
        self.control = oc.OnboardControl(self.judge, self.feed, base_xy=(0.0, 0.0),
                                         start_mono=self.mono)
        self.cctv = True

    def tick(self, sec=0.1, **context):
        self.mono += int(sec * SEC)
        if self.cctv:
            self.n += 1
            self.control.on_image(self.n, b'frame %d' % self.n, self.mono)
        context.setdefault('robot_xy', (0.0, 0.0))
        return self.control.update(self.mono, **context)

    def run(self, sec, **context):
        for _ in range(int(sec * 10)):
            event = self.tick(**context)
        return event

    @property
    def block(self):
        return self.control.block(self.mono)


# ---- CCTV 신선도

def test_cctv_counts_only_new_frames():
    c, t = oc.CctvMonitor(), 10 * SEC
    assert c.state(t) == 'none'
    assert c.on_image(1, b'a', t) and c.state(t) == 'ok'
    assert not c.on_image(2, b'a', t + SEC)             # 같은 내용: 멈춘 화면
    assert not c.on_image(1, b'b', t + SEC)             # 같은 시각표: 중복
    assert c.state(t + 2 * SEC - 1) == 'ok'
    assert c.state(t + 2 * SEC) == 'frozen'             # 오긴 오지만 새 장면이 없다
    assert c.state(t + 3 * SEC) == 'silent'             # 아무것도 오지 않는다
    assert c.on_image(0, b'c', t + 4 * SEC) and c.on_image(0, b'd', t + 4 * SEC)   # 시각표 없음
    assert c.state(t + 4 * SEC) == 'ok'


def test_at_base_and_local_only_helpers():
    assert oc.at_base((0.3, 0.4), (0.0, 0.0)) and not oc.at_base((0.4, 0.4), (0.0, 0.0))
    assert not oc.at_base(None, (0.0, 0.0)) and not oc.at_base((0.0, 0.0), None)
    assert not oc.at_base((float('nan'), 0.0), (0.0, 0.0))
    assert oc.ros_local_only({'ROS_AUTOMATIC_DISCOVERY_RANGE': 'LOCALHOST'})
    assert not oc.ros_local_only({})
    assert not oc.ros_local_only({'ROS_AUTOMATIC_DISCOVERY_RANGE': 'SUBNET'})
    assert not oc.ros_local_only({'ROS_AUTOMATIC_DISCOVERY_RANGE': 'LOCALHOST',
                                  'ROS_STATIC_PEERS': '10.0.0.2'})
    assert oc.loopback('127.0.0.1') and not oc.loopback('0.0.0.0') and not oc.loopback('')


# ---- 시작 직후, 상실, 깜박임

def test_before_the_first_update_every_dispatch_is_blocked():
    assert Rig().block == ('', oc.CHECKING, '')


def test_first_internet_check_is_not_a_loss_but_blocks_every_dispatch():
    r = Rig(internet_ok=False, api='unavailable', local='unavailable')
    event = r.run(9.9)
    assert r.block == ('', oc.CHECKING, '') and event['action'] == 'hold'
    r.judge.result = dict(OK)
    r.tick()
    assert r.block == ('', '', '')                       # 확인됐다: 상실이 아니었다
    r.judge.result = {**OK, 'internet_ok': False}
    r.tick()
    assert r.block == ('', '', oc.INTERNET_LOST)        # 한 번 확인된 뒤의 False 는 바로 상실


def test_internet_never_confirmed_is_a_loss_after_the_grace():
    r = Rig(internet_ok=False)
    r.run(10.0)
    assert r.block == ('', '', oc.INTERNET_LOST)


def test_cctv_never_seen_frozen_or_silent_is_a_loss():
    r = Rig()
    r.cctv = False
    assert r.run(9.9)['cctv_ok'] is False and r.block == ('', oc.CHECKING, '')
    r.tick()
    assert r.block == ('', '', oc.CCTV_LOST)
    r = Rig()
    r.tick()
    for _ in range(25):                                  # 같은 장면만 계속 온다
        r.mono += SEC // 10
        r.control.on_image(r.n, b'frame %d' % r.n, r.mono)
        event = r.control.update(r.mono, robot_xy=(0.0, 0.0))
    assert r.block == ('', '', oc.CCTV_LOST) and '멈춤' in event['reason']
    r = Rig()
    r.tick()
    r.cctv = False
    assert '오지 않음' in r.run(2.5)['reason'] and r.block == ('', '', oc.CCTV_LOST)


def test_a_flickering_link_stays_lost_until_it_held_for_the_whole_time():
    r = Rig()
    r.tick()
    r.judge.result = {**OK, 'internet_ok': False}
    r.tick()
    r.judge.result = dict(OK)
    assert '회복 확인 중' in r.run(9.9)['reason'] and r.block[2] == oc.INTERNET_LOST
    r.judge.result = {**OK, 'internet_ok': False}       # 다시 끊김: 처음부터 다시 센다
    r.tick()
    r.judge.result = dict(OK)
    r.run(9.9)
    assert r.block[2] == oc.INTERNET_LOST
    r.run(0.3)
    assert r.block == ('', '', '')


def test_a_stopped_update_counts_as_lost():
    r = Rig()
    r.tick()
    assert r.control.block(r.mono + oc.STALE_NS - 1) == ('', '', '')
    assert r.control.block(r.mono + oc.STALE_NS) == ('', '', oc.STALE)


def test_a_broken_judge_or_feed_never_raises_and_ends_as_lost():
    r = Rig()
    r.feed.submit = lambda event: 1 / 0
    r.judge.result['raise'] = True
    assert r.run(10.0)['internet_ok'] is False and r.block[2] == oc.INTERNET_LOST


# ---- 모델 의견

def test_api_decides_and_local_is_only_recorded():
    r = Rig(api='hold', local='proceed')
    event = r.tick(candidate_id='cam/s/1')
    assert r.block == (oc.HOLD, '', '') and event['action'] == 'hold'
    assert (event['api'], event['local']) == ('hold', 'proceed')
    r.judge.result = {**OK, 'api': 'proceed', 'local': 'hold'}
    assert r.tick(candidate_id='cam/s/1')['action'] == 'proceed' and r.block == ('', '', '')


def test_local_proceed_does_not_dispatch_while_the_api_is_awaited():
    r = Rig(api='unavailable', local='proceed')
    event = r.run(14.9, candidate_id='cam/s/1')
    assert r.block == (oc.API_WAIT, '', '') and event['action'] == 'hold'
    assert r.run(0.2, candidate_id='cam/s/1')['action'] == 'proceed'     # 이제 로컬을 쓴다
    assert r.block == ('', '', '')
    r.tick(candidate_id='cam/s/2')                      # 상황이 바뀌면 API 를 다시 기다린다
    assert r.block == (oc.API_WAIT, '', '')


def test_no_model_or_a_return_opinion_keeps_auto_dispatch_blocked():
    r = Rig(api='unavailable', local='unavailable')
    assert r.run(15.1)['action'] == 'hold' and r.block == (oc.NO_MODEL, '', '')
    r = Rig(api='return_base')
    event = r.tick(robot_xy=(3.0, 0.0))
    assert event['action'] == 'operator_needed' and r.block == (oc.HOLD, '', '')


def test_an_open_mission_is_not_held_by_a_model_opinion():
    r = Rig(api='hold', local='hold')
    event = r.tick(mission_id='m1', phase='moving', robot_xy=(3.0, 0.0))
    assert event['action'] == 'proceed' and r.block == ('', '', '')


def test_loss_action_depends_on_the_mission_and_the_place():
    r = Rig()
    r.tick()
    r.judge.result = {**OK, 'internet_ok': False, 'api': 'proceed'}   # 모델이 뭐라든 상실이 먼저
    away = {'robot_xy': (3.0, 0.0)}
    assert r.tick(mission_id='m1', phase='moving', **away)['action'] == 'return_base'
    assert r.tick(**away)['action'] == 'operator_needed'             # 임무 없는 복귀 경로 없음
    unknown = r.tick(robot_xy=None)                                   # 위치를 모른다: 밖이라고 단정하지 않는다
    assert unknown['action'] == 'operator_needed' and unknown['at_base'] is False
    assert '밖이거나 위치 미확인' in unknown['reason'] and '대기점 밖,' not in unknown['reason']
    assert r.tick()['action'] == 'hold'
    assert r.block == ('', '', oc.INTERNET_LOST)


def test_event_is_the_context_the_result_and_the_action():
    r = Rig()
    event = r.tick(mission_id='m1', phase='moving', candidate_id='', robot_xy=(0.1, 0.0))
    assert event == r.feed.events[-1] == {
        'mission_id': 'm1', 'phase': 'moving', 'at_base': True, 'cctv_ok': True,
        'candidate_id': '', **OK, 'action': 'proceed', 'reason': event['reason']}
    assert r.judge.seen[-1] == {k: event[k] for k in (
        'mission_id', 'phase', 'at_base', 'cctv_ok', 'candidate_id')}
    r.control.close()
    assert r.judge.closed and r.feed.closed


def test_real_feed_and_judge_classes_take_the_same_calls():
    """실제 두 클래스를 네트워크 없이 만든다: 전송은 끄고, 점검·API·로컬은 가짜를 넣는다."""
    from robot_mission.decision_feed import DecisionFeed
    from robot_mission.onboard_inference import OnboardInference
    judge = OnboardInference(environ={}, probe=lambda: False,
                             api=lambda facts, call: None, local=lambda facts, call: None)
    feed = DecisionFeed(url='off')
    control = oc.OnboardControl(judge, feed, base_xy=(0.0, 0.0), start_mono=0)
    try:
        event = control.update(SEC, robot_xy=(0.0, 0.0))
        assert event['internet_ok'] is False and event['api'] == 'unavailable'
        assert control.block(SEC) == ('', oc.CHECKING, '')
    finally:
        control.close()


# ---- 원격 요청 차단

def test_remote_guard_runs_only_stops():
    calls = []

    class Bridge:
        run_id = 'run'

        def cancel(self, now, mono, **who):
            calls.append('cancel')
            return True, 'requested'

        def auto_off(self, now, mono, **who):
            calls.append('auto_off')
            return True, 'auto mode off'

        def __getattr__(self, name):
            return lambda *a, **k: calls.append(name) or (True, 'ran')

    guard = oc.RemoteGuard(Bridge())
    for name in oc.REMOTE_BLOCKED:
        args = (True, 1, 2) if name == 'close_on_site' else (1, 2)
        assert getattr(guard, name)(*args, request_id='r', operator='o') == (
            False, 'refused: remote_blocked')
    assert calls == []
    assert guard.cancel(1, 2)[0] and guard.auto_off(1, 2)[0] and guard.run_id == 'run'
    assert guard.hold_known('h', 1, 2) and calls == ['cancel', 'auto_off', 'hold_known']


# ---- MissionBridge: 출동 차단과 대기점 복귀 (가짜 A, 가짜 시계)

class OnboardRun(Run):
    def make(self, once):
        self.block, self.xy, self.sensors, self.estop = ['', '', ''], (1.0, 1.0), True, False
        return MissionBridge(
            self.path, publish=self.sent.append,
            log=lambda level, text: self.logs.append(text),
            command_ready=lambda: self.ready, demo_approve_once=once,
            robot_inputs=lambda mono: {'battery': 0.9, 'sensors_ok': self.sensors,
                                       'robot_xy': self.xy},
            onboard=lambda mono: tuple(self.block))

    def step(self, **frame):
        super().step(**frame)
        if self.estop is not None:
            self.bridge.on_estop(self.estop, self.now, self.mono)
        self.bridge.tick(self.now, self.mono)

    def moves(self):
        return [c['point'] for c in self.sent if c['kind'] == 'move']

    def halted(self, reason='internet_lost'):
        """접근 중에 상실 → 취소 → A 의 canceled 와 정지 근거 → 운영자 대기."""
        self.block[2] = reason
        self.step()
        assert self.kinds() == ['move', 'cancel'] and self.state.phase == 'halting'
        self.reply('canceled')
        assert self.moves() == ['handover']              # 정지 근거 전에는 아무것도 안 나간다
        self.reply('stopped')
        assert (self.state.phase, self.state.reason) == ('operator_wait', reason)
        return self


def onboard(estop=False):
    run = OnboardRun()
    run.estop = estop
    run.step()
    return run


def approach(estop=False):
    r = onboard(estop)
    assert r.approve()[0]
    r.reply('accepted')
    assert r.state.phase == 'moving'
    return r


def test_loss_cancels_the_goal_and_returns_to_base_once():
    r = approach().halted()
    r.step()
    assert r.moves() == ['handover', 'base'] and r.state.unreceived
    assert r.state.point == 'base' and r.state.phase == 'sent'
    r.reply('accepted')
    for _ in range(100):                                 # 복귀 중: 같은 복귀를 다시 내지 않는다
        r.step()
    assert r.kinds() == ['move', 'cancel', 'move']
    for event in ('success', 'stopped'):
        r.reply(event)
    assert r.state.phase == 'unreceived'
    rows = r.bridge.controller.db.execute(
        "SELECT data FROM dispatch_log WHERE kind='return_unreceived'").fetchall()
    assert len(rows) == 1 and ONBOARD_OPERATOR in rows[0][0]
    r.bridge.close()


def test_a_link_that_came_back_still_returns_and_starts_nothing_new():
    r = approach().halted('cctv_lost')
    r.block[2] = ''                                      # 깜박임: 멈춘 사이에 돌아왔다
    r.step()
    assert r.moves() == ['handover', 'base']
    for event in ('accepted', 'success', 'stopped'):
        r.reply(event)
    for _ in range(50):
        r.step()
    assert r.state.phase == 'unreceived' and r.moves() == ['handover', 'base']
    r.bridge.close()


def test_loss_switches_auto_mode_off_and_refuses_every_dispatch():
    r = onboard()
    assert r.bridge.auto_on(r.now, r.mono, request_id='on-1', operator='op')[0]
    r.block[2] = 'internet_lost'
    r.step(tracks=())
    auto = r.bridge.controller.auto
    assert not auto['on'] and auto['reasons'] == ['internet_lost']
    r.step()
    ok, message = r.approve()
    assert not ok and 'internet_lost' in message
    ok, message = r.bridge.auto_on(r.now, r.mono, request_id='on-2', operator='op')
    assert not ok and 'internet_lost' in message
    r.block[2] = ''
    for _ in range(20):                                  # 돌아와도 자동 모드는 꺼진 채다
        r.step()
    assert r.sent == [] and not r.bridge.controller.auto['on']
    r.bridge.close()


def test_checking_blocks_the_operator_too_and_a_model_hold_only_auto_mode():
    r = onboard()
    r.block[1] = oc.CHECKING
    ok, message = r.approve()
    assert not ok and oc.CHECKING in message and r.sent == []
    r.block[:] = [oc.HOLD, '', '']
    assert r.bridge.auto_on(r.now, r.mono, request_id='on-1', operator='op')[0]
    for _ in range(20):
        r.step()
    assert r.sent == [] and r.bridge.controller.auto['on']
    r.block[0] = ''
    r.step()
    assert r.moves() == ['handover']                     # proceed 뒤에야, 기존 조건으로 나간다
    r.bridge.close()


def test_an_approved_mission_not_yet_sent_is_dropped_on_loss():
    r = onboard()
    b = r.bridge                                         # 승인만 되고 목표는 아직 안 나간 임무
    assert b.controller.approve(
        'm1', b._select(r.now)[0], b.frame, session=b.session, now=r.now,
        inputs=b.inputs(r.mono, r.now, ros_now=r.now))
    assert r.state.phase == 'pending' and r.sent == []
    r.block[2] = 'internet_lost'
    r.step()
    assert (r.state.phase, r.state.reason) == ('cancelled', 'internet_lost')
    r.block[2] = ''
    for _ in range(20):
        r.step()
    assert r.sent == []                                  # 돌아와도 스스로 출발하지 않는다
    r.bridge.close()


def test_loss_in_the_receipt_wait_returns_without_a_receipt():
    r = approach()
    r.reply('success')
    r.reply('stopped')
    assert r.state.phase == 'receipt'
    r.block[2] = 'cctv_lost'
    r.step()
    r.reply('stopped', goal=r.state.goal)
    r.step()
    assert r.moves() == ['handover', 'base'] and r.state.unreceived
    r.bridge.close()


def test_no_return_through_an_emergency_stop_or_without_a_valid_pose():
    r = approach().halted()
    r.estop = True                                       # 멈춘 뒤 비상 정지
    for _ in range(10):
        r.step()
    assert r.moves() == ['handover']
    r.estop = False                                      # 풀려도 스스로 움직이지 않는다
    for _ in range(100):
        r.step()
        r.reply('stopped', goal=r.state.goal)
    assert r.moves() == ['handover'] and r.state.phase == 'operator_wait'
    assert r.bridge.onboard_return(r.now, r.mono) == (False, 'refused: estop_seen')
    r.bridge.close()

    r = approach()
    r.xy = None                                          # 위치 무효
    r.halted()
    for _ in range(100):
        r.step()
        r.reply('stopped', goal=r.state.goal)
    assert r.moves() == ['handover']
    r.xy, r.sensors = (1.0, 1.0), False                  # 안전 정지 사유가 걸려 있다
    r.step()
    assert r.bridge.onboard_return(r.now, r.mono) == (False, 'refused: sensors')
    r.bridge.close()

    r = approach(estop=None).halted()                    # A 의 비상 정지 상태를 모른다
    for _ in range(30):
        r.step()
    assert r.moves() == ['handover']
    r.bridge.close()


def test_no_return_without_stop_evidence_or_out_of_a_recovery_lock():
    r = approach()
    r.block[2] = 'internet_lost'
    r.step()
    r.reply('canceled')
    for _ in range(5):                                   # 정지 근거가 아직 없다
        r.step()
    assert r.moves() == ['handover'] and r.state.phase in ('halting', 'await_stop')
    r.bridge.close()

    r = approach()
    r.block[2] = 'internet_lost'
    r.step()
    for _ in range(600):                                 # A 가 취소에 답하지 않는다: 복구 잠금
        r.step()
        if r.state.recovering:
            break
    assert r.state.recovering
    r.reply('canceled')
    for _ in range(30):
        r.reply('stopped', goal=r.state.goal)
        r.step()
    assert r.moves() == ['handover'] and r.bridge.onboard_return(r.now, r.mono) is None
    r.bridge.close()


def test_sim_without_the_hook_is_unchanged():
    r = Run()
    r.step()
    assert r.bridge.onboard(r.mono) == ('', '', '')
    inputs = r.bridge.inputs(r.mono)
    assert (inputs.onboard_hold, inputs.onboard_block, inputs.onboard_return) == ('', '', '')
    assert r.approve()[0] and r.bridge.onboard_return(r.now, r.mono) is None
    r.bridge.close()


# ---- mission_node: 실물에서만 붙는다 (가짜 판단기·기록기, 실물 값 없음)

REAL = [('env', 'real')] + GAZEBO[1:]


def test_real_node_decides_onboard_and_runs_changes_only_locally(ros, monkeypatch, tmp_path):  # noqa: F811
    from robot_mission import mission_node
    from sensor_msgs.msg import CompressedImage
    judge, feed = Judge(), Feed()
    monkeypatch.setattr(mission_node, 'onboard_parts', lambda: (judge, feed))
    make, _ = ros
    node = make(REAL + [('db_path', str(tmp_path / 'mission.db'))])
    assert node.ros_local               # 이 시험의 ROS 는 LOCALHOST 범위다
    assert own(node)['sub'][oc.CCTV_TOPIC] == 'sensor_msgs/msg/CompressedImage'
    assert node.bridge.onboard == node.onboard.block
    assert node.bridge.onboard(time.monotonic_ns()) == ('', oc.CHECKING, '')
    node.on_timer()
    assert judge.seen[-1]['mission_id'] == '' and feed.events[-1]['action'] == 'hold'
    image = CompressedImage(data=b'jpeg')
    image.header.stamp.sec = 5
    node.on_cctv(image)
    assert node.onboard.cctv.state(time.monotonic_ns()) == 'ok'

    def answer(handler, request=None):
        return handler(request, NS(success=None, message='')).message

    changes = (node.on_approve, node.on_recover, node.on_receive, node.on_return_unreceived,
               node.on_resume, node.on_auto_on)
    node.ros_local = False              # ROS 서비스가 다른 PC 에서 닿는 구성
    assert {answer(h) for h in changes} == {oc.REFUSED}
    assert answer(node.on_close_on_site, NS(data=True)) == oc.REFUSED
    assert oc.REFUSED not in (answer(node.on_cancel), answer(node.on_auto_off))   # 정지는 남는다
    node.ros_local = True               # 로봇 안에서만 닿는 구성: 기존 검사로 넘어간다
    assert oc.REFUSED not in {answer(h) for h in changes}
    node.close_onboard()
    assert judge.closed and feed.closed


def test_sim_node_has_no_onboard_decision(ros, monkeypatch):  # noqa: F811
    from robot_mission import mission_node
    monkeypatch.setattr(mission_node, 'onboard_parts', lambda: 1 / 0)   # 불리면 실패한다
    make, _ = ros
    node = make(GAZEBO)
    assert node.onboard is None and node.ros_local and oc.CCTV_TOPIC not in own(node)['sub']
    assert node.bridge.onboard(0) == ('', '', '')
    node.on_timer()
    answer = node.on_approve(None, NS(success=None, message='')).message
    assert answer != oc.REFUSED


def test_pi_unknown_position_is_not_away():
    r = Rig(api='proceed')
    r.control.require_position = True
    for position in (None, (float('nan'), 0.)):
        event = r.tick(robot_xy=position)
        assert event['at_base'] is None
        assert event['action'] == 'operator_needed'
        assert r.block[1] == oc.CHECKING
    assert r.tick()['at_base'] is True


def test_pi_mission_hooks_use_both_b_streams_and_report_same_decision(ros, monkeypatch):
    from robot_mission import onboard_inference, decision_feed
    make, _ = ros
    judge, feed = Judge(), Feed()
    monkeypatch.setattr(onboard_inference, 'pi_inference', lambda: judge)
    monkeypatch.setenv('C_DECISION_URL', 'off')
    targets = []
    monkeypatch.setattr(decision_feed, 'DecisionFeed',
                        lambda **kw: targets.append(kw['url']) or feed)
    node = make(GAZEBO + [('gazebo_pi', True), ('use_sim_time', True)])
    try:
        assert targets == ['off']
        assert node.p0 is None
        assert node.onboard.base_xy == (-2.0, -3.455)
        assert node.bridge.onboard == node.onboard.block
        assert not node.bridge.p0_idle_return
        assert {'/perception/cctv/observations', '/perception/observations'} <= set(own(node)['sub'])
        node._onboard_tick()
        assert judge.seen[-1]['stopped'] is False
        assert judge.seen[-1]['at_base'] is None
        event = feed.events[-1]
        state = node._state_data(node.now(), time.monotonic_ns())
        assert state['onboard_decision']['action'] == event['action'] == 'operator_needed'
    finally:
        node.close_onboard()
