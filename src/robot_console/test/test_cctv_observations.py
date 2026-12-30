"""
CCTV 인식 결과 시험 (작업 25): 꺼짐이면 구독 없음, 켜면 공통 입력으로 받고 탑재 카메라 쪽 관측과 섞이지 않는다.

실제 ConsoleNode를 같은 프로세스에서 발행 노드와 함께 돌린다 (test_cctv와 같은 방식).
"""
import json
import os
import pathlib
import re
import shutil
import subprocess
import time

import pytest

from robot_console import console_state

TOPIC = '/perception/cctv/observations'
HTML = pathlib.Path(__file__).resolve().parents[1] / 'web' / 'index.html'
PART = re.compile(r'(?<![A-Za-z0-9_\-.#$/])[ABCD](?![A-Za-z0-9_\-])')


def _start(args):
    os.environ['ROS_DOMAIN_ID'] = '94'
    import rclpy
    rclpy.init(args=['--ros-args', '-p', 'http_port:=0'] + args)


class Rig:
    """노드 + 발행 노드 + 실행기."""

    def __init__(self, args, topics=()):
        import rclpy
        from project_robot_interfaces.msg import TargetObservationArray
        from rclpy.executors import SingleThreadedExecutor
        from robot_console.console_node import ConsoleNode, OBSERVATION_QOS
        _start(args)
        self.node = ConsoleNode()
        self.pubnode = rclpy.create_node('cctv_obs_pub_test')
        self.pubs = {t: self.pubnode.create_publisher(TargetObservationArray, t, OBSERVATION_QOS)
                     for t in topics}
        self.ex = SingleThreadedExecutor()
        self.ex.add_node(self.node)
        self.ex.add_node(self.pubnode)

    def spin(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.ex.spin_once(timeout_sec=0.02)

    def publish(self, topic, msg, count=3):
        for _ in range(count):
            self.pubs[topic].publish(msg)
            self.spin(0.05)

    def topics(self):
        return sorted(s.topic_name for s in self.node.subscriptions)

    def close(self):
        import rclpy
        self.pubnode.destroy_node()
        self.node.server.shutdown()
        self.node.server.server_close()
        if self.node.relay is not None:
            self.node.relay.close(2.0)
        self.node.destroy_node()
        rclpy.try_shutdown()


def obs_msg(camera_id, track_id, frame='map', sec=5, helmet=2, x=1.0, y=2.0):
    """관측 한 건짜리 메시지."""
    from project_robot_interfaces.msg import TargetObservation, TargetObservationArray
    m = TargetObservationArray()
    m.header.stamp.sec = sec
    m.header.frame_id = frame
    m.camera_id = camera_id
    m.session_id = 's-' + camera_id
    o = TargetObservation()
    o.track_id = track_id
    o.position.x, o.position.y = x, y
    o.position_valid = True
    o.helmet.state = helmet
    o.helmet.confirmed_state = helmet
    m.observations = [o]
    return m


ON = ['-p', f'cctv_observations_topic:={TOPIC}']


def test_off_by_default_makes_no_subscription_and_is_not_stale():
    rig = Rig([])
    try:
        assert TOPIC not in rig.topics()
        state = rig.node.state()
        item = state['shared']['cctv_observations']
        assert (item['enabled'], item['status']) == (False, 'never')
        assert state['cctv_observations'] == {'enabled': False, 'topic': ''}
        assert all(a.get('kind') != 'input_stale' or 'cctv_observations' not in a.get('inputs', [])
                   for a in state['attention'])
        time.sleep(0.1)
        assert rig.node.state()['shared']['cctv_observations']['status'] == 'never'
    finally:
        rig.close()


def test_on_adds_exactly_one_subscription_without_robot_prefix_and_same_qos():
    plain = Rig(['-p', 'robot_prefixes:=[""]'])
    try:
        before = plain.topics()
    finally:
        plain.close()
    rig = Rig(ON)
    try:
        assert [t for t in rig.topics() if t not in before] == [TOPIC]
        assert len(rig.topics()) == len(before) + 1
        subs = {s.topic_name: s for s in rig.node.subscriptions}
        a, b = subs['/perception/observations'].qos_profile, subs[TOPIC].qos_profile
        assert (a.reliability, a.history, a.depth) == (b.reliability, b.history, b.depth)
        assert rig.node.state()['cctv_observations'] == {'enabled': True, 'topic': TOPIC}
    finally:
        rig.close()


def test_topic_gets_no_robot_prefix():
    prefix = ['-p', 'robots:=[r1]', '-p', 'robot_names:=[R1]', '-p', 'robot_prefixes:=[/r1]']
    rig = Rig(ON + prefix)
    try:
        assert TOPIC in rig.topics() and '/r1' + TOPIC not in rig.topics()
        assert '/r1/perception/observations' not in rig.topics()          # 로봇 접두어는 로봇 입력에만
    finally:
        rig.close()


def test_receive_ok_then_stale_after_timeout_and_never_is_not_stale():
    rig = Rig(ON + ['-p', 'timeouts.cctv_observations:=0.3'], [TOPIC])
    try:
        assert rig.node.state()['shared']['cctv_observations']['status'] == 'never'   # 수신 전은 단절 아님
        rig.publish(TOPIC, obs_msg('cctv_0', 3))
        item = rig.node.state()['shared']['cctv_observations']
        assert item['status'] == 'ok' and item['enabled'] is True
        assert item['value']['camera_id'] == 'cctv_0'
        assert item['value']['observations'][0]['track_id'] == 3
        assert 'via_relay' not in item
        rig.spin(0.6)
        state = rig.node.state()
        assert state['shared']['cctv_observations']['status'] == 'stale'
        assert any(a['kind'] == 'input_stale' and 'cctv_observations' in a['inputs']
                   for a in state['attention'])
    finally:
        rig.close()


def test_onboard_and_cctv_observations_do_not_overwrite_each_other():
    onboard = '/perception/observations'
    rig = Rig(ON, [onboard, TOPIC])
    try:
        rig.publish(onboard, obs_msg('cam0', 7, sec=11))
        first = rig.node.state()['shared']
        assert first['cctv_observations']['status'] == 'never'
        assert first['observations']['value']['camera_id'] == 'cam0'
        # 같은 track_id 7 (다른 영상원)
        rig.publish(TOPIC, obs_msg('cctv_0', 7, sec=22, x=4.0))
        second = rig.node.state()['shared']
        assert second['observations']['value'] == first['observations']['value']       # 탑재 쪽은 그대로
        assert second['observations']['last_received'] == first['observations']['last_received']
        assert second['cctv_observations']['value']['camera_id'] == 'cctv_0'
        assert second['cctv_observations']['value']['observations'][0]['position'] == [4.0, 2.0]
        rig.publish(onboard, obs_msg('cam0', 8, sec=33))
        third = rig.node.state()['shared']
        assert third['cctv_observations']['value'] == second['cctv_observations']['value']
        assert (third['cctv_observations']['last_received']
                == second['cctv_observations']['last_received'])
        assert third['observations']['value']['observations'][0]['track_id'] == 8
    finally:
        rig.close()


def test_telemetry_link_still_subscribes_directly_and_marks_no_relay():
    rig = Rig(ON + ['-p', 'input_link:=telemetry', '-p', 'telemetry_port:=18999'], [TOPIC])
    try:
        assert TOPIC in rig.topics()                                    # 중계 종류 1~5에 없어 직접 구독
        assert '/perception/observations' not in rig.topics()           # 기존 다섯 입력은 중계로만
        rig.publish(TOPIC, obs_msg('cctv_0', 1))
        shared = rig.node.state()['shared']
        assert shared['cctv_observations']['status'] == 'ok'
        assert 'via_relay' not in shared['cctv_observations']            # 「중계 경유」를 붙이지 않음
        assert shared['observations']['via_relay'] is True               # 중계로 받는 입력은 그대로
    finally:
        rig.close()


def test_input_table_and_labels_have_no_part_names():
    assert console_state.SHARED_INPUTS_ALL['cctv_observations'] == 'CCTV 인식 결과'
    keys = list(console_state.SHARED_INPUTS_ALL)
    assert keys.index('cctv_observations') == keys.index('cctv') + 1       # CCTV 영상 바로 뒤
    assert [k for k in console_state.SHARED_INPUTS_ALL if k != 'cctv_observations'] == list(
        console_state.SHARED_INPUTS)                                       # 기존 입력 순서·키는 그대로
    assert not [t for t in console_state.SHARED_INPUTS_ALL.values() if PART.search(t)]


# ---------------------------------------------------------------- 화면
pytestmark_node = pytest.mark.skipif(shutil.which('node') is None, reason='node 없음')

JS = r"""
const src = require('fs').readFileSync(process.argv[1], 'utf8');
const cases = JSON.parse(process.argv[2]);
const pick = (name) => {
  const i = src.indexOf('function ' + name + '(');
  let d = 0, j = src.indexOf('{', i);
  for (let k = j; ; k++) {
    if (src[k] === '{') d++;
    if (src[k] === '}' && --d === 0) { j = k + 1; break; }
  }
  return src.slice(i, j);
};
const M = {'&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;', "'": '&#39;'};
const esc = (v) => String(v ?? '').replace(/[&<>"']/g, (c) => M[c]);
const hms = () => 'HMS';
const secs = (v) => String(v);
const ui = {s: null};
const HELMET_TEXT = {WORN: '착용', NOT_WORN: '미착용', UNKNOWN: '알 수 없음'};
eval(['helmetText', 'helmetColor', 'relayWhy', 'inputPill', 'obsVerdict', 'obsSourcePill',
      'obsGroupHtml'].map(pick).join(''));
console.log(JSON.stringify({
  onboard: obsGroupHtml('탑재 카메라 쪽', cases.onboard, false),
  cctv: obsGroupHtml('CCTV 쪽', cases.cctv, true),
  off: obsGroupHtml('CCTV 쪽', cases.off, true),
  never: obsGroupHtml('CCTV 쪽', cases.never, true),
}));
"""


def ob_item(camera, track, status='ok', frame='map'):
    return {'status': status, 'label': 'x', 'age_s': 0.1, 'enabled': True, 'last_received': 1.0,
            'value': {'camera_id': camera, 'frame_id': frame, 'session_id': 's', 'stamp': 1.0,
                      'source_status': 'CAMERA_OK', 'observations': [{
                          'track_id': track, 'track_state': 'TRACKED', 'helmet': 'NOT_WORN',
                          'helmet_confirmed': 'NOT_WORN', 'helmet_reason': '', 'confidence': 0.9,
                          'position': [1.0, 2.0], 'position_valid': True, 'zone_id': ''}]}}


@pytestmark_node
def test_two_groups_are_shown_separately_with_source_and_off_text():
    cases = {'onboard': ob_item('cam0', 41), 'cctv': ob_item('cctv_0', 97, status='stale'),
             'off': {'status': 'never', 'enabled': False, 'label': 'x'},
             'never': {'status': 'never', 'enabled': True, 'label': 'x'}}
    out = json.loads(subprocess.run(['node', '-e', JS, str(HTML), json.dumps(cases)],
                                    capture_output=True, text=True, check=True).stdout)
    assert 'cam0' in out['onboard'] and 'cctv_0' not in out['onboard']       # 받은 camera_id 그대로
    assert 'cctv_0' in out['cctv'] and 'cam0' not in out['cctv']
    assert '>41<' in out['onboard'] and '>97<' in out['cctv']
    assert '>97<' not in out['onboard'] and '>41<' not in out['cctv']        # 번호를 섞거나 대응시키지 않음
    assert 'source CAMERA_OK' in out['cctv'] and 'frame map' in out['cctv']
    assert '단절' in out['cctv'] and 'class="old"' in out['cctv']              # CCTV 쪽만 단절 표시
    assert '단절' not in out['onboard']
    assert '꺼짐 (설정 없음)' in out['off'] and '<table' not in out['off']
    assert '수신 전' in out['never']


def test_page_has_map_legend_and_input_row_and_no_part_names():
    page = HTML.read_text('utf-8')
    for needle in ('◆ CCTV 인식 대상', 'cctv-obs', 'hiddenCctv', "'탑재 카메라 쪽'", "'CCTV 쪽'",
                   '꺼짐 (설정 없음)', 'shared.cctv_observations'):
        assert needle in page
    assert '같은 번호' not in page                                              # 두 영상원 번호 비교 표시 없음
