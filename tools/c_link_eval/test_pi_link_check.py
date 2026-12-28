"""
pi_link_check 시험. 가짜 메시지·가짜 발행자만 쓴다 (Pi·카메라 없음).

ROS 시험은 이 PC 안(LOCALHOST)의 따로 정한 도메인에서만 돈다. ROS 와 install 을 source 하지
않았으면 건너뛴다.
"""

import json
import os
from pathlib import Path
import subprocess
import sys
import time
from types import SimpleNamespace as NS

import pytest

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

import pi_link_check as pc  # noqa: E402,I100

JPEG = b'\xff\xd8\xff' + b'x' * 20 + b'\xff\xd9'
IMAGE_TOPIC = '/camera/image_raw/compressed'


def stat(kind='image', reliability='best_effort', check=pc.check_image):
    return pc.StreamStats('/t', kind, reliability, check)


def image(data=JPEG, fmt='jpeg'):
    return NS(format=fmt, data=data)


def healthy(s, now=10.0):
    s.see_publishers([(pc.TYPE_NAMES[s.kind], False)])
    s.receive(image(), now - 0.2)
    s.receive(image(), now - 0.1)
    return s


def test_healthy_stream():
    r = healthy(stat()).result(10.0)
    assert r['ok'] and r['count'] == 2 and r['max_gap_sec'] == 0.1 and r['age_sec'] == 0.1


def test_missing_publisher_and_sample():
    r = stat().result(10.0)
    assert not r['ok'] and r['problems'] == ['발행자 없음', '수신 없음']


def test_stale_and_publisher_gone():
    s = healthy(stat())
    s.see_publishers([])
    text = ' '.join(s.result(13.0)['problems'])
    assert '끊김' in text and '사라짐' in text


def test_single_sample_is_not_ok():
    s = stat()
    s.see_publishers([(pc.TYPE_NAMES['image'], False)])
    s.receive(image(), 9.9)
    assert '1개뿐' in s.result(10.0)['problems'][0]


def test_late_first_sample_is_warned():
    s = stat()
    s.started = 2.0
    r = healthy(s).result(10.0)
    assert r['ok'] and r['first_sec'] == 7.8 and '첫 수신' in r['warnings'][0]


def test_mid_gap_is_warning_only():
    s = healthy(stat(), now=5.0)
    s.receive(image(), 9.9)
    r = s.result(10.0)
    assert r['ok'] and any('수신이 없었음' in w for w in r['warnings'])


def test_multiple_publishers():
    s = healthy(stat())
    s.see_publishers([(pc.TYPE_NAMES['image'], False)] * 2)
    assert '발행자가 2개' in s.result(10.0)['problems'][0]


def test_wrong_type_and_qos():
    s = stat('odom', 'reliable', pc.check_odom)
    s.see_publishers([('std_msgs/msg/String', True)])
    text = ' '.join(s.result(10.0)['problems'])
    assert '타입 불일치' in text and 'QoS 비호환' in text


def test_best_effort_publisher_is_fine_for_best_effort_subscription():
    s = stat()
    s.see_publishers([(pc.TYPE_NAMES['image'], True)])
    s.receive(image(), 9.8)
    s.receive(image(), 9.9)
    assert s.result(10.0)['ok']


@pytest.mark.parametrize('msg', [
    image(b''), image(b'\xff\xd8abc'), image(b'abcd\xff\xd9'), image(fmt='png')])
def test_bad_jpeg(msg):
    s = healthy(stat())
    s.receive(msg, 9.95)
    r = s.result(10.0)
    assert not r['ok'] and r['invalid'] == 1


@pytest.mark.parametrize('data,fmt', [
    (JPEG, 'jpeg'), (JPEG, 'rgb8; jpeg compressed bgr8'), (JPEG + b'\x00' * 500, 'jpg'),
    (b'\xff\xd8xx\xff\xd9', 'jpeg'), (b'\xff\xd8\xff', 'jpeg'), (b'', 'jpeg'), (JPEG, 'png')])
def test_jpeg_verdict_matches_telemetry_server(data, fmt):
    sys.path.insert(0, str(HERE.parents[1] / 'src' / 'robot_mission'))
    from robot_mission.telemetry_server import jpeg_problem
    msg = image(data, fmt)
    assert bool(pc.check_image(msg)[0]) == (jpeg_problem(msg) is not None)


def test_jpeg_with_zero_padding():
    assert pc.check_image(image(JPEG + b'\x00' * 500)) == ([], [])


def status(**change):
    values = {'pose_valid': True, 'battery_percent': 50.0, 'stop_reason': 0,
              'header': NS(frame_id='map'),
              'pose': NS(position=NS(x=0.0, y=0.0, z=0.0),
                         orientation=NS(x=0.0, y=0.0, z=0.0, w=1.0))} | change
    return NS(**values)


def test_status_checks():
    assert pc.check_status(status()) == ([], [])
    errors, warnings = pc.check_status(status(pose_valid=False, battery_percent=float('nan')))
    assert not errors and len(warnings) == 2
    assert pc.check_status(status(header=NS(frame_id='odom')))[0]
    assert pc.check_status(status(stop_reason=9))[0]


def test_stop_reason_and_odom():
    assert pc.check_stop_reason(NS(data=0)) == ([], [])
    assert pc.check_stop_reason(NS(data=2))[1]
    assert pc.check_stop_reason(NS(data=7))[0]
    bad = NS(pose=NS(pose=NS(position=NS(x=float('inf'), y=0.0))),
             twist=NS(twist=NS(linear=NS(x=0.0, y=0.0), angular=NS(z=0.0))))
    assert pc.check_odom(bad)[0]


def test_camera_ids_and_source_status():
    ids = pc.expected_camera_ids()
    assert ids == {'/perception/observations': 'raspbot_cam_0',
                   '/perception/cctv/observations': 'cctv_0'}
    assert pc.check_observations(NS(camera_id='cctv_0', source_status=1), 'cctv_0') == ([], [])
    errors, _ = pc.check_observations(NS(camera_id='raspbot_cam_0', source_status=2), 'cctv_0')
    assert len(errors) == 2


def test_stream_selection():
    topics = [t for t, _, _ in pc.streams(cctv=False, observations=True)]
    assert '/perception/observations' in topics and not any('cctv' in t for t in topics)
    assert len(pc.streams(cctv=True, observations=True)) == 7
    assert len(pc.streams()) == 5


def test_environment_hides_peer_addresses():
    result = pc.environment({'ROS_AUTOMATIC_DISCOVERY_RANGE': 'LOCALHOST',
                             'ROS_STATIC_PEERS': '192.0.2.1'})
    assert result['local_only'] and '192.0.2.1' not in json.dumps(result)


def test_missing_ros_returns_2(capsys):
    def no_ros(stats, seconds):
        raise ImportError('no rclpy')
    assert pc.main(['--seconds', '2'], collect=no_ros) == 2
    assert 'source' in capsys.readouterr().err


def test_main_fails_when_nothing_arrives(capsys):
    assert pc.main(['--json', '--no-cctv'], collect=lambda s, seconds: 10.0) == 1
    report = json.loads(capsys.readouterr().out)
    assert report['verdict'] == 'FAIL' and len(report['streams']) == 4


@pytest.mark.parametrize('value', ['0', '1', '61', 'nan', 'inf'])
def test_seconds_is_bounded(value):
    with pytest.raises(SystemExit):
        pc.main(['--seconds', value], collect=lambda s, seconds: 0.0)


# ---- --check-mission-inputs ----

def full_status(**change):
    return status(**({'session': 'a1', 'charging': False} | change))


def odom(vx=0.0, wz=0.0):
    return NS(pose=NS(pose=NS(position=NS(x=0.0, y=0.0))),
              twist=NS(twist=NS(linear=NS(x=vx, y=0.0), angular=NS(z=wz))))


BAD_INPUTS = [
    ({'pose_valid': False}, None, 'pose_invalid'),
    ({'pose': NS(position=NS(x=float('nan'), y=0.0, z=0.0),
                 orientation=NS(x=0.0, y=0.0, z=0.0, w=1.0))}, None, 'robot_position'),
    ({'battery_percent': float('nan')}, None, 'battery_unknown'),
    ({'battery_percent': 100.5}, None, 'battery_unknown'),
    ({'battery_percent': -1.0}, None, 'battery_unknown'),
    ({'stop_reason': 2}, None, 'estop'),
    ({'stop_reason': 3}, None, 'stop_reason'),
    ({'session': ''}, None, 'session_invalid'),
    ({'session': 'a\n1'}, None, 'session_invalid'),
    ({}, 2, 'estop'),
    ({}, 4, 'direct_stop_reason'),
]


def fake_collect(messages, publishers=1):
    """가짜 collect: {종류: [메시지]} 를 0.1 s 간격으로 넣고 끝 시각을 돌려준다."""
    def collect(stats, seconds):
        for s in stats:
            s.see_publishers([(pc.TYPE_NAMES[s.kind], False)] * publishers)
            for i, msg in enumerate(messages.get(s.kind, [])):
                s.receive(msg, 9.0 + 0.1 * i)
        return 9.2
    return collect


def good_messages(**change):
    return {'image': [image()] * 3, 'status': [full_status(**change)] * 3,
            'odom': [odom()] * 3, 'stop_reason': [NS(data=0)] * 3}


def run_main(capsys, messages, *args, publishers=1):
    code = pc.main(['--json', '--no-cctv', *args], collect=fake_collect(messages, publishers))
    return code, json.loads(capsys.readouterr().out)


def test_default_report_is_unchanged(capsys):
    code, report = run_main(capsys, good_messages(pose_valid=False,
                                                  battery_percent=float('nan')))
    assert code == 0 and report['verdict'] == 'OK'         # 통신만 본다 (기존 동작)
    assert set(report) == {'verdict', 'seconds', 'streams', 'environment', 'note'}


def test_mission_inputs_ok(capsys):
    code, report = run_main(capsys, good_messages(battery_percent=87.34),
                            '--check-mission-inputs')
    m = report['mission_inputs']
    assert code == 0 and report['verdict'] == 'OK' and report['link_ok'] and m['ok']
    assert m['samples'] == 3 and m['unmet'] == {}
    assert m['summary'] == {
        'battery_percent': 87.3, 'charging': False, 'pose_valid': True, 'pose_xy': [0.0, 0.0],
        'stop_reason': 0, 'battery_range': {'last': 87.3, 'min': 87.3, 'max': 87.3},
        'sessions': 1, 'direct_stop_reason': 0,
        'odom': {'speed_mps': 0.0, 'turn_radps': 0.0, 'standstill': True}}
    assert '실물 로봇인지는 알 수 없고' in report['note']


@pytest.mark.parametrize('change,direct,reason', BAD_INPUTS)
def test_link_ok_is_not_mission_inputs_ok(capsys, change, direct, reason):
    messages = good_messages(**change)
    if direct is not None:
        messages['stop_reason'] = [NS(data=direct)] * 3
    code, report = run_main(capsys, messages, '--check-mission-inputs')
    assert code == 1 and report['verdict'] == 'FAIL'
    if reason == 'robot_position':      # 유한하지 않은 pose 는 기존 통신 점검에서도 오류다
        assert not report['link_ok']
        assert report['mission_inputs']['unmet'] == {reason: 3, 'robot_status_link': 0}
        return
    assert report['link_ok'] and all(s['ok'] for s in report['streams'])   # 통신은 성공
    assert report['mission_inputs']['unmet'] == {reason: 3}


def test_one_bad_sample_is_enough_and_the_summary_shows_the_last(capsys):
    messages = good_messages()
    messages['status'] = [full_status(battery_percent=float('nan')),
                          full_status(battery_percent=40.0), full_status(battery_percent=38.0)]
    messages['odom'] = [odom(), odom(vx=0.3)]
    code, report = run_main(capsys, messages, '--check-mission-inputs')
    m = report['mission_inputs']
    assert code == 1 and m['unmet'] == {'battery_unknown': 1}
    assert m['summary']['battery_percent'] == 38.0
    assert m['summary']['battery_range'] == {'last': 38.0, 'min': 38.0, 'max': 40.0}
    assert m['summary']['odom'] == {'speed_mps': 0.3, 'turn_radps': 0.0, 'standstill': False}


def test_two_sessions_or_no_status_is_unmet(capsys):
    messages = good_messages()
    messages['status'] = [full_status(), full_status(session='a2'), full_status(session='a2')]
    _, report = run_main(capsys, messages, '--check-mission-inputs')
    assert report['mission_inputs']['unmet'] == {'session_changed': 0}
    assert report['mission_inputs']['summary']['sessions'] == 2
    assert 'a2' not in json.dumps(report)                   # session 문자열은 싣지 않는다
    del messages['status']
    code, report = run_main(capsys, messages, '--check-mission-inputs')
    assert code == 1 and not report['link_ok']
    assert report['mission_inputs']['unmet'] == {'robot_status_missing': 0}
    assert report['mission_inputs']['summary']['battery_percent'] is None


def test_good_values_over_a_failed_status_link_are_unmet(capsys):
    code, report = run_main(capsys, good_messages(), '--check-mission-inputs', publishers=2)
    assert code == 1 and not report['link_ok']
    assert report['mission_inputs']['unmet'] == {'robot_status_link': 0}


def test_mission_inputs_text(capsys):
    messages = good_messages(pose_valid=False, stop_reason=2)
    assert pc.main(['--no-cctv', '--check-mission-inputs'], collect=fake_collect(messages)) == 1
    out = capsys.readouterr().out
    assert out.startswith('[FAIL]') and '통신 OK, 임무 입력 미충족' in out
    assert 'pose_invalid (3/3회)' in out and 'estop (3/3회)' in out
    assert '배터리 50 %' in out and '정지 사유 status 2, /safety 0' in out
    assert '발행자가 없으면' not in out                     # 통신 문제가 아니다
    assert pc.main(['--no-cctv', '--check-mission-inputs'],
                   collect=fake_collect(good_messages())) == 0
    assert '통신 OK, 임무 입력 OK' in capsys.readouterr().out
    assert pc.main(['--no-cctv'], collect=fake_collect(messages)) == 0          # 기본 동작
    assert '임무 입력' not in capsys.readouterr().out


@pytest.mark.parametrize('change,direct,reason', [({}, None, ''), ({}, 0, '')] + BAD_INPUTS)
def test_mission_inputs_match_a_link(change, direct, reason):
    """같은 값을 C 의 실제 ALink 에 넣었을 때 출동 입력이 되는지와 판정이 같아야 한다."""
    sys.path.insert(0, str(HERE.parents[1] / 'src' / 'robot_mission'))
    from robot_mission.a_link import ALink
    msg, mono = full_status(**change), 10**9
    link, mine = ALink({}), pc.MissionInputs()
    link.on_status(msg, mono, mono)
    mine.status(msg)
    if direct is not None:
        link.on_stop_reason(direct, mono)
        mine.stop_reason(NS(data=direct))
    ready = link.readiness(mono)
    usable = (link.session is not None and ready['battery'] is not None
              and ready['sensors_ok'] is True and ready['robot_xy'] is not None
              and not link.estop_seen(mono))
    assert mine.result(True)['ok'] is usable
    assert usable is (reason == '')


# ---- --diagnose-distributed ----

def seen(*names, start=0):
    """발행자 목록: 노드 이름마다 끝점 하나."""
    return [(pc.TYPE_NAMES['odom'], False, name, start + i) for i, name in enumerate(names)]


def timeline(*times, publishers=('/driver',)):
    s = stat('odom', 'reliable', pc.check_odom)
    s.started = 0.0
    s.see_publishers(seen(*publishers))
    for t in times:
        s.receive(odom(), t)
    return s


@pytest.mark.parametrize('times,end,reception,gaps', [
    ((), 5.0, 'none', 0), ((4.8,), 5.0, 'single', 0),
    ((1.0, 1.5, 2.0), 2.5, 'steady', 0),
    ((1.0, 2.0), 3.0, 'steady', 0),                         # 기준과 같으면 끊김이 아니다
    ((1.0, 1.5, 4.0, 4.5), 5.0, 'recovered', 1),            # 정상 - 단절 - 재수신
    ((1.0, 1.5, 4.0, 4.5), 7.0, 'lost_at_end', 1),          # 복구한 뒤 다시 끊긴 채 끝남
    ((1.0, 1.5), 5.0, 'lost_at_end', 0)])
def test_recovered_gap_and_loss_at_the_end_differ(times, end, reception, gaps):
    s = timeline(*times)
    d = s.diagnosis(end)
    assert (d['reception'], d['recovered_gaps']) == (reception, gaps)
    if gaps:
        assert d['gaps'] == [{'start_sec': 1.5, 'length_sec': 2.5, 'publisher_vanished': False}]
    if reception == 'recovered':
        assert s.result(end)['ok']                          # 기존 판정 그대로 (주의만)
    if reception == 'lost_at_end':
        assert not s.result(end)['ok']


def test_a_publisher_that_vanished_and_came_back():
    s = timeline(1.0)
    s.see_publishers([])
    s.see_publishers(seen('/driver', start=5))              # 같은 이름, 새 끝점
    s.receive(odom(), 4.0)
    s.receive(odom(), 6.0)
    d = s.diagnosis(6.1)
    assert [g['publisher_vanished'] for g in d['gaps']] == [True, False]
    assert d['publisher_nodes'] == ['/driver'] and '바뀜' in d['clues'][0]


@pytest.mark.parametrize('names,same', [(('/a', '/b'), False), (('/a', '/a'), True)])
def test_duplicate_publishers_are_named(names, same):
    d = timeline(1.0, 1.5, publishers=names).diagnosis(2.0)
    assert d['max_publishers'] == 2 and d['same_node_name'] is same
    assert d['publisher_nodes'] == sorted(set(names))
    assert '동시에 여럿' in d['clues'][0] and ('같은 노드 이름' in d['clues'][0]) is same


def test_names_not_discovered_yet_are_not_the_same_name():
    unknown = '_NODE_NAMESPACE_UNKNOWN_/_NODE_NAME_UNKNOWN_'
    d = timeline(1.0, 1.5, publishers=(unknown, unknown)).diagnosis(2.0)
    assert d['max_publishers'] == 2 and not d['same_node_name'] and d['publisher_nodes'] == []


@pytest.mark.parametrize('ages,clue', [
    ((0.05, 0.4), None), ((-0.1, 0.1), None), ((-3.0, -2.9), '앞섬'), ((5.0, 5.2), '뒤짐'),
    ((0.1, 5.0), None)])                                    # 한 번 늦은 것은 시계 단서가 아니다
def test_stamp_age_is_only_a_clue(ages, clue):
    s = stat('odom', 'reliable', lambda m: ([], []))
    for i, age in enumerate(ages):
        sec = 1000 - age
        stamp = NS(sec=int(sec // 1), nanosec=round(sec % 1 * 1e9))
        s.receive(NS(header=NS(stamp=stamp)), 1.0 + 0.1 * i, 1000.0)
    s.receive(NS(header=NS(stamp=NS(sec=0, nanosec=0))), 1.3, 1000.0)      # 안 채운 시각은 뺀다
    d = s.diagnosis(1.4)
    assert d['stamp_age_sec'] == {'min': ages[0], 'max': ages[1]}
    assert (clue in d['clues'][0]) if clue else d['clues'] == []


def test_what_is_kept_is_bounded():
    s = timeline(*(2.0 * i for i in range(30)), publishers=[f'/n{i}' for i in range(30)])
    d = s.diagnosis(58.0)
    assert d['recovered_gaps'] == 29
    assert len(d['gaps']) == len(d['publisher_nodes']) == pc.MAX_KEPT


def test_distributed_environment_hides_values():
    env = {'ROS_DISTRO': 'jazzy', 'ROS_DISCOVERY_SERVER': '192.0.2.1:11811',
           'CYCLONEDDS_URI': '<Peer address="192.0.2.2"/>'}
    d = pc.distributed([], 1.0, env, kernel='6.18-microsoft-standard-WSL2')
    assert d['environment']['ROS_DISCOVERY_SERVER'] == '설정됨' and '192.0.2' not in json.dumps(d)
    assert d['environment']['wsl'] and 'WSL' in d['clues'][0]
    assert pc.distributed([], 1.0, {}, kernel='6.8.0-raspi')['clues'] == []


@pytest.mark.parametrize('value,shown', [
    (None, None), ('', None), *((v, v) for v in pc.FASTDDS_TRANSPORTS),
    ('udpv4', '숨김'), ('LARGE_DATA?max_msg_size=1MB', '숨김'), ('192.0.2.1', '숨김')])
def test_fastdds_transports_of_this_process(monkeypatch, capsys, value, shown):
    monkeypatch.delenv('FASTDDS_BUILTIN_TRANSPORTS', raising=False)
    plain = run_main(capsys, good_messages())
    if value is not None:
        monkeypatch.setenv('FASTDDS_BUILTIN_TRANSPORTS', value)
    assert run_main(capsys, good_messages()) == plain       # 옵션이 없으면 보고가 그대로다
    code, report = run_main(capsys, good_messages(), '--diagnose-distributed')
    found = report['distributed']['environment']['FASTDDS_BUILTIN_TRANSPORTS']
    assert (code, report['verdict']) == (0, 'OK')
    assert '다른 노드에도 적용됐는지는 알 수 없다' in report['distributed']['note']
    pc.main(['--no-cctv', '--diagnose-distributed'], collect=fake_collect(good_messages()))
    text = capsys.readouterr().out
    if shown == '숨김':
        assert '숨김' in found and value not in json.dumps(report) + text
    else:
        assert found == shown
        assert f"FASTDDS_BUILTIN_TRANSPORTS={shown or '미설정'}\n" in text
    assert '환경 (이 프로세스)' in text


def test_diagnosis_adds_to_the_report_without_changing_the_verdict(capsys):
    for messages in (good_messages(), good_messages(pose_valid=False), {}):
        for more in ([], ['--check-mission-inputs']):
            code, plain = run_main(capsys, messages, *more)
            with_code, report = run_main(capsys, messages, *more, '--diagnose-distributed')
            extra = report.pop('distributed')
            assert (with_code, report) == (code, plain)
            assert len(extra['streams']) == 4 and '알 수 없다' in extra['note']


def test_diagnosis_text(capsys):
    def collect(stats, seconds):
        for s in stats:
            s.started = 0.0
            s.see_publishers(seen('/a', '/a'))
            for t in (1.0, 3.0, 3.1):
                s.receive({'image': image(), 'odom': odom(), 'status': full_status(),
                           'stop_reason': NS(data=0)}[s.kind], t)
        return 3.2
    pc.main(['--no-cctv', '--check-mission-inputs', '--diagnose-distributed'], collect=collect)
    out = capsys.readouterr().out
    assert '임무 입력' in out and '분산 통신 단서' in out and '끊겼다가 다시 수신' in out
    assert '1 s 부터 2 s 끊긴 뒤 복구, 발행자는 계속 보였음' in out and '발행 노드 /a' in out


# ---- --json 출력에 라이브러리 로그가 섞이지 않는지 (하위 프로세스) ----

NOISY = """
import atexit, ctypes, os, sys
import pi_link_check as pc
import test_pi_link_check as t

def collect(stats, seconds):
    os.write(1, b'NATIVE during\\n')
    ctypes.CDLL(None).printf(b'NATIVE buffered until exit\\n')
    print('NATIVE python')
    return t.fake_collect(t.good_messages(battery_percent=float(sys.argv[2])))(stats, seconds)

atexit.register(os.write, 1, b'NATIVE at exit\\n')
sys.exit(pc.main(sys.argv[3:], collect=collect, cli=sys.argv[1] == 'cli'))
"""


def run_noisy(*args, close_stderr=False):
    argv = [sys.executable, '-c', NOISY, *args]
    if close_stderr:
        argv = ['sh', '-c', 'exec "$@" 2>&-', 'sh', *argv]
    return subprocess.run(argv, capture_output=True, text=True, timeout=30, cwd=HERE)


@pytest.mark.parametrize('battery,code', [('50', 0), ('nan', 1)])
def test_cli_json_stdout_is_only_the_report(battery, code):
    done = run_noisy('cli', battery, '--json', '--no-cctv', '--check-mission-inputs')
    report = json.loads(done.stdout)
    assert done.returncode == code and report['verdict'] == ('FAIL' if code else 'OK')
    assert done.stderr.count('NATIVE') == 4                 # 로그는 버리지 않고 옮긴다


def test_cli_json_with_stderr_closed():
    done = run_noisy('cli', '50', '--json', '--no-cctv', close_stderr=True)
    assert done.returncode == 0 and json.loads(done.stdout)['verdict'] == 'OK'


@pytest.mark.parametrize('args', [('cli', '50', '--no-cctv'),
                                  ('import', '50', '--no-cctv', '--json')])
def test_text_output_and_imported_main_leave_stdout_alone(args):
    done = run_noisy(*args)
    assert done.returncode == 0 and done.stdout.count('NATIVE') == 4 and done.stderr == ''


@pytest.mark.parametrize('args,where', [(['--json'], 'stderr'), ([], 'stdout')])
def test_the_script_itself_isolates_stdout_for_json(tmp_path, args, where):
    """파일을 직접 실행했을 때. 가짜 nav_msgs 가 로그를 쓰고 import 에 실패한다 (ROS 불필요)."""
    (tmp_path / 'nav_msgs.py').write_text(
        "import os\nos.write(1, b'NATIVE import\\n')\nraise ImportError('fake')\n")
    done = subprocess.run(
        [sys.executable, str(HERE / 'pi_link_check.py'), *args], capture_output=True, text=True,
        timeout=30, env={**os.environ, 'PYTHONPATH': str(tmp_path)})
    assert done.returncode == 2 and 'source' in done.stderr
    assert 'NATIVE import' in getattr(done, where)
    assert done.stdout == ('' if args else 'NATIVE import\n')


# ---- 이 PC 안에서만 도는 ROS 시험 ----

@pytest.fixture
def ros(monkeypatch):
    pytest.importorskip('rclpy')
    pytest.importorskip('project_robot_interfaces.msg')
    import rclpy
    monkeypatch.setenv('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST')
    # 50~75. 시연과 run.sh 가 쓰는 고정 도메인 48·49 를 피한다.
    monkeypatch.setenv('ROS_DOMAIN_ID', str(50 + os.getpid() % 26))
    monkeypatch.delenv('ROS_STATIC_PEERS', raising=False)
    rclpy.init(args=[])
    node = rclpy.create_node('pi_link_check_test_pub')
    yield node
    node.destroy_node()
    rclpy.try_shutdown()


def run_tool(publishers, *args, silent=None):
    """
    도구를 하위 프로세스로 돌리며 그동안 가짜 메시지를 10 Hz 로 낸다.

    silent: (reliable 발행자 번호, 시작, 끝). 그 시간(초)에는 내지 않는다. 도구가 실제로 받은
    것을 확인한 때부터 재므로 ROS 발견이 늦으면 끊는 때도 함께 늦어진다.
    """
    from rclpy.duration import Duration
    proc = subprocess.Popen(
        [sys.executable, str(HERE / 'pi_link_check.py'), '--seconds', '4', '--json', *args],
        stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
    deadline, joined = time.monotonic() + 30, None
    try:
        while proc.poll() is None and time.monotonic() < deadline:
            matched = silent and publishers[silent[0]][0].get_subscription_count() > 0
            for i, (pub, msg) in enumerate(publishers):
                if (joined is None or i != silent[0]
                        or not silent[1] <= time.monotonic() - joined < silent[2]):
                    pub.publish(msg)
            if joined is None and matched and publishers[silent[0]][0].wait_for_all_acked(
                    Duration(seconds=0.05)):        # 연결된 뒤 낸 메시지를 도구가 받음
                joined = time.monotonic()
            time.sleep(0.1)
        out, err = proc.communicate(timeout=5)
    finally:
        proc.kill()
    assert out, err
    if silent:
        assert joined is not None, '도구가 메시지를 받은 것을 확인하지 못해 끊어 보지 못함'
    report = json.loads(out)
    streams = {s['topic']: s for s in report['streams']}
    return proc.returncode, streams | {k: report[k] for k in ('mission_inputs', 'distributed')
                                       if k in report}


def fake_publishers(node, observation_camera='raspbot_cam_0'):
    from nav_msgs.msg import Odometry
    from project_robot_interfaces.msg import RobotStatus, TargetObservationArray
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import CompressedImage
    from std_msgs.msg import UInt8

    status_msg = RobotStatus(pose_valid=True, battery_percent=50.0, session='a1')
    status_msg.header.frame_id = 'map'
    items = (
        (CompressedImage, IMAGE_TOPIC, qos_profile_sensor_data,
         CompressedImage(format='jpeg', data=JPEG)),
        (RobotStatus, '/robot/status', 10, status_msg),
        (Odometry, '/odom', 10, Odometry()),
        (UInt8, '/safety/stop_reason', 10, UInt8(data=0)),
        (TargetObservationArray, '/perception/observations', 10,
         TargetObservationArray(camera_id=observation_camera, source_status=1)),
    )
    return [(node.create_publisher(kind, topic, qos), msg) for kind, topic, qos, msg in items]


def test_ros_all_inputs_ok(ros):
    code, streams = run_tool(fake_publishers(ros), '--no-cctv', '--include-observations')
    assert code == 0, streams
    assert all(s['ok'] and s['count'] > 5 for s in streams.values())


def test_ros_mission_inputs(ros):
    publishers = fake_publishers(ros)
    code, out = run_tool(publishers, '--no-cctv', '--check-mission-inputs')
    assert code == 0, out
    assert out['mission_inputs']['ok'] and out['mission_inputs']['samples'] > 5
    assert out['mission_inputs']['summary']['battery_percent'] == 50.0
    publishers[1][1].battery_percent = float('nan')
    publishers[1][1].stop_reason = 2
    code, out = run_tool(publishers, '--no-cctv', '--check-mission-inputs')
    assert code == 1 and out['/robot/status']['ok']                 # 통신은 성공
    assert set(out['mission_inputs']['unmet']) == {'battery_unknown', 'estop'}


def test_ros_failures(ros):
    from nav_msgs.msg import Odometry
    from rclpy.qos import qos_profile_sensor_data
    publishers = fake_publishers(ros, observation_camera='cctv_0')
    ros.destroy_publisher(publishers[2][0])          # /odom 을 best_effort 발행으로 바꾼다
    publishers[2] = (ros.create_publisher(Odometry, '/odom', qos_profile_sensor_data), Odometry())
    ros.create_publisher(type(publishers[3][1]), '/safety/stop_reason', 10)     # 두 번째 발행자
    code, streams = run_tool(publishers, '--include-observations')
    assert code == 1
    assert 'QoS 비호환' in ' '.join(streams['/odom']['problems'])
    assert '발행자가 2개' in ' '.join(streams['/safety/stop_reason']['problems'])
    assert 'camera_id' in ' '.join(streams['/perception/observations']['problems'])
    assert '발행자 없음' in streams['/cctv/image_raw/compressed']['problems']
    assert streams[IMAGE_TOPIC]['ok']


def test_ros_distributed_diagnosis(ros):
    import rclpy
    publishers = fake_publishers(ros)
    publishers[1][1].header.stamp = ros.get_clock().now().to_msg()
    twin = rclpy.create_node(ros.get_name())                # 같은 이름의 두 번째 노드
    twin.create_publisher(type(publishers[3][1]), '/safety/stop_reason', 10)
    try:
        # 끊고 되살리는 데 4 s 면 된다. 나머지 8 s 는 발견이 늦을 때의 여유다: Fast DDS 는 첫
        # 알림을 놓치면 3 s 뒤에 다시 알리므로, 6 s 점검에서는 되살리기 전에 끝날 수 있었다.
        code, out = run_tool(publishers, '--no-cctv', '--check-mission-inputs',
                             '--diagnose-distributed', '--seconds', '12', silent=(2, 1.0, 3.0))
    finally:
        twin.destroy_node()
    d = {s['topic']: s for s in out['distributed']['streams']}
    assert code == 1 and out['mission_inputs']['ok']        # 발행자 중복 때문에 통신은 FAIL
    assert d['/odom']['reception'] == 'recovered' and out['/odom']['ok']
    assert d['/odom']['recovered_gaps'] == 1 and not d['/odom']['gaps'][0]['publisher_vanished']
    assert d['/robot/status']['reception'] == 'steady'
    assert d['/robot/status']['publisher_nodes'] == ['/' + ros.get_name()]
    assert d['/robot/status']['stamp_age_sec']['min'] >= 0 and d['/odom']['stamp_age_sec'] is None
    assert d['/safety/stop_reason']['max_publishers'] == 2
    assert d['/safety/stop_reason']['same_node_name']
