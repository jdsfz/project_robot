"""
tools/demo_front 시험 (아무것도 띄우지 않음: ROS 노드·Gazebo 실행 없음).

    python3 -m pytest -p no:cacheprovider tools/demo_front/test_demo_front.py -q

- demo_flow: 같은 mission_id만 인정, 이전 임무·다른 임무·늦은 옛 메시지·응답 형식
- guard: 같은 도메인·파티션 프로세스, 포트 사용 중, 데몬 제외
- d_link_check.judge: tcp 연결·모의·포트·env
- run.sh DRY_RUN=1: 실제 인자(정본 YAML, sed 없음, use_fake_b false, watchdog, B 원본 YAML,
  venv는 B만), MISSION_CMD 셸 문자 거부, 잘못된 인자, 세션 겹침 거부
"""

import os
import re
from pathlib import Path
import socket
import subprocess
import sys

import pytest

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path.insert(0, str(HERE))

import d_link_check  # noqa: E402
import demo_flow as df  # noqa: E402
import guard  # noqa: E402

MID = 'demo-' + 'a' * 32
OLD = 'demo-' + 'b' * 32


def st(**kw):
    base = {'mission_id': MID, 'phase': 'moving', 'point': 'handover', 'a_result': '',
            'stop_ns': 0, 'recovering': False, 'reason': '', 'received': False,
            'unreceived': False, 'closed_on_site': False}
    base.update(kw)
    return base


RECEIPT = dict(phase='receipt', point='handover', a_result='success', stop_ns=5)
DONE = dict(phase='completed', point='base', a_result='success', stop_ns=9, received=True)


def approved_flow(prior=None):
    f = df.Flow()
    if prior is not None:
        f.on_state(prior)
    f.freeze_before()
    f.approved(MID)
    return f


# ---- demo_flow ----------------------------------------------------------------------
@pytest.mark.parametrize('ok,msg,want', [
    (True, MID, MID), (True, f' {MID}\n', MID), (False, MID, None), (None, MID, None),
    (True, '', None), (True, 'refused: x', None), (True, 'a,b', None), (True, None, None),
    (1, MID, None),
])
def test_approved_mission_id(ok, msg, want):
    assert df.approved_mission_id(ok, msg) == want


@pytest.mark.parametrize('ok,msg,want', [
    (True, f'received: mission {MID}, return to base next', True),
    (True, f'received: mission {OLD}, return to base next', False),
    (False, f'received: mission {MID}, return to base next', False),
    (True, f'returning: mission {MID} goes back without receipt', False),
    (True, None, False),
])
def test_receive_matches(ok, msg, want):
    assert df.receive_matches(ok, msg, MID) is want


def test_happy_path_same_id():
    f = approved_flow(st(mission_id=OLD, phase='completed', point='base'))
    f.on_state(st(phase='moving'))
    assert not f.at_receipt() and not f.stuck()
    f.on_state(st(**RECEIPT))
    assert f.at_receipt()
    f.on_state(st(phase='moving', point='base', received=True))
    assert not f.completed()
    f.on_state(st(**DONE))
    assert f.completed() and not f.stuck()


def test_state_before_response_not_frozen_as_previous():
    # 새 임무 상태가 approve 응답보다 먼저 와도 이전 임무로 굳지 않는다
    f = df.Flow()
    f.on_state(st(mission_id='', phase='idle'))
    f.freeze_before()
    f.on_state(st(phase='moving'))            # 응답 대기 중 도착한 새 임무 상태
    f.approved(MID)
    assert f.before == '' and not f.foreign
    f.on_state(st(**RECEIPT))
    assert f.at_receipt()


def test_approve_without_freeze_refused():
    with pytest.raises(RuntimeError):
        df.Flow().approved(MID)


def test_previous_completion_never_counts():
    f = approved_flow(st(mission_id=OLD, **DONE))
    f.on_state(st(mission_id=OLD, **DONE))    # 늦게 온 이전 임무 완료 메시지
    assert not f.completed() and not f.stuck() and not f.foreign


def test_previous_id_returned_by_approve_is_mismatch():
    f = df.Flow()
    f.on_state(st(mission_id=MID, **DONE))
    f.freeze_before()
    f.approved(MID)
    assert f.foreign == MID and f.stuck() and not f.completed()


def test_wrong_id_after_approval_fails():
    f = approved_flow(st(mission_id=OLD, **DONE))
    third = 'demo-' + 'c' * 32
    f.on_state(st(mission_id=third, **RECEIPT))
    assert f.stuck() and not f.at_receipt()
    f.on_state(st(**RECEIPT))                 # 그 뒤 맞는 ID가 와도 실패 유지
    assert f.stuck() and not f.at_receipt()
    assert 'mismatch' in f.why()


@pytest.mark.parametrize('change', [
    {'point': 'base'}, {'a_result': 'aborted'}, {'stop_ns': 0}, {'stop_ns': True},
    {'recovering': True}, {'phase': 'moving'},
])
def test_receipt_requires_handover_stop_proof(change):
    f = approved_flow()
    f.on_state(st(**{**RECEIPT, **change}))
    assert not f.at_receipt()


@pytest.mark.parametrize('change', [
    {'point': 'handover'}, {'received': False}, {'unreceived': True}, {'unreceived': None},
    {'closed_on_site': True}, {'closed_on_site': None}, {'recovering': True},
    {'a_result': 'canceled'}, {'stop_ns': 0}, {'phase': 'unreceived'},
])
def test_completed_requires_all(change):
    f = approved_flow()
    f.on_state(st(**{**DONE, **change}))
    assert not f.completed()


@pytest.mark.parametrize('phase', ['operator_wait', 'failed', 'cancelled', 'rejected',
                                   'unreceived'])
def test_stuck_phases_of_our_mission(phase):
    f = approved_flow()
    f.on_state(st(phase=phase))
    assert f.stuck()


def test_closed_on_site_is_stuck():
    f = approved_flow()
    f.on_state(st(phase='completed', point='base', closed_on_site=True))
    assert f.stuck() and not f.completed()


def test_non_dict_state_ignored():
    f = approved_flow()
    assert f.on_state('x') is False and f.state == {}


# ---- guard --------------------------------------------------------------------------
def _child(env_extra, args=('sleep', '30')):
    env = dict(os.environ, **env_extra)
    return subprocess.Popen(list(args), env=env)


def test_guard_output_has_no_cmdline_args(capsys):
    secret = 'arg_should_not_be_printed_7731'
    p = _child({'ROS_DOMAIN_ID': '227'},
               (sys.executable, '-c', 'import time; time.sleep(30)', secret))
    try:
        assert guard.main(['--domain', '227', '--partition', 'p_guard_out_t']) == 1
        out = capsys.readouterr().out
        assert f'pid={p.pid}' in out and secret not in out and '-c' not in out
    finally:
        p.terminate()
        p.wait(5)


def test_guard_detects_same_domain_and_partition():
    p = _child({'ROS_DOMAIN_ID': '231', 'GZ_PARTITION': 'demo_front_guard_test'})
    try:
        found = guard.session_conflicts(231, 'demo_front_guard_test',
                                        guard.ancestors(os.getpid()))
        hit = [f for f in found if f[0] == p.pid]
        assert hit and 'ROS_DOMAIN_ID=231' in hit[0][1] and 'GZ_PARTITION' in hit[0][1]
        assert guard.main(['--domain', '231', '--partition', 'x_unused_partition']) == 1
    finally:
        p.terminate()
        p.wait(5)


def test_guard_skips_own_ancestors_and_daemon():
    found = guard.session_conflicts(int(os.environ.get('ROS_DOMAIN_ID', '0') or 0) + 0,
                                    'never_used_partition', guard.ancestors(os.getpid()))
    assert all(f[0] not in guard.ancestors(os.getpid()) for f in found)
    p = _child({'ROS_DOMAIN_ID': '230'},
               (sys.executable, '-c', 'import time; time.sleep(30)', '_ros2_daemon'))
    try:
        assert not [f for f in guard.session_conflicts(230, 'nope', set()) if f[0] == p.pid]
    finally:
        p.terminate()
        p.wait(5)


def test_guard_port_busy_and_args():
    s = socket.socket()
    s.bind(('127.0.0.1', 0))
    s.listen()
    port = s.getsockname()[1]
    try:
        assert guard.port_busy(port)
        assert guard.main(['--domain', '229', '--partition', 'p_guard_t', '--port', str(port)]) == 1
    finally:
        s.close()
    assert guard.main(['--domain', '999', '--partition', 'p']) == 2
    assert guard.main(['--domain', '229', '--partition', 'p', '--port', '0']) == 2
    assert guard.main(['--domain', '229', '--partition', 'p', '--port', '5', '--port', '5']) == 2


# ---- d_link_check -------------------------------------------------------------------
@pytest.mark.parametrize('link,ok', [
    ({'kind': 'tcp', 'status': 'connected', 'env': 'gazebo', 'port': 18765}, True),
    ({'kind': 'mock', 'status': 'connected'}, False),
    ({'kind': 'tcp', 'status': 'reconnecting', 'env': 'gazebo', 'port': 18765}, False),
    ({'kind': 'tcp', 'status': 'connected', 'env': 'mock', 'port': 18765}, False),
    ({'kind': 'tcp', 'status': 'connected', 'env': 'gazebo', 'port': 8765}, False),
    (None, False),
])
def test_d_link_judge(link, ok):
    state = {'mock': {'mission_link': False}}
    if link is not None:
        state['mission_link'] = link
    assert d_link_check.judge(state, 18765)[0] is ok


GOOD_LINK = {'kind': 'tcp', 'status': 'connected', 'env': 'gazebo', 'port': 18765}


@pytest.mark.parametrize('mock', [None, {}, {'mission_link': True}, {'mission_link': 0},
                                  {'mission_link': None}, 'x'])
def test_d_link_requires_mock_false_explicitly(mock):
    state = {'mission_link': GOOD_LINK}
    if mock is not None:
        state['mock'] = mock
    ok, why = d_link_check.judge(state, 18765)
    assert not ok and 'mock.mission_link' in why


def test_shared_mission_estop_recorded_from_nested_value():
    state = {'shared': {'mission': {'status': 'ok', 'age_s': 0.4, 'value': {
        'estop': 'released', 'mission_id': MID, 'phase': 'moving'}}}}
    got = d_link_check.shared_mission(state)
    assert got == {'present': True, 'status': 'ok', 'age_s': 0.4, 'estop': 'released',
                   'mission_id': MID, 'phase': 'moving'}
    assert d_link_check.shared_mission({}) == {'present': False}
    assert d_link_check.shared_mission({'shared': {'mission': {'value': None}}})['estop'] is None


def _serve(state):
    import http.server
    import json
    import threading
    body = json.dumps(state).encode()

    class H(http.server.BaseHTTPRequestHandler):
        def do_GET(self):
            self.send_response(200)
            self.end_headers()
            self.wfile.write(body)

        def log_message(self, *a):
            pass

    srv = http.server.HTTPServer(('127.0.0.1', 0), H)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    return srv


def test_d_link_main_records_evidence(tmp_path):
    import json
    state = {'mock': {'mission_link': False}, 'mission_link': GOOD_LINK,
             'shared': {'mission': {'status': 'ok', 'value': {'estop': 'released'}}}}
    srv = _serve(state)
    try:
        out = tmp_path / 'd_link.json'
        port = srv.server_address[1]
        assert d_link_check.main(['x', str(port), '18765', str(out), '3']) == 0
        ev = json.loads(out.read_text())
        assert ev['ok'] and ev['mock'] == {'mission_link': False}
        assert ev['shared_mission']['estop'] == 'released'
        # 기록 실패(폴더 경로)는 성공으로 보지 않음
        assert d_link_check.main(['x', str(port), '18765', str(tmp_path), '3']) == 1
    finally:
        srv.shutdown()


def test_d_link_main_mock_true_fails(tmp_path):
    srv = _serve({'mock': {'mission_link': True}, 'mission_link': GOOD_LINK})
    try:
        out = tmp_path / 'd.json'
        assert d_link_check.main(['x', str(srv.server_address[1]), '18765', str(out), '1']) == 1
    finally:
        srv.shutdown()


# ---- run.sh DRY_RUN -----------------------------------------------------------------
def _free_port():
    s = socket.socket()
    s.bind(('127.0.0.1', 0))
    port = s.getsockname()[1]
    s.close()
    return port


def run_sh(tmp_path, *args, **env):
    base = {k: v for k, v in os.environ.items() if not k.startswith(('ROS_', 'GZ_'))}
    base.update({'DRY_RUN': '1', 'ROS_DOMAIN_ID': '228', 'GZ_PARTITION': 'demo_front_dry_t',
                 'D_HTTP_PORT': str(_free_port()), 'D_TCP_PORT': str(_free_port()),
                 'C_TELEMETRY_PORT': str(_free_port()),     # 기본 18766을 쓰는 다른 세션과 안 겹치게
                 'GZ_FLAGS': '-r -s --headless-rendering', 'OUT': str(tmp_path / 'out'),
                 'XDG_RUNTIME_DIR': str(tmp_path)})
    base.update(env)
    return subprocess.run(['bash', str(HERE / 'run.sh'), *args], env=base, cwd=ROOT,
                          capture_output=True, text=True, timeout=60)


needs_install = pytest.mark.skipif(
    not (ROOT / 'install/robot_perception/share/robot_perception/config/perception.yaml').exists(),
    reason='install 없음 (colcon build 필요)')


@needs_install
def test_dry_run_actual_args(tmp_path):
    r = run_sh(tmp_path, 'auto', 'swap', B_ENTRYPOINT='')
    assert r.returncode == 0, r.stderr + r.stdout
    args = (tmp_path / 'out' / 'run_args.txt').read_text()
    c_yaml = 'src/robot_mission/config/mission.gazebo_demo.yaml'
    assert c_yaml in args and 'use_fake_b:=false' in args and 'env:=gazebo' in args
    assert 'mission_watchdog:=true' in args and 'start_x:=-1.6' in args
    assert 'perception.launch.py source:=real recognition:=true' in args
    assert 'install/robot_perception/share/robot_perception/config/perception.yaml' in args
    assert 'mission_link:=tcp' in args and 'FASTDDS_BUILTIN_TRANSPORTS=DEFAULT' in args
    assert 'gz_flags:=-r\\ -s\\ --headless-rendering' in args
    assert 'min_rate_hz' not in args and 'mission.front.yaml' not in args
    # 사용한 설정은 원본과 바이트까지 같음 (sed 사본 없음)
    out = tmp_path / 'out'
    assert (out / 'used_mission.yaml').read_bytes() == (ROOT / c_yaml).read_bytes()
    shipped = ROOT / 'install/robot_perception/share/robot_perception/config/perception.yaml'
    assert (out / 'used_perception.yaml').read_bytes() == shipped.read_bytes()
    text = (HERE / 'run.sh').read_text()
    assert not re.search(r'\bsed\s+-', text) and 'min_rate_hz' not in text
    # venv는 B 명령에만: 전역 export PYTHONPATH 없음
    assert 'export PYTHONPATH' not in text and 'PYTHONPATH="$B_PYTHONPATH" "${B_CMD[@]}"' in text


@needs_install
def test_dry_run_b_entrypoint_and_mission_cmd(tmp_path):
    ep = tmp_path / 'b_adapter.py'
    ep.write_text('')
    r = run_sh(tmp_path, B_ENTRYPOINT=str(ep), MISSION_CMD='ros2 run robot_mission mission_node')
    assert r.returncode == 0, r.stderr
    args = (tmp_path / 'out' / 'run_args.txt').read_text()
    assert f'python3 -u -B {ep} --ros-args --params-file' in args
    assert '-p input_type:=image -p image_topic:=/camera/image_raw -p recognition.enabled:=true' in args
    assert 'c: ros2 run robot_mission mission_node --ros-args --params-file' in args
    assert '-p d_tcp_port:=' in args and '-p use_sim_time:=true' in args


@pytest.mark.parametrize('env,args,msg', [
    ({'MISSION_CMD': 'ros2 run x y; true'}, (), '셸 문자'),
    ({'MISSION_CMD': 'ros2 run $(id)'}, (), '셸 문자'),
    ({'MISSION_CMD': 'no_such_binary_xyz arg'}, (), '실행 파일 없음'),
    ({'B_ENTRYPOINT': '/nonexistent/b.py'}, (), 'B_ENTRYPOINT'),
    ({}, ('bogus',), '알 수 없는 인자'),
    ({}, ('auto', 'bogus'), '알 수 없는 auto 인자'),
    ({'D_CONSOLE': '0'}, ('auto',), 'D_CONSOLE=1'),
    ({'D_HTTP_PORT': '18999', 'D_TCP_PORT': '18999'}, (), '같음'),
    ({'ROS_DOMAIN_ID': 'x'}, (), '숫자가 아님'),
    ({'C_DEMO_CAMERA_HZ': '15'}, (), '허용 안 됨'),
    ({'C_DEMO_CAMERA_HZ': '20.0'}, (), '허용 안 됨'),
    ({'C_DEMO_CAMERA_HZ': ' 20'}, (), '허용 안 됨'),
    ({'C_TELEMETRY_PORT': 'x'}, (), '숫자가 아님'),
    ({'C_TELEMETRY_PORT': '0'}, (), '1~65535 밖'),
    ({'C_TELEMETRY_PORT': '70000'}, (), '1~65535 밖'),
    ({'C_TELEMETRY_PORT': '18999', 'D_TCP_PORT': '18999'}, (), 'C_TELEMETRY_PORT가'),
    ({'C_TELEMETRY_PORT': '18998', 'D_HTTP_PORT': '18998'}, (), 'C_TELEMETRY_PORT가'),
])
def test_dry_run_fail_closed(tmp_path, env, args, msg):
    r = run_sh(tmp_path, *args, **env)
    assert r.returncode != 0 and msg in r.stderr, r.stderr
    assert not (tmp_path / 'out' / 'run_args.txt').exists()


@needs_install
@pytest.mark.parametrize('content', ['.hidden', 'visible.log', 'sub/'])
def test_dry_run_refuses_nonempty_out(tmp_path, content):
    out = tmp_path / 'out'
    out.mkdir()
    if content.endswith('/'):
        (out / content).mkdir()
    else:
        (out / content).write_text('old run')
    r = run_sh(tmp_path, 'auto')
    assert r.returncode != 0 and '비어 있지 않음' in r.stderr, r.stderr
    assert sorted(p.name for p in out.iterdir()) == [content.rstrip('/')]


@needs_install
def test_dry_run_out_not_dir_or_unwritable(tmp_path):
    f = tmp_path / 'out'
    f.write_text('x')
    r = run_sh(tmp_path)
    assert r.returncode != 0 and '폴더가 아님' in r.stderr
    f.unlink()
    f.mkdir()
    f.chmod(0o500)
    try:
        r = run_sh(tmp_path)
        assert r.returncode != 0 and ('쓸 수 없음' in r.stderr or '기록 실패' in r.stderr)
    finally:
        f.chmod(0o700)


@needs_install
def test_dry_run_empty_out_is_used(tmp_path):
    (tmp_path / 'out').mkdir()
    r = run_sh(tmp_path)
    assert r.returncode == 0, r.stderr
    assert (tmp_path / 'out' / 'run_args.txt').exists()


# ---- D = C 텔레메트리 경로 (15 fps 압축 영상, ROS 직접 구독 대안 없음) ------------------------
@needs_install
def test_dry_run_d_uses_c_telemetry_route(tmp_path):
    tport = str(_free_port())
    r = run_sh(tmp_path, 'auto', C_TELEMETRY_PORT=tport)
    assert r.returncode == 0, r.stderr + r.stdout
    args = (tmp_path / 'out' / 'run_args.txt').read_text()
    assert (f'd_route=c_telemetry c_telemetry=127.0.0.1:{tport} camera_transport=compressed '
            'ros_fallback=none') in args
    assert re.search(r'telemetry_modules=(ok|missing) logs=telemetry\.log,console\.log', args)
    t_line = next(ln for ln in args.splitlines() if ln.startswith('t: '))
    d_line = next(ln for ln in args.splitlines() if ln.startswith('d: '))
    assert t_line.startswith(f't: C_TELEMETRY_PORT={tport} python3 -u -B -m robot_mission.telemetry_server')
    assert d_line.startswith(f'd: C_TELEMETRY_PORT={tport} python3 -u -B -m robot_mission.telemetry_console')
    assert '-p camera_transport:=compressed' in d_line and '-p mission_link:=tcp' in d_line
    assert 'console_node' not in d_line
    text = (HERE / 'run.sh').read_text()
    for mod in ('telemetry_server', 'telemetry_console', 'telemetry_image'):   # 오래된 라벨 설치본 거부
        assert f'"robot_mission.{mod}"' in text


def test_d_route_has_no_ros_fallback_and_guard_gets_telemetry_port():
    text = (HERE / 'run.sh').read_text()
    assert 'ros2 run robot_console console_node' not in text      # D 직접 구독 대안 없음
    assert 'C_TELEMETRY_PORT=${C_TELEMETRY_PORT:-18766}' in text
    assert '[ "$D_CONSOLE" = 1 ] && GUARD_PORTS+=(--port "$C_TELEMETRY_PORT")' in text
    assert '"${GUARD_PORTS[@]}"' in text
    # 서버·어댑터 둘 다 같은 포트 환경으로, 각자 로그로
    assert 'C_TELEMETRY_PORT="$C_TELEMETRY_PORT" "${T_CMD[@]}" > "$OUT/telemetry.log"' in text
    assert 'C_TELEMETRY_PORT="$C_TELEMETRY_PORT" "${D_CMD[@]}" > "$OUT/console.log"' in text
    # 텔레메트리 연결이 확인되지 않으면 '준비됨' 전에 끝낸다
    check = text.index("last.get('source') == 'c_tcp' and last.get('connected') is True")
    assert check < text.index('준비됨.')
    assert 'die "D가 C 텔레메트리에 연결되지 않음' in text[check:text.index('준비됨.')]


@needs_install
def test_dry_run_d_console_off_has_no_telemetry(tmp_path):
    r = run_sh(tmp_path, D_CONSOLE='0', C_TELEMETRY_PORT='18999', D_TCP_PORT='18999')
    assert r.returncode != 0 and 'C_TELEMETRY_PORT가' in r.stderr   # 값 검사는 D_CONSOLE과 무관
    r = run_sh(tmp_path, D_CONSOLE='0')
    assert r.returncode == 0, r.stderr
    args = (tmp_path / 'out' / 'run_args.txt').read_text()
    assert 'd_route=' not in args and '\nt: ' not in args and '\nd: ' not in args


@needs_install
def test_dry_run_refuses_busy_telemetry_port(tmp_path):
    s = socket.socket()
    s.bind(('127.0.0.1', 0))
    s.listen()
    try:
        r = run_sh(tmp_path, C_TELEMETRY_PORT=str(s.getsockname()[1]))
        assert r.returncode != 0 and '사용 중' in r.stdout, r.stdout + r.stderr
        r = run_sh(tmp_path, D_CONSOLE='0', C_TELEMETRY_PORT=str(s.getsockname()[1]))
        assert r.returncode == 0, r.stderr                 # D를 안 띄우면 그 포트는 보지 않음
    finally:
        s.close()


# ---- C 시연 카메라 입력 프로필 (C 실험, A 미합의; 기본은 A 원본 월드) ---------------------------
@needs_install
def test_dry_run_default_camera_profile_is_original(tmp_path):
    r = run_sh(tmp_path, C_DEMO_CAMERA_HZ='')
    assert r.returncode == 0, r.stderr
    args = (tmp_path / 'out' / 'run_args.txt').read_text()
    assert 'camera_profile=original' in args and 'world:=' not in args
    assert not (tmp_path / 'out' / 'camera.sdf').exists()


@needs_install
def test_dry_run_camera_20hz_generates_world_in_out(tmp_path):
    src = ROOT / 'simulation/examples/classroom/classroom.sdf'
    before = src.read_bytes()
    r = run_sh(tmp_path, C_DEMO_CAMERA_HZ='20')
    if not (HERE / 'camera_world.py').exists():
        assert r.returncode != 0 and 'camera_world.py 없음' in r.stderr, r.stderr
        assert not (tmp_path / 'out' / 'run_args.txt').exists()
        return
    probe = tmp_path / 'probe'
    probe.mkdir()
    gen = subprocess.run([sys.executable, str(HERE / 'camera_world.py'), str(src),
                          str(probe / 'camera.sdf')], capture_output=True, text=True, timeout=60)
    if gen.returncode != 0:
        # 생성기가 거부하면 run.sh도 sim을 띄우지 않고 실패해야 함 (원본 월드로 몰래 되돌아가지 않음)
        assert r.returncode != 0 and 'camera_world.py 실패' in r.stderr, r.stderr
        assert not (tmp_path / 'out' / 'run_args.txt').exists() and src.read_bytes() == before
        pytest.xfail(f'camera_world.py가 원본 월드를 거부: {gen.stdout.strip()} {gen.stderr.strip()}')
    assert r.returncode == 0, r.stderr + r.stdout
    out = tmp_path / 'out'
    world = out / 'camera.sdf'
    args = (out / 'run_args.txt').read_text()
    assert world.stat().st_size > 0 and src.read_bytes() == before      # 원본은 그대로
    assert 'camera_profile=c_demo_camera_20hz C_DEMO_CAMERA_HZ=20 (C 실험, A 미합의)' in args
    sim = next(ln for ln in args.splitlines() if ln.startswith('sim:'))
    assert sim.endswith(f'world:={world}') and str(world).startswith('/')
    # 월드 말고는 같은 인자: 물리·TF·B·안전 쪽 명령은 기본 프로필과 같아야 함
    base = tmp_path / 'base'
    base.mkdir()
    r0 = run_sh(base, C_DEMO_CAMERA_HZ='')
    assert r0.returncode == 0, r0.stderr
    a0 = (base / 'out' / 'run_args.txt').read_text()
    sim0 = next(ln for ln in a0.splitlines() if ln.startswith('sim:'))
    assert sim == sim0 + f' world:={world}'
    for key in ('nav:', 'b:'):
        assert [ln for ln in args.splitlines() if ln.startswith(key)] == \
               [ln for ln in a0.splitlines() if ln.startswith(key)]


def test_camera_profile_only_touches_sim_world():
    text = (HERE / 'run.sh').read_text()
    assert text.count('world:=') == 1 and 'SIM_ARGS+=(world:="$CAM_WORLD")' in text
    assert '"$HERE/camera_world.py" "$SRC_WORLD" "$CAM_WORLD"' in text
    assert 'SRC_WORLD=$ROOT/simulation/examples/classroom/classroom.sdf' in text


def test_manual_link_failure_never_says_ready():
    text = (HERE / 'run.sh').read_text()
    check = text.index('d_link_check.py')
    ready = text.index('준비됨.')
    assert check < ready
    between = text[check:ready]
    assert 'die "D 관제가 C 임무 TCP에 연결되지 않음' in between
    assert '[ "$1" = auto ]; then die' not in between


@needs_install
def test_dry_run_refuses_overlapping_session(tmp_path):
    p = _child({'ROS_DOMAIN_ID': '228'})
    try:
        r = run_sh(tmp_path)
        assert r.returncode != 0 and '겹침' in (r.stdout + r.stderr)
    finally:
        p.terminate()
        p.wait(5)
    s = socket.socket()
    s.bind(('127.0.0.1', 0))
    s.listen()
    try:
        r = run_sh(tmp_path, D_TCP_PORT=str(s.getsockname()[1]))
        assert r.returncode != 0 and '사용 중' in r.stdout
    finally:
        s.close()


# ---- 실제 C mission_bridge.mission_state 로 한 바퀴 (ROS 노드 실행 없음, 메모리 DB) ------------
def _c_run():
    sys.path.insert(0, str(ROOT / 'src/robot_mission/test'))
    try:
        from test_mission_node import _receipt, Run
    except ImportError as e:     # robot_mission 미설치·미source
        pytest.skip(f'robot_mission import 실패: {e}')
    return Run(':memory:'), _receipt


def _feed(flow, r):
    import json
    flow.on_state(json.loads(json.dumps(r.bridge.mission_state(r.now, r.mono))))


def test_real_c_state_reaches_receipt_and_completed():
    r, _receipt = _c_run()
    try:
        flow = df.Flow()
        r.step()
        _feed(flow, r)
        flow.freeze_before()
        ok, message = r.approve()
        mid = df.approved_mission_id(ok, message)
        assert mid and mid == r.state.mid
        flow.approved(mid)
        r.reply('accepted')
        _feed(flow, r)
        assert not flow.at_receipt() and not flow.stuck()
        _receipt(r)
        _feed(flow, r)
        assert flow.at_receipt(), flow.why()
        ok, message = r.bridge.receive(r.now, r.mono)
        assert df.receive_matches(ok, message, mid), message
        r.reply('accepted')
        r.reply('success')
        _feed(flow, r)
        assert not flow.completed()          # 정지 확인 전
        r.reply('stopped')
        _feed(flow, r)
        assert flow.completed() and not flow.stuck(), flow.why()
    finally:
        r.bridge.close()
