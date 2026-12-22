"""
run.sh의 임무 DB 공유·CCTV·위험구역 진단 시험 (아무것도 띄우지 않음: ROS 노드·Gazebo 실행 없음).

    python3 -m pytest -p no:cacheprovider tools/demo_front/test_demo_inputs.py -q
"""
import json
import os
from pathlib import Path
import re
import shlex
import subprocess
import sys
from types import SimpleNamespace as NS

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path.insert(0, str(HERE))

import d_inputs_check as dic  # noqa: E402
import pytest  # noqa: E402
from test_demo_front import _serve, needs_install, run_sh  # noqa: E402
import yaml  # noqa: E402
import zone_watch  # noqa: E402

ZONES = ROOT / 'src/robot_perception/config/zones_classroom.yaml'
needs_zones = pytest.mark.skipif(
    not list(ROOT.glob('install/robot_perception/lib/python3*/site-packages/'
                       'robot_perception/zones.py')),
    reason='설치된 B에 zones 없음 (colcon build 필요)')


def lines(tmp_path):
    text = (tmp_path / 'out' / 'run_args.txt').read_text()
    return {k: next((ln for ln in text.splitlines() if ln.startswith(k + ': ')), '')
            for k in ('sim', 'nav', 'b', 'c', 't', 'd')}, text


# ---- 실행마다 같은 DB 경로를 C·D에 --------------------------------------------------------
@needs_install
@pytest.mark.parametrize('mission_cmd', ['', 'ros2 run robot_mission mission_node'])
def test_c_and_d_get_the_same_absolute_db(tmp_path, mission_cmd):
    rel = os.path.relpath(tmp_path / 'out', ROOT)           # 상대 경로로 줘도 절대 경로로 넘김
    r = run_sh(tmp_path, OUT=rel, MISSION_CMD=mission_cmd)
    assert r.returncode == 0, r.stderr
    cmd, text = lines(tmp_path)
    db = str(tmp_path / 'out' / 'mission.db')
    assert re.findall(r'(?<!mission_)db_path:=(\S+)', cmd['c']) == [db]
    assert re.findall(r'mission_db_path:=(\S+)', cmd['d']) == [db]
    assert f'mission_db={db} ' in text and not os.path.exists(db)


@needs_install
@pytest.mark.parametrize('name', ['a: b', 'a #b', 'a\nb', 'end:'])
def test_out_that_ros_would_read_differently_is_refused(tmp_path, name):
    r = run_sh(tmp_path, OUT=str(tmp_path / name))
    assert r.returncode != 0 and 'ROS 인자로 넘길 수 없는' in r.stderr, r.stderr
    assert not (tmp_path / name / 'run_args.txt').exists()


@needs_install
def test_old_db_is_never_reused(tmp_path):
    (tmp_path / 'out').mkdir()
    (tmp_path / 'out/mission.db').write_text('old')
    r = run_sh(tmp_path)
    assert r.returncode != 0 and '비어 있지 않음' in r.stderr
    assert (tmp_path / 'out/mission.db').read_text() == 'old'


def test_ready_and_auto_both_check_the_db_through_d():
    text = (HERE / 'run.sh').read_text()
    ready = text.index('"$MISSION_DB" "$OUT/d_inputs.json"')
    assert ready < text.index('준비됨.') and ready < text.index('python3 "$HERE/auto.py"')
    after = text.index('"$MISSION_DB" "$OUT/d_history.json"')
    assert text.index('python3 "$HERE/auto.py"') < after < text.index('echo "auto_exit=$rc"')
    assert 'rc=4' in text[after:]


# ---- d_inputs_check ------------------------------------------------------------------------
DB = '/x/mission.db'
HISTORY = {'status': 'ok', 'db_path': DB, 'events': {'ok': True}, 'total': 1,
           'missions': [{'mid': 'demo-1', 'phase': 'completed'}]}


@pytest.mark.parametrize('change,mission,ok', [
    ({}, '', True), ({}, 'demo-1', True), ({'missions': []}, '', True),
    ({'db_path': ''}, '', False), ({'db_path': '/y/mission.db'}, '', False),
    ({'status': 'no_file'}, '', False), ({'status': 'locked'}, '', False),
    ({'events': {'ok': False}}, '', False), ({'events': None}, '', False),
    ({}, 'demo-2', False), ({'missions': [{'mid': 'demo-1', 'phase': 'moving'}]}, 'demo-1', False),
])
def test_judge_db(change, mission, ok):
    assert dic.judge_db(HISTORY | change, DB, mission)[0] is ok


def test_judge_cctv():
    t = '/cctv/image_raw'
    good = {'cctv': {'enabled': True, 'topic': t, 'transport': 'raw'},
            'telemetry': {'cctv_direct': t}, 'shared': {'cctv': {'status': 'ok'}}}
    assert dic.judge_cctv(good, t)[0::2] == (True, 'ok')
    assert not dic.judge_cctv(good | {'cctv': {'enabled': False}}, t)[0]
    assert not dic.judge_cctv(good | {'telemetry': {}}, t)[0]     # 옛 어댑터
    assert not dic.judge_cctv({}, t)[0]


def test_check_main_records_evidence(tmp_path):
    srv = _serve(HISTORY)
    out = tmp_path / 'e.json'
    try:
        port = str(srv.server_address[1])
        assert dic.main(['x', port, DB, str(out), '0', '--mission', 'demo-1']) == 0
        assert json.loads(out.read_text())['db']['ok'] is True
        assert dic.main(['x', port, '/other.db', str(out), '0']) == 1
        assert json.loads(out.read_text())['ok'] is False
        assert dic.main(['x', port, DB, str(tmp_path), '0']) == 1      # 기록 실패
    finally:
        srv.shutdown()
    assert dic.main(['x', port, DB, str(out), '0']) == 1               # D 응답 없음


def test_real_c_db_is_read_by_real_d_code(tmp_path):
    sys.path.insert(0, str(ROOT / 'src/robot_mission/test'))
    try:
        from robot_console import mission_history
        from test_mission_node import Run
    except ImportError as e:
        pytest.skip(f'robot_mission·robot_console 없음: {e}')
    db = str(tmp_path / 'mission.db')
    r = Run(db)
    try:
        assert dic.judge_db(mission_history.list_missions(db), db)[0]       # 임무 전에도 읽힘
        r.step()
        assert r.approve()[0]
        got = mission_history.list_missions(db)
        assert dic.judge_db(got, db)[0] and got['total'] == 1
        assert not dic.judge_db(got, db, r.state.mid)[0]                    # 아직 안 끝남
    finally:
        r.bridge.close()


# ---- CCTV·위험구역은 켤 때만 ---------------------------------------------------------------
@needs_install
def test_cctv_is_opt_in_and_touches_only_d(tmp_path):
    (tmp_path / 'a').mkdir()
    (tmp_path / 'b').mkdir()
    same = {'D_HTTP_PORT': '18611', 'D_TCP_PORT': '18612', 'C_TELEMETRY_PORT': '18613'}
    assert run_sh(tmp_path / 'a', **same).returncode == 0
    r = run_sh(tmp_path / 'b', D_CCTV='1', **same)
    assert r.returncode == 0, r.stderr
    off, on = lines(tmp_path / 'a')[0], lines(tmp_path / 'b')[0]
    assert not any('cctv_topic' in v or re.search(r'zones[_.]file', v) for v in off.values())
    assert on['d'].endswith(' -p cctv_topic:=/cctv/image_raw -p cctv_transport:=raw')
    assert on['d'].replace('/b/out', '/a/out').startswith(off['d'])
    for k in ('sim', 'nav', 'b', 'c', 't'):
        assert on[k].replace('/b/out', '/a/out') == off[k]


@pytest.mark.parametrize('env,msg', [
    ({'D_CCTV': '2'}, 'D_CCTV'), ({'D_CCTV': '1', 'D_CONSOLE': '0'}, 'D_CONSOLE=1'),
    ({'ZONES_FILE': '/nonexistent.yaml'}, 'ZONES_FILE 파일 없음')])
def test_bad_options_are_refused(tmp_path, env, msg):
    r = run_sh(tmp_path, **env)
    assert r.returncode != 0 and msg in r.stderr, r.stderr
    assert not (tmp_path / 'out').exists()


@needs_install
@pytest.mark.parametrize('mission_cmd', ['', 'ros2 run robot_mission mission_node'])
def test_locker_is_opt_in_and_touches_only_c(tmp_path, mission_cmd):
    r = run_sh(tmp_path, MISSION_CMD=mission_cmd)
    off, text = lines(tmp_path)
    assert r.returncode == 0 and 'locker=' not in text and 'locker_enabled' not in text, r.stderr
    assert 'point_handover' not in text
    (tmp_path / 'b').mkdir()
    r = run_sh(tmp_path / 'b', LOCKER='1', MISSION_CMD=mission_cmd)
    assert r.returncode == 0, r.stderr
    on, _ = lines(tmp_path / 'b')
    assert on['c'].startswith('c: ros2 run robot_mission mission_node --ros-args --params-file ')
    words = shlex.split(on['c'])
    assert words[-4:] == ['-p', 'sim_locker_enabled:=true', '-p',
                          'point_handover:=[-0.40,2.9,0.0]']
    # ROS는 모두 실수일 때만 double 배열로 읽는다
    point = yaml.safe_load(words[-1].split(':=')[1])
    assert point == [-0.4, 2.9, 0.0] and all(type(v) is float for v in point)
    demo = yaml.safe_load((ROOT / 'src/robot_mission/config/mission.gazebo_demo.yaml').read_text())
    assert demo['/**']['ros__parameters']['point_handover'] == [0.2, 2.9, 0.0]    # 기본은 그대로
    assert 'mission.gazebo_demo.yaml' in on['c'] and 'env:=gazebo' in on['c']
    assert [on[k] for k in ('sim', 'nav', 'b')] == [off[k] for k in ('sim', 'nav', 'b')]


@needs_install
def test_locker_is_never_confirmed_by_auto(tmp_path):
    r = run_sh(tmp_path, 'auto', LOCKER='1')
    assert r.returncode != 0 and 'auto와 함께 쓸 수 없음' in r.stderr
    assert 'confirm' not in (HERE / 'auto.py').read_text()


@needs_install
@needs_zones
def test_zones_go_to_b_only(tmp_path):
    r = run_sh(tmp_path, ZONES_FILE=os.path.relpath(ZONES, ROOT))
    assert r.returncode == 0, r.stderr
    cmd, text = lines(tmp_path)
    assert cmd['b'].endswith(f' zones_file:={ZONES}')
    assert not any(re.search(r'zones[_.]file', cmd[k]) for k in ('sim', 'nav', 'c', 't', 'd'))
    assert (tmp_path / 'out/used_zones.yaml').read_bytes() == ZONES.read_bytes()
    ep = tmp_path / 'b.py'
    ep.write_text('')
    r = run_sh(tmp_path, ZONES_FILE=str(ZONES), B_ENTRYPOINT=str(ep), OUT=str(tmp_path / 'o2'))
    assert f'-p zones.file:={ZONES}' in (tmp_path / 'o2/run_args.txt').read_text(), r.stderr


@needs_install
def test_broken_zones_file_is_refused_before_start(tmp_path):
    bad = tmp_path / 'z.yaml'
    for text in ('zones: []', 'zones: 3', 'zones: [{zone_id: a, points: [[0, 0], [1, 1]]}]'):
        bad.write_text(text)
        r = run_sh(tmp_path, ZONES_FILE=str(bad))
        assert r.returncode != 0 and '설치된 B가 읽을 수 없음' in r.stderr, r.stderr
        assert not (tmp_path / 'out').exists()


def frame(*obs, sec=3):
    return NS(camera_id='c', session_id='s', header=NS(stamp=NS(sec=sec, nanosec=0)),
              observations=[NS(zone_event=e, zone_id=z, track_id=7, observation_id='o',
                               position=NS(x=1.0, y=2.0), position_valid=True) for e, z in obs])


def test_zone_log_records_boundaries_and_counts():
    log = zone_watch.ZoneLog()
    rows = log.feed(frame((1, 'danger'))) + log.feed(frame((2, 'danger'), (0, '')))
    rows += log.feed(frame((3, 'danger'))) + log.feed(frame((9, 'x'), (1, ''), (0, 'y')))
    assert [(r['event'], r['zone_id'], r['track_id']) for r in rows] == [
        ('ENTERED', 'danger', 7), ('EXITED', 'danger', 7)]
    s = log.summary()
    assert s['zones'] == {'danger': {'ENTERED': 1, 'INSIDE': 1, 'EXITED': 1}}
    assert s['frames'] == 4 and s['odd_values'] == 3


def test_zone_watch_only_listens():
    text = (HERE / 'zone_watch.py').read_text()
    assert 'create_publisher' not in text and 'create_client' not in text
    r = subprocess.run([sys.executable, str(HERE / 'zone_watch.py')], capture_output=True)
    assert r.returncode == 2
